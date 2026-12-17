"""Kamera kartının görüntüsünü USB'den alıp ekranda gösterir; eğitim için kare kaydeder.

Kart tarafı: kamera_seri/kamera_seri.ino (çerçeve: b'RCAM' + uint32 boy + JPEG).
Pencere tkinter ile açılır (bu bilgisayardaki OpenCV pencere açamayan "headless" sürüm).
Tuşlar (pencere seçiliyken):
  s : bu kareyi kaydet          a : otomatik kayıt aç/kapa (her ~0,5 s bir kare)
  r : görüntüyü 180° çevir     q / Esc : çık
  k : kameraya ayar komutu yaz (ör. "parlak 50" = daha açık, "parlak 30" = daha koyu, "durum"; liste: kamera_seri.ino başı)
Alt satır: Y = ortalama parlaklık (0-255, 90-140 iyi), R/G/B = renk ortalamaları (beyaz kâğıtta üçü yakın olmalı),
  NETLİK = ortadaki bölgenin kenar keskinliği (aynı nesneye bakarken büyük = daha net; netlik testi için).
Kayıt klasörü: veri/ham/<tarih>/  (insan fotoğrafları kişisel veri: depoya EKLENMEZ, .gitignore'da)
Kullanım: python goruntule.py [COM9] [baud=2000000]
"""
import io, os, sys, time, struct, datetime, threading
import tkinter as tk
from PIL import Image, ImageTk, ImageStat, ImageFilter
from tkinter import simpledialog
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM9"
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 2000000
KOK = os.path.dirname(os.path.abspath(__file__))
KLASOR = os.path.join(KOK, "veri", "ham", datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))

son_jpg = None          # okuyucu iş parçacığının son karesi
kilit = threading.Lock()
calis = True
kare_say = 0


baglanti = "bağlanıyor..."
port = None             # açık seri port (komut göndermek için)
son_ayar = ""           # kameradan gelen son "KAMERA AYAR" satırı


def okuyucu():
    """Port koparsa (kablo oynadı, kart yeniden başladı, başka program açtı) 1 s arayla yeniden bağlanır."""
    global baglanti
    ilk = True
    while calis:
        try:
            oku(ilk)
        except (serial.SerialException, OSError) as e:
            baglanti = f"BAĞLANTI KOPTU ({e.__class__.__name__}) — yeniden deneniyor"
            print(baglanti, e, flush=True)
            time.sleep(1.0)
        ilk = False


def oku(ilk):
    """Seri porttan çerçeveleri ayıklar; son JPEG'i saklar."""
    global son_jpg, kare_say, baglanti, port
    s = serial.Serial(PORT, BAUD, timeout=0.5)
    port = s
    if ilk:
        s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False      # kartı yeniden başlat
    baglanti = f"{PORT} bağlı"
    try:
        _oku_dongu(s)
    finally:
        port = None
        s.close()


def metin_isle(b):
    global son_ayar
    for line in b.decode("utf-8", "replace").splitlines():
        if line.startswith("KAMERA"):
            print(line.strip(), flush=True)
            if not line.startswith("KAMERA HIZ"):
                son_ayar = line.strip()


def _oku_dongu(s):
    global son_jpg, kare_say
    buf = bytearray()
    while calis:
        buf += s.read(s.in_waiting or 1)
        while True:
            i = buf.find(b"RCAM")
            if i < 0:
                if len(buf) > 4096:
                    metin_isle(buf[:-4])
                    del buf[:-4]
                break
            if i > 0:
                metin_isle(buf[:i])
                del buf[:i]
            if len(buf) < 8:
                break
            n = struct.unpack("<I", buf[4:8])[0]
            if n > 500000:
                del buf[:4]
                continue
            if len(buf) < 8 + n:
                break
            with kilit:
                son_jpg = bytes(buf[8:8 + n]); kare_say += 1
            del buf[:8 + n]


# Laplace çekirdeği: keskin kenarda büyük, bulanık kenarda küçük değer verir. Ofset 128 = eksi değerler kırpılmasın.
LAPLACE = ImageFilter.Kernel((3, 3), [0, 1, 0, 1, -4, 1, 0, 1, 0], scale=1, offset=128)


def netlik(img):
    """Görüntünün ortadaki yarısında kenar keskinliği (Laplace varyansı). Aynı sahnede büyük = daha net.
    Farklı sahneler arasında karşılaştırılmaz: düz duvar her zaman düşük çıkar."""
    w, h = img.size
    orta = img.crop((w // 4, h // 4, 3 * w // 4, 3 * h // 4)).convert("L")
    return ImageStat.Stat(orta.filter(LAPLACE)).var[0]


class Pencere:
    def __init__(self, kok):
        self.kok = kok
        kok.title("RosCar kamera  —  s: kaydet   a: otomatik kayıt   r: çevir   k: ayar   q: çık")
        self.lbl = tk.Label(kok, bg="black")
        self.lbl.pack()
        self.durum = tk.Label(kok, font=("Consolas", 11), anchor="w")
        self.durum.pack(fill="x")
        self.olcum = tk.Label(kok, font=("Consolas", 11), anchor="w")
        self.olcum.pack(fill="x")
        self.cevir = False
        self.oto = False
        self.son_oto = 0.0
        self.kayit = 0
        self.son_say = 0
        self.t_fps = time.time()
        self.fps = 0.0
        self.son_kare = None
        self.y, self.rgb, self.netlik = 0.0, (0, 0, 0), 0.0
        kok.bind("<Key>", self.tus)
        kok.protocol("WM_DELETE_WINDOW", self.kapat)
        self.guncelle()

    def kaydet(self, img):
        os.makedirs(KLASOR, exist_ok=True)
        self.kayit += 1
        yol = os.path.join(KLASOR, f"kare_{self.kayit:05d}.jpg")
        img.save(yol, quality=95)
        return yol

    def tus(self, e):
        k = e.keysym.lower()
        if k in ("q", "escape"):
            self.kapat()
        elif k == "s" and self.son_kare is not None:
            print("kaydedildi:", self.kaydet(self.son_kare), flush=True)
        elif k == "a":
            self.oto = not self.oto
        elif k == "r":
            self.cevir = not self.cevir
        elif k == "k":
            c = simpledialog.askstring("Kamera ayarı", "Komut (ör. parlak 50, parlak 30, durum):", parent=self.kok)
            if c and port is not None:
                port.write(("k " + c.strip() + "\n").encode())

    def guncelle(self):
        with kilit:
            jpg, say = son_jpg, kare_say
        if jpg is not None and say != self.son_say:
            try:
                img = Image.open(io.BytesIO(jpg)).convert("RGB")
                if self.cevir:
                    img = img.rotate(180)
                self.son_kare = img
                self.y = ImageStat.Stat(img.convert("L")).mean[0]
                self.rgb = ImageStat.Stat(img).mean
                self.netlik = netlik(img)
                if self.oto and time.time() - self.son_oto >= 0.5:
                    self.kaydet(img); self.son_oto = time.time()
                b = img.resize((img.width * 2, img.height * 2), Image.NEAREST)
                self.foto = ImageTk.PhotoImage(b)
                self.lbl.configure(image=self.foto)
            except Exception:
                pass
        if time.time() - self.t_fps >= 1.0:
            self.fps = (say - self.son_say_fps) / (time.time() - self.t_fps) if hasattr(self, "son_say_fps") else 0.0
            self.son_say_fps, self.t_fps = say, time.time()
        self.son_say = say
        boyut = f"{self.son_kare.width}x{self.son_kare.height}" if self.son_kare else "bekleniyor"
        self.durum.configure(text=f" {baglanti}   {boyut}   {self.fps:4.1f} kare/s   kayıtlı: {self.kayit}"
                                  + ("   [OTOMATİK KAYIT AÇIK]" if self.oto else ""))
        r, g, b = self.rgb
        self.olcum.configure(text=f" Y={self.y:5.1f}   R/G/B={r:4.0f}/{g:4.0f}/{b:4.0f}   NETLİK={self.netlik:6.1f}"
                                  f"   {son_ayar[7:80]}")
        self.kok.after(15, self.guncelle)

    def kapat(self):
        global calis
        calis = False
        self.kok.destroy()


threading.Thread(target=okuyucu, daemon=True).start()
kok = tk.Tk()
Pencere(kok)
kok.mainloop()
print("çıkıldı", flush=True)
