"""Kamera kartının canlı görüntüsünde HAZIR nesne tanıma (bilgisayarda çalışır, kartta değil).

Model: NanoDet-Plus (OpenCV model deposu, COCO veri seti, 80 tür nesne: insan, şişe, bardak, telefon,
sandalye, kitap, makas...). Eğitim gerekmez. Bizim şekil kartlarımızı (daire/üçgen/kare/artı) TANIMAZ:
onlar için FOMO_REHBER.md'deki eğitim gerekir.

Model dosyası (depoya eklenmez, .gitignore'da): modeller/nanodet_2022nov.onnx
  indir: https://huggingface.co/opencv/object_detection_nanodet/resolve/main/object_detection_nanodet_2022nov.onnx

Kart tarafı: kamera_seri/kamera_seri.ino (çerçeve: b'RCAM' + uint32 boy + JPEG).
  Kartın doğal USB portu (COMxx, 303A:1001) için CDCOnBoot=cdc ile derlenir; CH343 portu için CDCOnBoot=default.
Tuşlar: r = 180° çevir   + / - = eşik (güven) yükselt / düşür   s = kareyi kaydet   q / Esc = çık
        d = düz alan düzeltmesi aç/kapa   k = kameraya ayar komutu (ör. "parlak 50" açık, "parlak 30" koyu, "durum")
Düz alan düzeltmesi: kalibrasyon/duz_alan.npz varsa (araclar/duz_alan_kalibre.py yazar) mercek kenarındaki
  kararma ve mor/yeşil kayma her karede düzeltilir. Kaydedilen kareler (s) HAM kaydedilir (FOMO eğitimi için).
Kullanım: python nesne_tani.py [COM20]
"""
import io, os, sys, time, struct, datetime, threading
import tkinter as tk
from tkinter import simpledialog
import numpy as np
import cv2
import onnxruntime as ort
import serial
from PIL import Image, ImageTk, ImageDraw, ImageFont

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM20"
BAUD = 2000000
KOK = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(KOK, "modeller", "nanodet_2022nov.onnx")
DUZ_ALAN = os.path.join(KOK, "kalibrasyon", "duz_alan.npz")
KLASOR = os.path.join(KOK, "veri", "ham", "tanima_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))

COCO_TR = ["insan", "bisiklet", "araba", "motosiklet", "uçak", "otobüs", "tren", "kamyon", "tekne", "trafik ışığı",
           "yangın musluğu", "dur levhası", "parkmetre", "bank", "kuş", "kedi", "köpek", "at", "koyun", "inek",
           "fil", "ayı", "zebra", "zürafa", "sırt çantası", "şemsiye", "el çantası", "kravat", "valiz", "frizbi",
           "kayak", "snowboard", "top", "uçurtma", "beyzbol sopası", "beyzbol eldiveni", "kaykay", "sörf tahtası",
           "tenis raketi", "şişe", "kadeh", "bardak", "çatal", "bıçak", "kaşık", "kase", "muz", "elma",
           "sandviç", "portakal", "brokoli", "havuç", "sosisli", "pizza", "çörek", "pasta", "sandalye", "kanepe",
           "saksı bitkisi", "yatak", "masa", "tuvalet", "televizyon/monitör", "dizüstü", "fare", "kumanda", "klavye",
           "cep telefonu", "mikrodalga", "fırın", "tost makinesi", "lavabo", "buzdolabı", "kitap", "saat", "vazo",
           "makas", "oyuncak ayı", "saç kurutma", "diş fırçası"]


class NanoDet:
    """NanoDet-Plus çözümü (OpenCV model deposundaki nanodet.py'nin onnxruntime ile sadeleştirilmiş hali)."""
    BOY = 416
    ADIMLAR = (8, 16, 32)
    REG = 7

    def __init__(self, yol):
        so = ort.SessionOptions(); so.log_severity_level = 3          # model dosyasındaki zararsız uyarıları gizle
        self.s = ort.InferenceSession(yol, so, providers=["CPUExecutionProvider"])
        self.giris = self.s.get_inputs()[0].name
        cikis = {o.name: o.shape for o in self.s.get_outputs()}
        # her adım için (sınıf çıkışı [N,80], kutu çıkışı [N,32]) çifti, N = (416/adım)^2
        self.ciftler = []
        for a in self.ADIMLAR:
            n = (self.BOY // a) ** 2
            c = [k for k, sh in cikis.items() if sh[1] == n and sh[2] == 80][0]
            b = [k for k, sh in cikis.items() if sh[1] == n and sh[2] == 4 * (self.REG + 1)][0]
            g = np.arange(self.BOY // a) * a + 0.5 * (a - 1)
            xv, yv = np.meshgrid(g, g)
            self.ciftler.append((a, c, b, np.column_stack([xv.ravel(), yv.ravel()])))
        self.ortalama = np.array([103.53, 116.28, 123.675], np.float32)
        self.sapma = np.array([57.375, 57.12, 58.395], np.float32)

    def bul(self, rgb, esik=0.4):
        """rgb: HxWx3 uint8. Dönüş: [(x1,y1,x2,y2,güven,sınıf)] görüntü pikselinde."""
        h, w = rgb.shape[:2]
        k = self.BOY / max(w, h)
        nw, nh = int(round(w * k)), int(round(h * k))
        tuval = np.zeros((self.BOY, self.BOY, 3), np.float32)
        tuval[:nh, :nw] = cv2.resize(rgb[:, :, ::-1], (nw, nh)).astype(np.float32)   # BGR, sol üste yasla
        x = ((tuval - self.ortalama) / self.sapma).transpose(2, 0, 1)[None]
        out = dict(zip([o.name for o in self.s.get_outputs()], self.s.run(None, {self.giris: x})))
        kutular, puanlar = [], []
        for a, c, b, merk in self.ciftler:
            p = out[c][0]
            d = out[b][0].reshape(-1, self.REG + 1)
            d = np.exp(d - d.max(1, keepdims=True)); d /= d.sum(1, keepdims=True)
            d = (d @ np.arange(self.REG + 1)).reshape(-1, 4) * a
            kutular.append(np.column_stack([merk[:, 0] - d[:, 0], merk[:, 1] - d[:, 1],
                                            merk[:, 0] + d[:, 2], merk[:, 1] + d[:, 3]]))
            puanlar.append(p)
        kutular = np.concatenate(kutular) / k
        puanlar = np.concatenate(puanlar)
        sinif = puanlar.argmax(1); guven = puanlar.max(1)
        sec = guven >= esik
        if not sec.any():
            return []
        kb, gv, sn = kutular[sec], guven[sec], sinif[sec]
        xywh = np.column_stack([kb[:, :2], kb[:, 2:] - kb[:, :2]]).tolist()
        idx = cv2.dnn.NMSBoxes(xywh, gv.tolist(), esik, 0.6)
        return [(*np.clip(kb[i], 0, [w, h, w, h]), float(gv[i]), int(sn[i])) for i in np.array(idx).ravel()]


def port_ac(ad, baud=2000000, timeout=0.2):
    """Portu DTR/RTS'e dokunmadan açar: doğal USB portunda (USB-Serial/JTAG) açılışta bu hatlar kartı yeniden başlatıyor
    (2026-12-16: ölçüm açılış sonrası pozlama otururken alındı, renk yanlış çıktı)."""
    p = serial.Serial()
    p.port, p.baudrate, p.timeout = ad, baud, timeout
    p.dtr = False; p.rts = False
    p.open()
    return p


son_jpg, kare_say, calis, baglanti = None, 0, True, "bağlanıyor..."
port, son_ayar = None, ""          # açık seri port (komut için), kameradan gelen son "KAMERA AYAR" satırı


class DuzAlan:
    """kalibrasyon/duz_alan.npz: kanal başına kaba kazanç haritası; kare boyuna büyütülüp çarpılır."""
    def __init__(self, yol):
        d = np.load(yol)
        self.kaz, self.tarih, self.harita = d["kazanc"], str(d["tarih"]), {}

    def uygula(self, rgb):
        h, w = rgb.shape[:2]
        if (w, h) not in self.harita:
            self.harita[(w, h)] = cv2.resize(self.kaz, (w, h), interpolation=cv2.INTER_CUBIC)
        return np.clip(rgb * self.harita[(w, h)], 0, 255).astype(np.uint8)


def metin_isle(b):
    global son_ayar
    for line in b.decode("utf-8", "replace").splitlines():
        if line.startswith("KAMERA") and not line.startswith("KAMERA HIZ"):
            son_ayar = line.strip()
kilit = threading.Lock()


def okuyucu():
    global baglanti
    while calis:
        try:
            with port_ac(PORT, BAUD, 0.5) as s:
                global port
                port, baglanti = s, f"{PORT} bağlı"
                s.write(b"k durum\n")
                try:
                    dongu(s)
                finally:
                    port = None
        except (serial.SerialException, OSError) as e:
            baglanti = f"{PORT} BAĞLANTI YOK ({e.__class__.__name__}) — yeniden deneniyor"
            time.sleep(1.0)


def dongu(s):
    global son_jpg, kare_say
    buf = bytearray()
    while calis:
        buf += s.read(s.in_waiting or 1)
        while True:
            i = buf.find(b"RCAM")
            if i < 0:
                if len(buf) > 4096:
                    metin_isle(bytes(buf[:-4])); del buf[:-4]
                break
            if i > 0:
                metin_isle(bytes(buf[:i])); del buf[:i]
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


class Tanima(threading.Thread):
    """Son kareyi alıp modeli çalıştırır; ekran akışını yavaşlatmaz."""
    def __init__(self, model, duz=None):
        super().__init__(daemon=True)
        self.model, self.cevir, self.esik = model, False, 0.40
        self.duz, self.duz_acik = duz, duz is not None
        self.sonuc, self.kare, self.ham, self.ms, self.y = [], None, None, 0.0, 0.0

    def run(self):
        son = -1
        while calis:
            with kilit:
                jpg, say = son_jpg, kare_say
            if jpg is None or say == son:
                time.sleep(0.005); continue
            son = say
            try:
                img = Image.open(io.BytesIO(jpg)).convert("RGB")
            except Exception:
                continue
            ham = img
            if self.duz is not None and self.duz_acik:
                img = Image.fromarray(self.duz.uygula(np.asarray(img, np.float32)))   # harita sensör yönünde: çevirmeden önce
            if self.cevir:
                img, ham = img.rotate(180), ham.rotate(180)
            t = time.perf_counter()
            a = np.asarray(img)
            r = self.model.bul(a, self.esik)
            self.ms = (time.perf_counter() - t) * 1000
            self.y = float(a.mean())
            self.kare, self.ham, self.sonuc = img, ham, r


def yazi_tipi(boy):
    for ad in ("segoeui.ttf", "arial.ttf"):
        try:
            return ImageFont.truetype(ad, boy)
        except OSError:
            pass
    return ImageFont.load_default()


RENKLER = [(255, 64, 64), (64, 200, 64), (64, 128, 255), (255, 180, 0), (200, 64, 255), (0, 200, 200)]


class Pencere:
    BUYUT = 2

    def __init__(self, kok, tanima):
        self.kok, self.t = kok, tanima
        kok.title("RosCar kamera — hazır nesne tanıma (NanoDet, 80 tür)   r: çevir  +/-: eşik  d: düz alan  k: ayar  s: kaydet  q: çık")
        self.lbl = tk.Label(kok, bg="black"); self.lbl.pack()
        self.durum = tk.Label(kok, font=("Consolas", 11), anchor="w"); self.durum.pack(fill="x")
        self.ayar = tk.Label(kok, font=("Consolas", 10), anchor="w"); self.ayar.pack(fill="x")
        self.liste = tk.Label(kok, font=("Segoe UI", 12, "bold"), anchor="w", justify="left"); self.liste.pack(fill="x")
        self.font = yazi_tipi(16)
        self.say0, self.t0, self.fps, self.kayit = 0, time.time(), 0.0, 0
        kok.bind("<Key>", self.tus)
        kok.protocol("WM_DELETE_WINDOW", self.kapat)
        self.guncelle()

    def tus(self, e):
        k = e.keysym.lower()
        if k in ("q", "escape"):
            self.kapat()
        elif k == "r":
            self.t.cevir = not self.t.cevir
        elif k in ("plus", "equal", "kp_add"):
            self.t.esik = min(0.9, self.t.esik + 0.05)
        elif k in ("minus", "kp_subtract"):
            self.t.esik = max(0.1, self.t.esik - 0.05)
        elif k == "d" and self.t.duz is not None:
            self.t.duz_acik = not self.t.duz_acik
        elif k == "k":
            c = simpledialog.askstring("Kamera ayarı", "Komut (ör. parlak 50 = açık, parlak 30 = koyu, durum):", parent=self.kok)
            if c and port is not None:
                port.write(("k " + c.strip() + "\n").encode())
        elif k == "s" and self.t.ham is not None:
            os.makedirs(KLASOR, exist_ok=True); self.kayit += 1
            self.t.ham.save(os.path.join(KLASOR, f"kare_{self.kayit:05d}.jpg"), quality=95)

    def guncelle(self):
        img, sonuc = self.t.kare, list(self.t.sonuc)
        if img is not None:
            b = img.resize((img.width * self.BUYUT, img.height * self.BUYUT), Image.BILINEAR)
            d = ImageDraw.Draw(b)
            for x1, y1, x2, y2, g, c in sonuc:
                renk = RENKLER[c % len(RENKLER)]
                x1, y1, x2, y2 = [v * self.BUYUT for v in (x1, y1, x2, y2)]
                d.rectangle([x1, y1, x2, y2], outline=renk, width=3)
                yazi = f"{COCO_TR[c]} %{g * 100:.0f}"
                tw = d.textlength(yazi, font=self.font)
                ty = max(0, y1 - 22)
                d.rectangle([x1, ty, x1 + tw + 8, ty + 22], fill=renk)
                d.text((x1 + 4, ty + 1), yazi, fill=(0, 0, 0), font=self.font)
            self.foto = ImageTk.PhotoImage(b)
            self.lbl.configure(image=self.foto)
        if time.time() - self.t0 >= 1.0:
            self.fps = (kare_say - self.say0) / (time.time() - self.t0)
            self.say0, self.t0 = kare_say, time.time()
        self.durum.configure(text=f" {baglanti}   kamera {self.fps:4.1f} kare/s   model {self.t.ms:5.1f} ms"
                                  f"   eşik %{self.t.esik * 100:.0f}   kayıtlı {self.kayit}   Y={self.t.y:4.0f}")
        dz = ("yok (kalibrasyon/duz_alan.npz)" if self.t.duz is None else
              ("AÇIK " if self.t.duz_acik else "KAPALI ") + self.t.duz.tarih)
        self.ayar.configure(text=f" düz alan: {dz}   {son_ayar[7:110]}")
        adlar = sorted({COCO_TR[c] for *_, c in sonuc})
        self.liste.configure(text=" Görülen: " + (", ".join(adlar) if adlar else "—"))
        self.kok.after(30, self.guncelle)

    def kapat(self):
        global calis
        calis = False
        self.kok.destroy()


if __name__ == "__main__":
    if not os.path.exists(MODEL):
        sys.exit(f"Model yok: {MODEL}\nİndirme adresi dosyanın başında yazıyor.")
    t = Tanima(NanoDet(MODEL), DuzAlan(DUZ_ALAN) if os.path.exists(DUZ_ALAN) else None)
    threading.Thread(target=okuyucu, daemon=True).start()
    t.start()
    kok = tk.Tk()
    Pencere(kok, t)
    kok.mainloop()
