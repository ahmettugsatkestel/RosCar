"""Düz alan (flat-field) kalibrasyonu: mercek kenarlarındaki kararmayı ve renk kaymasını (mor / yeşil kenar) ölçer.

Önce beyaz dengesi yapılmış olmalı (beyaz_kalibre.py, aynı kâğıt, aynı yer).
Nasıl: kameranın önü 10-15 cm'den düz, mat beyaz kâğıtla TAMAMEN kaplı, kâğıt kıpırdamıyor, ışık her zamanki.
Kâğıdın yakın olması iyidir: bulanık görünür, kâğıdın dokusu haritaya girmez.

Çıktı: ../kalibrasyon/duz_alan.npz  (kanal başına 32x24 kazanç haritası; görüntüleyiciler kareye uygular)
  kazanç(x, y, kanal) = o kanalın kâğıt ortasındaki seviyesi / o noktadaki seviye
  Her kanal kendi ortasına göre: harita yalnız mercek gölgelemesini düzeltir, beyaz dengesine karışmaz
  (beyaz dengesi kartta; 2026-12-16 ilk sürüm griye göre normalliyordu, kart sıfırlanınca yanlış renk öğrendi).
Kartın ayarlarına dokunmaz. Kullanım: python duz_alan_kalibre.py [COM20]
"""
import io, os, sys, time, struct
import numpy as np
import serial
from PIL import Image

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM20"
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CIKTI = os.path.join(KOK, "kalibrasyon", "duz_alan.npz")
def port_ac(ad, baud=2000000, timeout=0.2):
    """Portu DTR/RTS'e dokunmadan açar: doğal USB portunda (USB-Serial/JTAG) açılışta bu hatlar kartı yeniden başlatıyor
    (2026-12-16: ölçüm açılış sonrası pozlama otururken alındı, renk yanlış çıktı)."""
    p = serial.Serial()
    p.port, p.baudrate, p.timeout = ad, baud, timeout
    p.dtr = False; p.rts = False
    p.open()
    return p


s = port_ac(PORT)
buf = bytearray()


def kareler(sure):
    global buf
    out, t0 = [], time.time()
    while time.time() - t0 < sure:
        buf += s.read(s.in_waiting or 1)
        while True:
            i = buf.find(b"RCAM")
            if i < 0:
                if len(buf) > 4096: del buf[:-4]
                break
            del buf[:i]
            if len(buf) < 8: break
            n = struct.unpack("<I", buf[4:8])[0]
            if n > 500000: del buf[:4]; continue
            if len(buf) < 8 + n: break
            out.append(bytes(buf[8:8 + n])); del buf[:8 + n]
    return out


kareler(3.0)                                   # pozlama otursun
ims = []
for j in kareler(3.0):
    try:
        ims.append(np.asarray(Image.open(io.BytesIO(j)).convert("RGB"), np.float32))
    except Exception:
        pass
s.close()
if len(ims) < 5:
    raise SystemExit("Kare gelmedi: kart takılı mı, başka program COM portunu tutuyor mu?")
ort = np.mean(ims, axis=0)                     # gürültüyü azalt: ~30 karenin ortalaması
h, w, _ = ort.shape
GX, GY = 32, 24
# her hücrenin ortalaması (kâğıt dokusu ve JPEG blokları düzleşir)
hucre = ort[:h // GY * GY, :w // GX * GX].reshape(GY, h // GY, GX, w // GX, 3).mean(axis=(1, 3))
orta = hucre[GY // 2 - 3:GY // 2 + 3, GX // 2 - 4:GX // 2 + 4].reshape(-1, 3).mean(0)
gri = orta.mean()
y = hucre.mean(2)
print(f"{len(ims)} kare. Orta R/G/B = {orta[0]:.0f}/{orta[1]:.0f}/{orta[2]:.0f}   "
      f"köşe/orta parlaklık = {np.percentile(y, 2) / y[GY // 2, GX // 2]:.2f}")
# Kâğıt mı? Orta bölge düz olmalı, hiçbir yer çok koyu ya da patlamış olmamalı.
orta_std = ort[h // 4:3 * h // 4, w // 4:3 * w // 4].mean(2).std()
if orta_std > 12:
    raise SystemExit(f"DURDU: ortası düz değil (std {orta_std:.0f} > 12). Kâğıt tüm görüntüyü kaplıyor mu? Hiçbir şey yazılmadı.")
if gri < 60 or hucre.max() > 250:
    raise SystemExit(f"DURDU: kâğıt çok koyu ya da patlamış (orta {gri:.0f}, en çok {hucre.max():.0f}). Işığı değiştir. Hiçbir şey yazılmadı.")
if np.abs(orta / gri - 1).max() > 0.08:
    print("UYARI: kâğıdın ortası nötr değil: kartın beyaz dengesi bu ışığa uymuyor (beyaz_kalibre.py). Harita yalnız gölgelemeyi düzeltir.")
kaz = np.clip(orta / np.maximum(hucre, 1), 0.5, 4.0).astype(np.float32)
os.makedirs(os.path.dirname(CIKTI), exist_ok=True)
np.savez(CIKTI, kazanc=kaz, boy=np.array([w, h]), tarih=time.strftime("%Y-%m-%d %H:%M"))
for ad, k in zip("RGB", np.moveaxis(kaz, 2, 0)):
    print(f"  {ad} kazancı  en az {k.min():.2f}  en çok {k.max():.2f}  (sol kenar {k[:, :3].mean():.2f}, sağ kenar {k[:, -3:].mean():.2f})")
print("yazıldı:", CIKTI)
