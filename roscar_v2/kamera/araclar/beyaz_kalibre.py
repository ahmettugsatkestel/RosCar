"""Beyaz kâğıtla renk (beyaz dengesi) kalibrasyonu — kamera_seri yazılımı yüklü kartta.

Nasıl: kameranın önünü 10-15 cm'den düz, mat bir beyaz kâğıtla tamamen kapla; ışık her zamanki oda ışığı olsun.
Betik sensörün R ve B kazançlarını, kâğıdın ortasında R = G = B olana kadar birkaç turda ayarlar ve
sonunda kamera_seri.ino'ya yazılacak değerleri basar.

Sensör yazmaçları (OV5640; davranışı bu kartta ölçülerek doğrulandı, bkz. kamera_seri.ino):
  0x5001 bit0  beyaz dengesi kazanç katı açık/kapalı (awb 0 iken kapalı -> kazançlar 1x, görüntü yeşilimsi)
  0x3406 bit0  beyaz dengesi elle (1) / otomatik (0)
  0x3400/01 R, 0x3402/03 G, 0x3404/05 B kazancı: 12 bit, 0x400 = 1x
Kullanım: python beyaz_kalibre.py [COM9]
"""
import sys, time, struct, io
import serial
from PIL import Image, ImageStat

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM9"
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


def komut(c):
    s.write(("k " + c + "\n").encode()); time.sleep(0.03)


def kareler(sure):
    """sure saniye boyunca gelen JPEG'leri döndürür (metin satırları atılır)."""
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


def olc(sure=1.5):
    """Görüntünün ortadaki %60'lık kısmında R, G, B ortalaması ve düzgünlük (kâğıt kaplıyor mu)."""
    rs, gs, bs, sap = [], [], [], []
    for j in kareler(sure):
        try:
            im = Image.open(io.BytesIO(j)).convert("RGB")
        except Exception:
            continue
        w, h = im.size
        orta = im.crop((int(w * .2), int(h * .2), int(w * .8), int(h * .8)))
        st = ImageStat.Stat(orta)
        r, g, b = st.mean
        rs.append(r); gs.append(g); bs.append(b)
        sap.append(ImageStat.Stat(orta.convert("L")).stddev[0])
    if not rs:
        raise SystemExit("Kare gelmedi: kart takılı mı, başka program (görüntüleyici, Arduino seri monitörü) COM portunu tutuyor mu?")
    n = len(rs)
    return sum(rs) / n, sum(gs) / n, sum(bs) / n, sum(sap) / n


def kazanc_yaz(rg, gg, bg):
    for taban, v in ((0x3400, rg), (0x3402, gg), (0x3404, bg)):
        v = max(0x100, min(0xfff, int(round(v))))
        komut(f"r 0x{taban:04x} 0xff 0x{(v >> 8) & 0x0f:02x}")
        komut(f"r 0x{taban + 1:04x} 0xff 0x{v & 0xff:02x}")


input("Beyaz kâğıdı kameranın önüne (10-15 cm, görüntünün tamamını kaplasın) tut ve Enter'a bas... ")
kareler(1.0)
r, g, b, sap = olc()
print(f"başlangıç: R/G/B = {r:.0f}/{g:.0f}/{b:.0f}   düzgünlük (std) {sap:.1f}")
# 2026-12-05: kâğıt yokken çalıştırıldı, std ~20 ile 25 sınırını geçti ve sahneye göre yanlış kazanç buldu.
# Düz bir kâğıtta ortadaki bölgenin std'si küçük olur; sınır 12.
if sap > 12:
    raise SystemExit("DURDU: görüntü düz bir kâğıt gibi değil (std > 12). Kâğıt görüntünün tamamını kaplıyor mu? "
                     "Hiçbir ayar değiştirilmedi.")
if g < 40:
    raise SystemExit("DURDU: görüntü çok koyu; kâğıdı daha aydınlık bir yerde tut. Hiçbir ayar değiştirilmedi.")

import math
# Her kanal için (log kazanç, log oran) noktalarından kesen (secant) yöntemiyle oran = 1 olacak kazanç bulunur.
# İlk sürüm hatayı sabit 1,5 üsle düzeltiyordu; sensörün tepkisi ~1,2-1,3 üslü olduğundan her turda aşırı /
# eksik gidip geldi (R/G 0,67 -> 1,35 -> 0,75 ...). Başlangıç 1x.
rg, gg, bg = 0x400, 0x400, 0x400
komut("r 0x3406 0x01 0x01")        # beyaz dengesi elle
kazanc_yaz(rg, gg, bg)
komut("r 0x5001 0x01 0x01")        # kazanç katını aç
gecmis = {"R": [], "B": []}
en_iyi = None


def yeni_kazanc(k, kaz, oran):
    gecmis[k].append((math.log(kaz), math.log(oran)))
    egim = 1.25
    if len(gecmis[k]) >= 2:
        (x1, y1), (x2, y2) = gecmis[k][-2], gecmis[k][-1]
        if abs(x2 - x1) > 1e-3:
            egim = min(2.0, max(0.6, (y2 - y1) / (x2 - x1)))
    x = math.log(kaz) - math.log(oran) / egim
    x = min(math.log(kaz) + 0.3, max(math.log(kaz) - 0.3, x))   # bir turda en çok ~%35
    return math.exp(x)


for tur in range(1, 10):
    kareler(1.5)                   # yeni kazanç + pozlama otursun
    r, g, b, sap = olc()
    hata = abs(r / g - 1) + abs(b / g - 1)
    print(f"tur {tur}: kazanç R {rg / 1024:.3f}x  B {bg / 1024:.3f}x  ->  R/G/B = {r:.0f}/{g:.0f}/{b:.0f}"
          f"   (R/G {r / g:.3f}, B/G {b / g:.3f})  std {sap:.0f}")
    if en_iyi is None or hata < en_iyi[0]:
        en_iyi = (hata, rg, bg, r, g, b)
    if abs(r / g - 1) < 0.02 and abs(b / g - 1) < 0.02:
        break
    rg = yeni_kazanc("R", rg, r / g)
    bg = yeni_kazanc("B", bg, b / g)
    kazanc_yaz(rg, gg, bg)

hata, rg, bg, r, g, b = en_iyi
kazanc_yaz(rg, gg, bg)             # en iyi ölçülen değerde bırak
print("\nSONUÇ (ölçülen en iyi tur) — kamera_seri.ino setup() içine yazılacak:")
print(f"  R kazancı 0x{int(rg):03x} ({rg / 1024:.3f}x), G 0x400, B kazancı 0x{int(bg):03x} ({bg / 1024:.3f}x)")
print(f"  o turdaki ölçüm R/G/B = {r:.0f}/{g:.0f}/{b:.0f}")
s.close()
