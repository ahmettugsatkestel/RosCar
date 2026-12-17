"""Kamera kartından JPEG kareleri okur (ROS'a bağlı değil, tek başına denenebilir).

İki kaynak:
  seri  : kamera_seri.ino yazılımı. Çerçeve b'RCAM' + uint32 (little-endian) boy + JPEG.
          Ubuntu'da kartın doğal USB portu /dev/ttyACM0 olur (CH343 portu /dev/ttyUSB0 / ttyACM1).
  http  : CameraWebServer yazılımı (Wi-Fi). http://<kamera IP>:81/stream  (multipart, her parçada Content-Length)
Kareler olduğu gibi (yeniden sıkıştırmadan) döner.
"""
import struct
import urllib.request


def port_ac(ad, baud=2000000, timeout=0.5):
    """Portu DTR/RTS'e dokunmadan açar: kartın doğal USB portunda bu hatlar açılışta kartı yeniden başlatıyor."""
    import serial
    p = serial.Serial()
    p.port, p.baudrate, p.timeout = ad, baud, timeout
    p.dtr = False
    p.rts = False
    p.open()
    return p


class RcamCozucu:
    """Bayt akışından RCAM çerçevelerini ayıklar. Arada gelen metin satırları (KAMERA ...) metin listesine düşer."""
    EN_BUYUK = 500000

    def __init__(self):
        self.buf = bytearray()

    def besle(self, veri):
        """Yeni baytları ekler; (kareler, metin_satirlari) döner."""
        self.buf += veri
        kareler, metin = [], b""
        while True:
            i = self.buf.find(b"RCAM")
            if i < 0:
                if len(self.buf) > 4096:
                    metin += bytes(self.buf[:-4])
                    del self.buf[:-4]
                break
            if i > 0:
                metin += bytes(self.buf[:i])
                del self.buf[:i]
            if len(self.buf) < 8:
                break
            n = struct.unpack("<I", self.buf[4:8])[0]
            if n > self.EN_BUYUK:
                del self.buf[:4]
                continue
            if len(self.buf) < 8 + n:
                break
            kareler.append(bytes(self.buf[8:8 + n]))
            del self.buf[:8 + n]
        satirlar = [l.strip() for l in metin.decode("utf-8", "replace").splitlines() if l.startswith("KAMERA")]
        return kareler, satirlar


def seri_kareler(port, baud=2000000, calisiyor=lambda: True, metin=None):
    """Seri porttan JPEG kareleri üretir. metin: KAMERA satırları için isteğe bağlı fonksiyon."""
    s = port_ac(port, baud)
    c = RcamCozucu()
    try:
        while calisiyor():
            kareler, satirlar = c.besle(s.read(s.in_waiting or 1))
            if metin:
                for l in satirlar:
                    metin(l)
            for k in kareler:
                yield k
    finally:
        s.close()


def mjpeg_kareler(url, calisiyor=lambda: True, zaman_asimi=5.0):
    """multipart/x-mixed-replace akışından JPEG kareleri üretir (Content-Length başlığıyla)."""
    r = urllib.request.urlopen(url, timeout=zaman_asimi)
    try:
        while calisiyor():
            # parça başlıkları: boş satıra kadar
            boy = None
            satir = r.readline()
            if not satir:
                return
            while satir not in (b"\r\n", b"\n"):
                if satir.lower().startswith(b"content-length:"):
                    boy = int(satir.split(b":", 1)[1].strip())
                satir = r.readline()
                if not satir:
                    return
            if boy is None:
                continue                       # sınır satırı ya da başlıksız parça: atla
            veri = r.read(boy)
            if len(veri) == boy and veri[:2] == b"\xff\xd8":
                yield veri
    finally:
        r.close()
