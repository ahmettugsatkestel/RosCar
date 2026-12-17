"""Toner transferi için A4 PDF: sade 1:1 alt bakır görüntüsünden 2 kopya + 50 mm ölçek + baskı notu.

WhatsApp'ta fotoğraf olarak gönderilen PNG küçültülüp JPEG'e çevrilir (ölçü bozulur); PDF'i BELGE olarak
gönderilir. PDF sayfası tam A4 (210 x 297 mm), görüntü 1200 dpi gömülü → %100 basılınca 1:1.
Kullanım: python toner_a4.py <sade_1200dpi.png> <çıkış.pdf>
"""
import os, sys
sys.path.insert(0, os.path.join(os.environ.get("LOCALAPPDATA", ""), "claude-pylib"))
from PIL import Image, ImageDraw, ImageFont

SRC, OUT = sys.argv[1], sys.argv[2]
DPI = 1200
MM = DPI / 25.4
kart = Image.open(SRC).convert("1")
W, H = int(round(210 * MM)), int(round(297 * MM))
sayfa = Image.new("1", (W, H), 1)
kw, kh = kart.size
ust = int(12 * MM)
ara = int(8 * MM)
for k in range(2):
    sayfa.paste(kart, ((W - kw) // 2, ust + k * (kh + ara)))
d = ImageDraw.Draw(sayfa)
try:
    f = ImageFont.truetype("arial.ttf", int(3.2 * MM))
    fk = ImageFont.truetype("arial.ttf", int(2.6 * MM))
except OSError:
    f = fk = ImageFont.load_default()
y = ust + 2 * kh + ara + int(6 * MM)
x = int(20 * MM)
d.rectangle([x, y, x + int(round(50 * MM)), y + int(1.2 * MM)], fill=0)
for i in range(0, 51, 10):
    xi = x + int(round(i * MM))
    d.rectangle([xi, y - int(1.5 * MM), xi + int(0.25 * MM), y], fill=0)
d.text((x + int(54 * MM), y - int(2.2 * MM)), "50 mm (cetvelle kontrol et)", fill=0, font=fk)
d.text((x, y + int(4 * MM)), "GERCEK BOYUT %100  |  sayfaya sigdir KAPALI  |  aynalama YOK  |  LAZER yazici, en koyu toner",
       fill=0, font=f)
d.text((x, y + int(9 * MM)), "RosCar v2 alt bakir - kart 96 x 96 mm", fill=0, font=fk)
sayfa.save(OUT, "PDF", resolution=DPI)
print("yazildi", OUT, f"{W}x{H} px = 210 x 297 mm @ {DPI} dpi, kopya 2, alt bilgi y={y / MM:.0f} mm")
