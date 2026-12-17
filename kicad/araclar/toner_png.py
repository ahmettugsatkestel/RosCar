"""Toner transferi (laminasyon) için alt bakırı 1:1 PNG olarak verir.

kicad-cli ile B.Cu + Edge.Cuts PDF'i (siyah-beyaz, pedlerde küçük delik işareti) alınır,
DPI ayarlı PNG'ye çizilir, kartın çevresi 6 mm pay bırakılarak kırpılır ve altına 50 mm'lik
ölçek çubuğu eklenir (baskı sonrası cetvelle kontrol için).
AYNALANMAZ: kağıdın toner yüzü bakıra kapanınca görüntü doğru yöne döner (cikti.py ile aynı kural).

Kullanım: python toner_png.py <pcb> <çıkış.png> [dpi=1200] [--sade]
"""
import os, sys, subprocess, tempfile
sys.path.insert(0, os.path.join(os.environ.get("LOCALAPPDATA", ""), "claude-pylib"))
import pypdfium2 as pdfium
from PIL import Image, ImageDraw, ImageFont, ImageOps

PCB, OUT = sys.argv[1], sys.argv[2]
DPI = int(sys.argv[3]) if len(sys.argv) > 3 else 1200
SADE = "--sade" in sys.argv          # yalnız kart: ölçek çubuğu ve yazı yok
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
MM = DPI / 25.4

pdf = os.path.join(tempfile.mkdtemp(), "bakir.pdf")
subprocess.run([CLI, "pcb", "export", "pdf", "--mode-single", "-l", "B.Cu,Edge.Cuts", "--black-and-white",
                "--drill-shape-opt", "1", "--erd", "--ev", "--check-zones", "-o", pdf, PCB], check=True)

page = pdfium.PdfDocument(pdf)[0]
img = page.render(scale=DPI / 72).to_pil().convert("L")
img = img.point(lambda v: 0 if v < 128 else 255)             # saf siyah / beyaz (toner için gri yok)

# kartın sınırı (siyah piksellerin kutusu) + 6 mm pay
x0, y0, x1, y1 = ImageOps.invert(img).getbbox()
pay = int(6 * MM)
img = img.crop((x0 - pay, y0 - pay, x1 + pay, y1 + pay + (0 if SADE else int(14 * MM))))
w, h = img.size

# 50 mm ölçek çubuğu (altta) — sade kipte yok
if not SADE:
    d = ImageDraw.Draw(img)
    bx, by = pay, h - int(11 * MM)
    d.rectangle([bx, by, bx + int(round(50 * MM)), by + int(1.2 * MM)], fill=0)
    for k in range(0, 51, 10):
        x = bx + int(round(k * MM))
        d.rectangle([x, by - int(1.5 * MM), x + max(1, int(0.25 * MM)), by], fill=0)
    try:
        f = ImageFont.truetype("arial.ttf", int(2.6 * MM))
    except OSError:
        f = ImageFont.load_default()
    d.text((bx, by + int(2.5 * MM)), f"50 mm | %100 bas | {DPI} dpi | aynalama yok", fill=0, font=f)

img = img.convert("1")
img.save(OUT, dpi=(DPI, DPI))
print(f"yazildi {OUT}  {w}x{h} px  = {w / MM:.1f} x {h / MM:.1f} mm  @ {DPI} dpi")
print(f"kart kutusu: {(x1 - x0) / MM:.2f} x {(y1 - y0) / MM:.2f} mm")
