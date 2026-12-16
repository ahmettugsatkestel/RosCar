"""FOMO hedef nesneleri: labirent duvarına yapıştırılacak 4 şekil kartı (A4, %100 ölçek basılır).

Sınıflar: daire, ucgen, kare, arti (siyah dolu şekil, beyaz kart).
Sayfa 1: 6,5 cm kart (şekil ~5,2 cm), her şekilden 3 tane.
Sayfa 2: 4,8 cm kart (şekil ~3,6 cm), her şekilden 5 tane -> farklı boy = model mesafeye alışır.
Kullanım: python sekil_kartlari.py <çıkış.pdf>
"""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Rectangle, Polygon

OUT = sys.argv[1]
A4W, A4H = 210.0, 297.0
SEKILLER = ["daire", "ucgen", "kare", "arti"]


def sekil(ax, ad, cx, cy, s):
    """s: şeklin dış ölçüsü (mm). Tüm şekiller aynı kutuya sığar, alanları yakın olsun."""
    r = s / 2
    if ad == "daire":
        ax.add_patch(Circle((cx, cy), r, fc="k", ec="none"))
    elif ad == "kare":
        k = s * 0.86
        ax.add_patch(Rectangle((cx - k / 2, cy - k / 2), k, k, fc="k", ec="none"))
    elif ad == "ucgen":
        h = s * 0.92
        ax.add_patch(Polygon([(cx - r, cy - h / 2), (cx + r, cy - h / 2), (cx, cy + h / 2)], fc="k", ec="none"))
    elif ad == "arti":
        t = s * 0.32
        ax.add_patch(Rectangle((cx - r, cy - t / 2), s, t, fc="k", ec="none"))
        ax.add_patch(Rectangle((cx - t / 2, cy - r), t, s, fc="k", ec="none"))


def sayfa(pdf, kart, kolon, satir, oran, baslik):
    fig = plt.figure(figsize=(A4W / 25.4, A4H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A4W); ax.set_ylim(0, A4H); ax.axis("off")
    gx = (A4W - kolon * kart) / 2
    gy = (A4H - satir * kart) / 2
    i = 0
    for r in range(satir):
        for c in range(kolon):
            x0 = gx + c * kart
            y0 = A4H - gy - (r + 1) * kart
            ax.add_patch(Rectangle((x0, y0), kart, kart, fc="none", ec="#bbbbbb", lw=0.4, ls="--"))
            ad = SEKILLER[i % 4]
            sekil(ax, ad, x0 + kart / 2, y0 + kart / 2, kart * oran)
            ax.text(x0 + 1.5, y0 + 1.2, ad, fontsize=5, color="#aaaaaa")
            i += 1
    ax.text(A4W / 2, A4H - 11, baslik, ha="center", fontsize=9)
    ax.text(A4W / 2, 10, "Yazdırırken ölçek %100 (Gerçek boyut), 'sayfaya sığdır' KAPALI. "
            "Kontrol: kesik çizgili kare kenarı cetvelle "
            f"{kart / 10:.1f} cm olmalı. Mat kâğıt kullan (parlak kâğıt ışığı yansıtır).",
            ha="center", fontsize=6.5, color="#555555")
    pdf.savefig(fig)
    plt.close(fig)


with PdfPages(OUT) as pdf:
    sayfa(pdf, 65.0, 3, 4, 0.80, "RosCar FOMO hedef kartları — BÜYÜK (6,5 cm), her şekilden 3")
    sayfa(pdf, 48.0, 4, 5, 0.76, "RosCar FOMO hedef kartları — KÜÇÜK (4,8 cm), her şekilden 5")
print("yazildi", OUT)
