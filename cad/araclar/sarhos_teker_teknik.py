"""Sarhoş teker v2 teknik resmi (ölçülerin kontrolü için).
Siyah = kullanıcının verdiği ölçü, kırmızı + '?' = varsayım (doğrulanacak).
Model: cad/sw/sarhos_teker_v2.SLDPRT (Y yukarı, y=0 zemin / bilye altı).
Kullanım: python sarhos_teker_teknik.py <çıkış.png>
"""
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle

OUT = sys.argv[1]
# kulak: vida arası 17, kulak uçları arası 21,5 (kullanıcı 2026-11-25)
C = 8.5                                 # vida / kulak merkezi
O = 10.75                               # kulak dış ucu
R = O - C                               # kulak yarıçapı 2,25
XJ = (64 - R ** 2 + C ** 2) / (2 * C)   # boyun x = 7,72
YJ = (64 - XJ ** 2) ** 0.5              # boyun yarı genişliği 2,11
h = 1.0
K, S = "red", "black"
fig, (a1, a2) = plt.subplots(1, 2, figsize=(16, 8.5), gridspec_kw={"width_ratios": [1.15, 1]})
for a in (a1, a2):
    a.set_aspect("equal"); a.axis("off")


def dim(ax, p, q, off, text, c=S, vert=False):
    """p, q ölçülen noktalar; off çizginin kayması (yatayda y, dikeyde x yönünde)."""
    if vert:
        x = p[0] + off
        ax.plot([p[0], x + 0.4 * np.sign(off)], [p[1]] * 2, c=c, lw=0.5)
        ax.plot([q[0], x + 0.4 * np.sign(off)], [q[1]] * 2, c=c, lw=0.5)
        ax.annotate("", (x, p[1]), (x, q[1]), arrowprops=dict(arrowstyle="<->", color=c, lw=0.8, shrinkA=0, shrinkB=0))
        ax.text(x - 0.35, (p[1] + q[1]) / 2, text, color=c, rotation=90, ha="right", va="center", fontsize=10)
    else:
        y = p[1] + off
        ax.plot([p[0]] * 2, [p[1], y + 0.4 * np.sign(off)], c=c, lw=0.5)
        ax.plot([q[0]] * 2, [q[1], y + 0.4 * np.sign(off)], c=c, lw=0.5)
        ax.annotate("", (p[0], y), (q[0], y), arrowprops=dict(arrowstyle="<->", color=c, lw=0.8, shrinkA=0, shrinkB=0))
        ax.text((p[0] + q[0]) / 2, y + (0.3 if off > 0 else -0.3), text, color=c, ha="center",
                va="bottom" if off > 0 else "top", fontsize=10)


def hatch(ax, pts, **kw):
    ax.add_patch(Polygon(pts, closed=True, fc="#dfe4ea", ec="k", lw=1.2, hatch="////", **kw))


# ---------------- A-A kesiti (önden, kulak eksenlerinden) ----------------
a1.set_title("A-A KESİTİ (kulak eksenlerinden)   ölçek 4:1", fontsize=12)
for s in (1, -1):
    m = lambda pts: [(s * x, y) for x, y in pts]
    hatch(a1, m([(4.8, 3), (8, 3), (8, 7), (C - h, 7), (C - h, 14), (5.2, 14), (5.2, 5), (5.1, 4)]))   # gövde + kulak iç
    hatch(a1, m([(C + h, 7), (O, 7), (O, 14), (C + h, 14)]))                                      # kulak dış
    hatch(a1, m([(C + h, 14), (O, 14), (O, 15), (C + h, 15)]))                                    # kapak kulak
a1.add_patch(Polygon([(-C + h, 14), (C - h, 14), (C - h, 15), (-C + h, 15)], fc="#c9d8f0", ec="k", lw=1.2, hatch="\\\\\\\\"))
a1.add_patch(Circle((0, 5), 5, fc="#b9bec6", ec="k", lw=1.2))
a1.plot([-16, 16], [0, 0], c="#8a6", lw=2); a1.text(-16, -0.5, "zemin", color="#8a6", va="top")
for x in (-C, C, 0):
    a1.plot([x, x], [-1 if x == 0 else 6, 16], "k-.", lw=0.5)
# ölçüler
dim(a1, (-O, 15), (-O, 0), -3.2, "15  (toplam boy)", vert=True)
dim(a1, (-8, 3), (-8, 0), -1.2, "3", vert=True)
dim(a1, (O, 15), (O, 14), 7.8, "1 (kapak)", vert=True)
dim(a1, (O, 14), (O, 7), 1.6, "7 (vida yuvası)", vert=True)
dim(a1, (O, 14), (O, 3), 4.6, "11 ?", c=K, vert=True)
dim(a1, (-8, 3), (8, 3), -6.0, "Ø16 (gövde)")
dim(a1, (-5, 5), (5, 5), -9.5, "Ø10 ? (bilye)", c=K)
dim(a1, (-4.8, 3), (4.8, 3), -3.8, "Ø9,6 ? (alt ağız)", c=K)
dim(a1, (-5.2, 12), (5.2, 12), 0.01, "Ø10,4 ? (bilye yuvası)", c=K)
dim(a1, (-C, 15), (C, 15), 2.2, "17 (vida arası)")
dim(a1, (C - h, 15), (C + h, 15), 0.9, "Ø2")
a1.annotate("bilye merkezi y=5 ?", (0, 5), (-20, 18), color=K, fontsize=9, arrowprops=dict(arrowstyle="->", color=K, lw=0.6))
a1.annotate("kulak altı açık ?\n(kulak üstte asılı)", (O - 1, 7), (13, 4.2), color=K, fontsize=9,
            arrowprops=dict(arrowstyle="->", color=K, lw=0.6))
a1.set_xlim(-21, 24); a1.set_ylim(-14, 23)

# ---------------- Üstten görünüş ----------------
a2.set_title("ÜSTTEN GÖRÜNÜŞ   ölçek 4:1", fontsize=12)
# birleşik dış hat: gövde R8 + kulak R4 (x = ±10)
xi, yi = XJ, YJ
t = np.linspace(-np.arctan2(yi, 10 - xi) if False else 0, 0, 1)
pts = []
def arc(cx, r, a0, a1_, n=60):
    return [(cx + r * np.cos(a), r * np.sin(a)) for a in np.linspace(a0, a1_, n)]
ab = np.arctan2(yi, xi); al = np.arctan2(yi, xi - C)
pts += arc(C, R, -al, al)                    # sağ kulak (dış)
pts += arc(0, 8, ab, np.pi - ab)              # gövde üst
pts += arc(-C, R, np.pi - al, np.pi + al)    # sol kulak
pts += arc(0, 8, np.pi + ab, 2 * np.pi - ab)  # gövde alt
a2.add_patch(Polygon(pts, closed=True, fc="#c9d8f0", ec="k", lw=1.4))
for x in (-C, C):
    a2.add_patch(Circle((x, 0), h, fc="w", ec="k", lw=1.2))
a2.add_patch(Circle((0, 0), 5, fc="none", ec="k", lw=0.8, ls="--"))
a2.add_patch(Circle((0, 0), 8, fc="none", ec="k", lw=0.6, ls=":"))
a2.plot([-16, 16], [0, 0], "k-.", lw=0.5); a2.plot([0, 0], [-10, 10], "k-.", lw=0.5)
for x in (-C, C):
    a2.plot([x, x], [-5, 5], "k-.", lw=0.5)
a2.text(-15.5, 0.4, "A", fontsize=12, weight="bold"); a2.text(14.8, 0.4, "A", fontsize=12, weight="bold")
dim(a2, (-O, -4), (O, -4), -7.5, "21,5 (kulak uçları arası)")
dim(a2, (-C, -4), (C, -4), -4.5, "17 (vida arası)")
dim(a2, (-8, 8), (8, 8), 2.0, "Ø16")
dim(a2, (XJ, YJ), (XJ, -YJ), -2.2, "4,2 (boyun)", vert=True)
dim(a2, (XJ, 3.4), (O, 3.4), 2.0, "3,0")
dim(a2, (C - R, -3.0), (O, -3.0), -0.01, "Ø4,5")
a2.annotate("2× Ø2", (-C - 0.9, 0.9), (-17, 8), fontsize=10, arrowprops=dict(arrowstyle="->", lw=0.6))
a2.annotate("bilye Ø10 ? (gizli)", (3.5, -3.6), (5, -15.5), color=K, fontsize=9, arrowprops=dict(arrowstyle="->", color=K, lw=0.6))
a2.set_xlim(-20, 20); a2.set_ylim(-19, 15)

fig.text(0.01, 0.015,
         "Sarhoş teker v2 (N20 mini)  ·  siyah = verilen ölçü   ·   kırmızı + ? = varsayım, doğrulanacak   ·   "
         "kapak ayrı parça, 1 mm   ·   model: cad/sw/sarhos_teker_v2.SLDPRT",
         fontsize=9)
plt.tight_layout()
plt.savefig(OUT, dpi=170)
print("yazildi", OUT)
