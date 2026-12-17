"""Takma ayrıntısı: LSM6DS3 modülünün yönü ve iki motor soketinin pin sırası (üstten, parça tarafı).

Pin adları tasarim.py'den: modül sağ sıra VIN 3V3 GND SCL SDA CS SA0, sol sıra OCS INT2 INT1 SCX SDX;
motor kablosu 1 Motor+ 2 Enk VCC 3 A 4 B 5 Enk GND 6 Motor-.
Kullanım: python montaj_detay.py <delikler.json> <çıkış.png>
"""
import sys, json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle, FancyArrowPatch

J, OUT = sys.argv[1:3]
d = json.load(open(J))
P = {}
for h in d["holes"]:
    P[(h["ref"], h["pad"])] = (h["x"] - 100, 100 - h["y"], h["net"])

U3A = ["VIN", "3V3", "GND", "SCL", "SDA", "CS", "SA0"]
U3B = ["OCS", "INT2", "INT1", "SCX", "SDX"]
MOT = ["M+", "VCC", "A", "B", "GND", "M−"]
NETAD = {"": "boş", "+3V3": "3,3 V", "GND": "GND", "I2C_SCL": "ESP GPIO48", "I2C_SDA": "ESP GPIO47"}

fig = plt.figure(figsize=(16, 9.2))
ax1 = fig.add_axes([0.02, 0.06, 0.40, 0.86])
ax2 = fig.add_axes([0.45, 0.50, 0.53, 0.42])
ax3 = fig.add_axes([0.45, 0.08, 0.53, 0.40])

# ---------- IMU ----------
ax = ax1
ax.add_patch(FancyBboxPatch((-6.9, -9.4), 13.8, 18.8, boxstyle="round,pad=0,rounding_size=0.8",
                            fc="#8e44ad", ec="k", lw=1.2, alpha=0.85))
ax.add_patch(FancyBboxPatch((-1.8, -1.2), 3.6, 3.2, boxstyle="square,pad=0", fc="#222", ec="k"))
ax.text(0, 0.4, "LSM6DS3", color="w", fontsize=7, ha="center", va="center")
for i, n in enumerate(U3A, 1):
    x, y, net = P[("U3A", str(i))]
    ax.add_patch(Circle((x, y), 0.85, fc="#f2c400", ec="k", lw=0.8, zorder=3))
    ax.text(x - 1.4, y, n, color="w", fontsize=9, weight="bold", ha="right", va="center")
    ax.text(x + 1.4, y, f"{i}: {NETAD.get(net, net)}", fontsize=8.5, ha="left", va="center")
for i, n in enumerate(U3B, 1):
    x, y, net = P[("U3B", str(i))]
    ax.add_patch(Circle((x, y), 0.85, fc="#f2c400", ec="k", lw=0.8, zorder=3))
    ax.text(x + 1.4, y, n, color="w", fontsize=9, weight="bold", ha="left", va="center")
    ax.text(x - 1.4, y, f"{NETAD.get(net, net)} :{i}", fontsize=8.5, ha="right", va="center")
ax.annotate("", xy=(0, 13.5), xytext=(0, 10.2), arrowprops=dict(arrowstyle="-|>", lw=2.2, color="k"))
ax.text(0, 14.2, "ÖN (kamera tarafı)", ha="center", fontsize=11, weight="bold")
ax.text(16.5, 0, "SAĞ\n(ESP USB tarafı)", ha="center", va="center", fontsize=10)
ax.text(-15.5, 0, "SOL\n(anten tarafı)", ha="center", va="center", fontsize=10)
ax.text(0, -12.3, "Yazılı yüz (VIN, 3V3 ...) YUKARI bakar.\nVIN pini ÖNDE, 7'li sıra SAĞDA.\n"
        "Böyle tutunca 5'li sıra kendiliğinden sol deliklere oturur.\n"
        "Soket YOK: modülün kendi pinleriyle, en alçak lehimle, ilk bunu tak.",
        ha="center", va="top", fontsize=10.5, bbox=dict(fc="#fff8d0", ec="#c9a400"))
ax.set_title("IMU (U3A + U3B) — ÜSTTEN, ESP'nin altına", fontsize=13, weight="bold")
ax.set_xlim(-19.5, 20.5); ax.set_ylim(-21, 16); ax.set_aspect("equal"); ax.axis("off")


# ---------- motorlar ----------
def motor(ax, ref, baslik, teker_sag):
    xs = []
    for i in range(1, 7):
        x, y, net = P[(ref, str(i))]
        xs.append(x)
        c = "#d62728" if i in (1, 6) else ("#1f6fd1" if i in (3, 4) else ("#ff9900" if i == 2 else "#333"))
        ax.add_patch(Circle((x, 0), 0.7, fc=c, ec="k", zorder=3))
        ax.text(x, 1.4, str(i), ha="center", fontsize=12, weight="bold")
        ax.text(x, -1.3, MOT[i - 1], ha="center", va="top", fontsize=11, weight="bold")
        ax.text(x, -3.2, net, ha="center", va="top", fontsize=7, color="#555", rotation=35)
    lo, hi = min(xs), max(xs)
    ax.add_patch(FancyBboxPatch((lo - 1.6, -1.0), hi - lo + 3.2, 2.0, boxstyle="round,pad=0,rounding_size=0.4",
                                fc="#c39bd3", ec="k", alpha=0.5, zorder=1))
    tx = hi + 5.5 if teker_sag else lo - 5.5
    ax.text(tx, 0, "TEKER\n(kart kenarı)", ha="center", va="center", fontsize=10, weight="bold",
            bbox=dict(fc="#eee", ec="k"))
    p1 = P[(ref, "1")][0]
    ax.annotate("1. pin dış uçta\n(tekere yakın)", xy=(p1, 0.8), xytext=(p1 + (-0.5 if teker_sag else 0.5), 5.2),
                ha="center", fontsize=9.5, arrowprops=dict(arrowstyle="->", lw=1.2))
    ax.set_title(baslik, fontsize=12.5, weight="bold")
    ax.set_xlim(lo - 11, hi + 11); ax.set_ylim(-6.5, 7.5); ax.set_aspect("equal"); ax.axis("off")


motor(ax2, "J2", "J2 — SOL motor (üstten; kartın sol-arka köşesi)", teker_sag=False)
motor(ax3, "J3", "J3 — SAĞ motor (üstten; kartın sağ-arka köşesi)", teker_sag=True)
fig.text(0.715, 0.012, "M+ / M− = motor uçları  ·  VCC = enkoder beslemesi (3,3 V)  ·  A, B = enkoder sinyalleri  ·  "
         "GND = enkoder toprağı\n⚠ Takmadan önce motorun enkoder kartındaki yazıya bak: VCC 2. damarda, GND 5. damarda olmalı.",
         ha="center", va="bottom", fontsize=10, color="#b00")
plt.savefig(OUT, dpi=140)
print("yazildi", OUT)
