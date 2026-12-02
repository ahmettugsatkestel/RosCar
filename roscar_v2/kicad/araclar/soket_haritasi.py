"""Hangi deliğe ne takılır: dişi soket / erkek pin / JST / klemens / IMU (soketsiz) / R-C / köprü teli.

Üstten (parça tarafı) görünüş; parçalar bu yüzden takılır, bacakları alttan lehimlenir.
Girdi: delik_dok.py JSON'u + toner_png.py --sade çıktısı. Ayak izi türleri tasarim.py'den.
Kullanım: python soket_haritasi.py <delikler.json> <sade.png> <çıkış.png>
"""
import os, sys, json, collections
sys.path.insert(0, os.path.join(os.environ.get("LOCALAPPDATA", ""), "claude-pylib"))
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle

J, PNG, OUT = sys.argv[1:4]
d = json.load(open(J))

# ref -> (tür, yazı)
TUR = {
    "U1A": ("disi", "U1A  DİŞİ 1x22\nESP32-S3 DevKitC"), "U1B": ("disi", "U1B  DİŞİ 1x22\nESP32-S3 DevKitC"),
    "U2A": ("disi", "U2A  DİŞİ 1x8\nTB6612"), "U2B": ("disi", "U2B  DİŞİ 1x8\nTB6612"),
    "U3A": ("imu", "U3A  IMU 7 pin\nSOKETSİZ"), "U3B": ("imu", "U3B  IMU 5 pin\nSOKETSİZ"),
    "J1": ("erkek", "J1 ERKEK 1x4\nön VL53L0X"), "J7": ("erkek", "J7 ERKEK 1x5\nsol VL53L0X"),
    "J8": ("erkek", "J8 ERKEK 1x5\nsağ VL53L0X"), "J4": ("erkek", "J4 ERKEK 1x4\nkamera"),
    "SW1": ("erkek", "SW1 ERKEK 1x3\nanahtar kablosu"), "J6": ("erkek", "J6 ERKEK 1x2\npil ölçüm"),
    "J2": ("jst", "J2 JST-PH 6\nsol motor"), "J3": ("jst", "J3 JST-PH 6\nsağ motor"),
    "J5": ("klemens", "J5 KLEMENS 2\n5 V giriş"),
    "R1": ("rc", "R1 100k"), "R2": ("rc", "R2 100k"), "R3": ("rc", "R3 10k"), "C4": ("rc", "C4 100nF"),
    "C1": ("rc", "C1 470µF (+)"), "C3": ("rc", "C3 100µF (+)"),
    "W1": ("tel", "W1 tel"), "W2": ("tel", "W2 tel"), "W3": ("tel", "W3 tel"), "W4": ("tel", "W4 tel"),
}
RENK = {"disi": "#e0457b", "erkek": "#2a6fdb", "imu": "#f2c400", "jst": "#8e44ad", "klemens": "#f07c00",
        "rc": "#7f8c8d", "tel": "#1aa340"}
ACIK = {"disi": "DİŞİ soket (modül üstüne takılır)", "erkek": "ERKEK pin (kablo takılır)",
        "imu": "IMU: soket YOK, modülün kendi pinleriyle en alçak lehimle (ilk sen tak)",
        "jst": "JST-PH 6 pin yuva (motor kablosu)", "klemens": "vidalı klemens (5 V giriş)",
        "rc": "direnç / kondansatör", "tel": "köprü teli (üstten düz tel)"}

xs = [v for s in d["outline"] for v in (s[0], s[2])]
ys = [v for s in d["outline"] for v in (s[1], s[3])]
x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
img = Image.open(PNG).convert("L")
img = img.resize((img.width // 6, img.height // 6))
a = 1 - (1 - np.asarray(img).astype(float) / 255.0) * 0.18
pay = 6.05
ext = [x0 - pay - cx, x1 + pay - cx, -(y1 + pay - cy), -(y0 - pay - cy)]

grp = collections.defaultdict(list)
for h in d["holes"]:
    grp[h["ref"]].append((h["x"] - cx, -(h["y"] - cy)))

fig, ax = plt.subplots(figsize=(13, 13.6))
ax.imshow(a, cmap="gray", vmin=0, vmax=1, extent=ext, interpolation="bilinear")
for sg in d["outline"]:
    ax.plot([sg[0] - cx, sg[2] - cx], [-(sg[1] - cy), -(sg[3] - cy)], "k-", lw=1.3)

# yazı konumu kaydırmaları (yazılar üst üste binmesin)
KAY = {"U1A": (19, -3.6), "U1B": (0, 3.6), "U2A": (-16.5, 0), "U2B": (0, -3.4), "U3A": (4.5, 0), "U3B": (-4.5, 0),
       "J1": (0, 7.3), "J7": (0, 11.5), "J8": (7.0, 7.3), "J4": (0, -8.0), "SW1": (0, -4.0), "J6": (0, 3.6),
       "J2": (0, -3.6), "J3": (0, -3.6), "J5": (0, -3.8), "W1": (3.5, 0), "W2": (3.5, 0), "W3": (-6, -2.2),
       "W4": (3.5, 0), "R1": (-2.5, 6.0), "R2": (0, 6.0), "R3": (0, 2.3), "C4": (2.0, 5.2), "C1": (0, -2.6),
       "C3": (-3.6, 0)}
for ref, pts in grp.items():
    if ref.startswith("H"):
        for px, py in pts:
            ax.add_patch(Circle((px, py), 1.6, fc="none", ec="#d62728", lw=1.6))
        continue
    t, yazi = TUR[ref]
    c = RENK[t]
    px = [p[0] for p in pts]; py = [p[1] for p in pts]
    if t == "tel":
        ax.plot(px, py, "-", color=c, lw=3.5, solid_capstyle="round", zorder=3)
    else:
        m = 1.25
        ax.add_patch(FancyBboxPatch((min(px) - m, min(py) - m), max(px) - min(px) + 2 * m, max(py) - min(py) + 2 * m,
                                    boxstyle="round,pad=0,rounding_size=0.8", fc=c, ec="k", lw=0.8, alpha=0.55, zorder=3))
    ax.scatter(px, py, s=10, c="k", zorder=4)
    dx, dy = KAY.get(ref, (0, 0))
    ax.text(np.mean(px) + dx, np.mean(py) + dy, yazi, fontsize=8.2 if t != "rc" else 7.2, weight="bold", ha="center",
            va="center", zorder=5, color="k", bbox=dict(fc="white", ec=c, lw=1.2, alpha=0.9, pad=1.2,
                                                         boxstyle="round,pad=0.25"))
ax.text(0, 52.0, "ÖN (kamera)", ha="center", fontsize=11, weight="bold")
ax.text(0, -54.0, "ARKA", ha="center", fontsize=11)
ax.text(52.5, 0, "SAĞ", rotation=90, va="center", ha="center", fontsize=11)
ax.text(-52.5, 0, "SOL", rotation=90, va="center", ha="center", fontsize=11)
ax.set_title("Hangi deliğe ne takılır — ÜSTTEN (parça tarafı)", fontsize=14, weight="bold", pad=12)
ax.set_xlim(-56, 56); ax.set_ylim(-57, 55); ax.set_aspect("equal"); ax.axis("off")
el = [plt.Line2D([], [], marker="s", ls="", ms=13, mfc=RENK[k], mec="k", alpha=0.8, label=ACIK[k]) for k in RENK]
el.append(plt.Line2D([], [], marker="o", ls="", ms=13, mfc="none", mec="#d62728", mew=1.6, label="M3 vida deliği"))
fig.legend(handles=el, loc="lower center", ncol=2, fontsize=10.5, frameon=True)
plt.tight_layout(rect=(0, 0.085, 1, 1))
plt.savefig(OUT, dpi=140)
print("yazildi", OUT)
