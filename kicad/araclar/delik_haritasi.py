"""Delik haritası (Dremel için): her delik çapına göre renkli, bakır görüntüsünün üstünde.

İki görünüş: BAKIR TARAFINDAN (kartı elinde bakır yüzü sana bakarken; delerken gördüğün) ve
ÜSTTEN (parça tarafı). Girdi: delik_dok.py'nin JSON'u + toner_png.py --sade çıktısı (1200 dpi, 6 mm pay).
Kullanım: python delik_haritasi.py <delikler.json> <sade.png> <çıkış.png>
"""
import os, sys, json, collections
sys.path.insert(0, os.path.join(os.environ.get("LOCALAPPDATA", ""), "claude-pylib"))
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

J, PNG, OUT = sys.argv[1:4]
d = json.load(open(J))
H = d["holes"]
RENK = {0.8: "#1f6fd1", 1.0: "#1aa340", 1.3: "#f08a00", 3.2: "#d62728"}
xs = [v for s in d["outline"] for v in (s[0], s[2])]
ys = [v for s in d["outline"] for v in (s[1], s[3])]
x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
cx, cy = (x0 + x1) / 2, (y0 + y1) / 2

# bakır görüntüsü (üstten görünüş, kart kutusu + 6 mm pay + 0,05 kenar çizgisi)
img = Image.open(PNG).convert("L")
img = img.resize((img.width // 6, img.height // 6))
a = np.asarray(img).astype(float) / 255.0
a = 1 - (1 - a) * 0.28                      # bakırı soluk gri yap
pay = 6 + 0.05
ext_top = [x0 - pay - cx, x1 + pay - cx, -(y1 + pay - cy), -(y0 - pay - cy)]

# parça adlarının yeri: deliklerinin ortası
grp = collections.defaultdict(list)
for h in H:
    grp[h["ref"]].append((h["x"], h["y"]))

fig, axs = plt.subplots(1, 2, figsize=(17, 9.6))
for ax, ayna, baslik in ((axs[0], True, "BAKIR TARAFINDAN (delerken böyle görürsün)"),
                         (axs[1], False, "ÜSTTEN (parça tarafı, KiCad görünüşü)")):
    s = -1 if ayna else 1
    im = a[:, ::-1] if ayna else a
    ext = [-ext_top[1], -ext_top[0], ext_top[2], ext_top[3]] if ayna else ext_top
    ax.imshow(im, cmap="gray", vmin=0, vmax=1, extent=ext, interpolation="bilinear")
    for sg in d["outline"]:
        ax.plot([s * (sg[0] - cx), s * (sg[2] - cx)], [-(sg[1] - cy), -(sg[3] - cy)], "k-", lw=1.2)
    for h in H:
        r = max(h["d"] / 2, 0.45) * 1.6
        ax.add_patch(Circle((s * (h["x"] - cx), -(h["y"] - cy)), r, fc=RENK[h["d"]], ec="k", lw=0.4, zorder=3))
    for ref, pts in grp.items():
        mx = np.mean([p[0] for p in pts]); my = np.mean([p[1] for p in pts])
        if ref.startswith("H"):
            continue
        ax.text(s * (mx - cx), -(my - cy) + (2.6 if ref.startswith(("U1", "W")) else 0), ref, fontsize=8, weight="bold",
                ha="center", va="center", zorder=4, bbox=dict(fc="white", ec="none", alpha=0.75, pad=0.6))
    ax.text(0, 52.5, "ÖN (kamera)", ha="center", fontsize=10, weight="bold")
    ax.text(0, -54.5, "ARKA", ha="center", fontsize=10)
    ax.text(s * 52.5, 0, "SAĞ" if not ayna else "SAĞ", rotation=90, va="center", ha="center", fontsize=10)
    ax.text(-s * 52.5, 0, "SOL", rotation=90, va="center", ha="center", fontsize=10)
    ax.set_title(baslik, fontsize=13, weight="bold", pad=14)
    ax.set_xlim(-56, 56); ax.set_ylim(-57, 56); ax.set_aspect("equal"); ax.axis("off")

say = collections.Counter(h["d"] for h in H)
ad = {0.8: "C4, motor soketleri J2/J3", 1.0: "pin başlıkları, soketler, R/C, köprü telleri", 1.3: "güç girişi J5",
      3.2: "4 vida deliği (M3)"}
el = [plt.Line2D([], [], marker="o", ls="", ms=12, mfc=RENK[k], mec="k",
                 label=f"Ø{k:.1f} mm uç : {say[k]} delik  ({ad[k]})") for k in sorted(say)]
fig.legend(handles=el, loc="lower center", ncol=2, fontsize=11, frameon=True,
           title=f"Toplam {len(H)} delik  —  pedlerin ortasındaki küçük beyaz nokta = delik yeri", title_fontsize=11)
plt.tight_layout(rect=(0, 0.09, 1, 0.96))
plt.savefig(OUT, dpi=150)
print("yazildi", OUT, dict(say))
