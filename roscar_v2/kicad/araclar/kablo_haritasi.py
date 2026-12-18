"""3 VL53L0X + kamera kablo haritası: kartın ön kısmı ÜSTTEN (parça tarafı), her pinin sinyali ve modülde nereye gittiği.

Pin konumu ve sinyal adı delikler.json'dan (delik_dok.py, PCB'den); şema netlistiyle 2026-12-17'de karşılaştırıldı.
Kullanım: python kablo_haritasi.py <delikler.json> <sade.png> <çıkış.png>
"""
import os, sys, json
sys.path.insert(0, os.path.join(os.environ.get("LOCALAPPDATA", ""), "claude-pylib"))
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle

J, PNG, OUT = sys.argv[1:4]
d = json.load(open(J))

RENK = {"+3V3": "#d62728", "+5V": "#ff7f0e", "GND": "#222222", "I2C_SCL": "#e6b800", "I2C_SDA": "#1f77b4",
        "XSHUT_L": "#2ca02c", "XSHUT_R": "#2ca02c", "CAM_RXD": "#9467bd", "CAM_TXD": "#9467bd"}
KISA = {"+3V3": "3V3", "+5V": "5V", "GND": "GND", "I2C_SCL": "SCL", "I2C_SDA": "SDA", "XSHUT_L": "XSHUT",
        "XSHUT_R": "XSHUT", "CAM_RXD": "RX", "CAM_TXD": "TX"}
# konnektör -> (başlık, {sinyal: modülde nereye}, modülde boş kalanlar)
KON = {
    "J4": ("J4  KAMERA (Freenove ESP32-S3 CAM)",
           {"+5V": "5V  (sol sıra, en alt)", "GND": "GND  (sağ sıra, en alt)",
            "CAM_RXD": "GPIO21 = kamera TX\n(sağ sıra, alttan 4.)",
            "CAM_TXD": "GPIO14 = kamera RX\n(sol sıra, alttan 2.)"},
           "Sol/sağ sıra: kamera kartına üstten, USB'ler aşağıda bakınca.\nPin yanındaki yazıyı da oku: 14, 21, 5V, GND.\nKamera USB'den bilgisayara bağlıyken 5V telini takma."),
    "J1": ("J1  ÖN VL53L0X  (4 pin)",
           {"+3V3": "VIN", "I2C_SCL": "SCL", "I2C_SDA": "SDA", "GND": "GND"},
           "modülde XSHUT ve GPIO1 boş"),
    "J7": ("J7  SOL VL53L0X  (5 pin)",
           {"XSHUT_L": "XSHUT", "+3V3": "VIN", "I2C_SCL": "SCL", "I2C_SDA": "SDA", "GND": "GND"},
           "modülde GPIO1 boş"),
    "J8": ("J8  SAĞ VL53L0X  (5 pin)",
           {"XSHUT_R": "XSHUT", "+3V3": "VIN", "I2C_SCL": "SCL", "I2C_SDA": "SDA", "GND": "GND"},
           "modülde GPIO1 boş"),
}

xs = [v for s in d["outline"] for v in (s[0], s[2])]
ys = [v for s in d["outline"] for v in (s[1], s[3])]
x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
img = Image.open(PNG).convert("L")
img = img.resize((img.width // 4, img.height // 4))
a = 1 - (1 - np.asarray(img).astype(float) / 255.0) * 0.18
pay = 6.05
ext = [x0 - pay - cx, x1 + pay - cx, -(y1 + pay - cy), -(y0 - pay - cy)]

pin = {}      # ref -> [(pad, X, Y, net)]  ön yukarıda
for h in d["holes"]:
    if h["ref"] in KON:
        pin.setdefault(h["ref"], []).append((int(h["pad"]), h["x"] - cx, -(h["y"] - cy), h["net"]))
for r in pin:
    pin[r].sort(key=lambda p: -p[2])          # önden arkaya (yukarıdan aşağıya)

fig = plt.figure(figsize=(15, 17))
# ---- üst: kartın ön kısmı, büyütülmüş ----
ax = fig.add_axes([0.03, 0.43, 0.94, 0.52])
ax.imshow(a, cmap="gray", vmin=0, vmax=1, extent=ext, interpolation="bilinear")
for sg in d["outline"]:
    ax.plot([sg[0] - cx, sg[2] - cx], [-(sg[1] - cy), -(sg[3] - cy)], "k-", lw=1.3)
for ref, ps in pin.items():
    X = ps[0][1]; Ys = [p[2] for p in ps]
    ax.add_patch(FancyBboxPatch((X - 1.5, min(Ys) - 1.5), 3.0, max(Ys) - min(Ys) + 3.0,
                                boxstyle="round,pad=0,rounding_size=0.9", fc="#2a6fdb", ec="k", lw=1.0, alpha=0.25, zorder=3))
    for pad, px, py, net in ps:
        ax.add_patch(plt.Circle((px, py), 0.95, fc=RENK[net], ec="white", lw=1.2, zorder=4))
        ax.text(px + 1.35, py, f"{pad}·{KISA[net]}", fontsize=10, weight="bold", va="center", ha="left", zorder=5,
                color=RENK[net] if net != "GND" else "k",
                bbox=dict(fc="white", ec="none", alpha=0.85, pad=0.4))
    p1 = [p for p in ps if p[0] == 1][0]
    yer = (p1[1] - 5.0, p1[2]) if ref == "J4" else (p1[1] - 0.2, p1[2] - 4.2)
    ax.annotate("pin 1", (p1[1], p1[2]), yer, fontsize=10, ha="center", va="center", weight="bold",
                arrowprops=dict(arrowstyle="->", lw=1.3), zorder=6)
    ax.text(X, max(Ys) + 3.3, ref, ha="center", fontsize=16, weight="bold", zorder=6,
            bbox=dict(fc="#fffbe6", ec="#2a6fdb", lw=1.5, boxstyle="round,pad=0.3"))
xa = [p[1] for ps in pin.values() for p in ps]; ya = [p[2] for ps in pin.values() for p in ps]
ax.set_xlim(min(xa) - 13, max(xa) + 13); ax.set_ylim(min(ya) - 9, max(ya) + 6)
ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
ax.set_title("Kartın ön kısmı ÜSTTEN (parça tarafı) — ↑ ÖN (kamera)      sol ←   → sağ", fontsize=14, weight="bold")
ax.text(0.5, 0.01, "Dikkat: J1/J7/J8'de pin 1 ARKADA, J4'te pin 1 ÖNDE (5V). J4 ile J1 ikisi de 4 pinli: karıştırma.",
        transform=ax.transAxes, ha="center", fontsize=12, weight="bold", color="#b00000",
        bbox=dict(fc="white", ec="#b00000", lw=1.5, pad=4))

# ---- alt: her konnektör için kablo kartı ----
sira = ["J4", "J1", "J7", "J8"]
for i, ref in enumerate(sira):
    bx = fig.add_axes([0.03 + i * 0.2425, 0.03, 0.225, 0.37]); bx.axis("off")
    bx.set_xlim(0, 10); bx.set_ylim(0, 12)
    bas, hedef, not_ = KON[ref]
    bx.text(5, 11.5, bas, ha="center", fontsize=11.5, weight="bold", wrap=True)
    bx.text(5, 10.85, "kartta önden arkaya", ha="center", fontsize=9, style="italic")
    for k, (pad, _, _, net) in enumerate(pin[ref]):
        y = 9.9 - k * 1.55
        bx.add_patch(Rectangle((0.2, y - 0.5), 2.6, 1.0, fc=RENK[net], ec="k"))
        bx.text(1.5, y, f"{pad}  {KISA[net]}", ha="center", va="center", fontsize=11, weight="bold",
                color="white" if net in ("GND", "I2C_SDA", "+3V3", "XSHUT_L", "XSHUT_R", "CAM_RXD", "CAM_TXD") else "k")
        bos = False
        bx.annotate("", (3.9, y), (2.85, y), arrowprops=dict(arrowstyle="-|>", lw=2.2, color=RENK[net],
                                                                ls="--" if bos else "-"))
        bx.text(4.0, y, hedef[net], va="center", fontsize=10.5 if not bos else 8.6, weight="bold" if not bos else "normal",
                color="#7a5aa8" if bos else "k", wrap=True)
    bx.text(5, 0.6, not_, ha="center", fontsize=9.2, color="#b00000" if ref == "J4" else "#444", wrap=True,
            weight="bold" if ref == "J4" else "normal")
el = [plt.Line2D([], [], marker="o", ls="", ms=12, mfc=c, mec="k", label=l) for l, c in
      [("3V3 (VL53L0X VIN)", RENK["+3V3"]), ("5V (yalnız kamera)", RENK["+5V"]), ("GND", RENK["GND"]),
       ("SCL (GPIO48)", RENK["I2C_SCL"]), ("SDA (GPIO47)", RENK["I2C_SDA"]), ("XSHUT (sol GPIO40, sağ GPIO39)", RENK["XSHUT_L"]),
       ("kamera UART (GPIO41/42 ↔ kamera 21/14)", RENK["CAM_RXD"])]]
fig.legend(handles=el, loc="upper center", ncol=4, fontsize=10.5, frameon=True, bbox_to_anchor=(0.5, 0.425))
fig.suptitle("3 × VL53L0X + kamera: hangi pin nereye", fontsize=17, weight="bold", y=0.995)
plt.savefig(OUT, dpi=110)
print("yazildi", OUT)
