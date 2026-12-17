"""Ana karttaki her kablo girişi: hangi kablo takılır, her damar ne.

Pin -> ağ eşleşmeleri roscar_v2.kicad_pcb'den okundu (2026-12-03).
Pin 1 kartta kare (ya da köşesi yuvarlak) pedli olandır.
Kullanım:  python kablo_listesi.py [cikti.png]
Varsayılan çıktı: ../uretim/kablo_listesi.png
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

RENK = {"+5V": "#cf1322", "VIN_5V": "#cf1322", "+3V3": "#fa8c16", "GND": "#262626",
        "VBAT": "#a8071a"}
SINYAL = "#1d39c4"

# (başlık, konnektör tipi, kartta yeri, takılan kablo, [(pin, ağ, öbür uç)])
KABLOLAR = [
    ("J2 — SOL motor", "JST PH 2.0, 6 pin", "sol-arka köşe",
     "N20 enkoderli sol motorun 6 damarlı kablosu",
     [(1, "MA1", "motor + (TB6612 AO1)"), (2, "+3V3", "enkoder VCC"),
      (3, "ENC_LA", "enkoder A → GPIO4"), (4, "ENC_LB", "enkoder B → GPIO5"),
      (5, "GND", "enkoder GND"), (6, "MA2", "motor − (TB6612 AO2)")]),
    ("J3 — SAĞ motor", "JST PH 2.0, 6 pin", "sağ-arka köşe",
     "N20 enkoderli sağ motorun 6 damarlı kablosu",
     [(1, "MB1", "motor + (TB6612 BO1)"), (2, "+3V3", "enkoder VCC"),
      (3, "ENC_RA", "enkoder A → GPIO13"), (4, "ENC_RB", "enkoder B → GPIO12"),
      (5, "GND", "enkoder GND"), (6, "MB2", "motor − (TB6612 BO2)")]),
    ("J1 — ön VL53L0X", "erkek pin 1x4 (Dupont)", "ön orta, 'ON' yazısı",
     "kapağın ön duvarındaki VL53L0X'e 4 damar",
     [(1, "+3V3", "VL53L0X VIN"), (2, "I2C_SCL", "VL53L0X SCL (GPIO48)"),
      (3, "I2C_SDA", "VL53L0X SDA (GPIO47)"), (4, "GND", "VL53L0X GND")]),
    ("J7 — sol VL53L0X", "erkek pin 1x5 (Dupont)", "J1'in sağı, 'SOL' yazısı",
     "kapağın sol duvarındaki VL53L0X'e 5 damar (isteğe bağlı)",
     [(1, "XSHUT_L", "VL53L0X XSHUT (GPIO40)"), (2, "+3V3", "VL53L0X VIN"),
      (3, "I2C_SCL", "VL53L0X SCL"), (4, "I2C_SDA", "VL53L0X SDA"), (5, "GND", "VL53L0X GND")]),
    ("J8 — sağ VL53L0X", "erkek pin 1x5 (Dupont)", "J7'nin sağı, 'SAG' yazısı",
     "kapağın sağ duvarındaki VL53L0X'e 5 damar (isteğe bağlı)",
     [(1, "XSHUT_R", "VL53L0X XSHUT (GPIO39)"), (2, "+3V3", "VL53L0X VIN"),
      (3, "I2C_SCL", "VL53L0X SCL"), (4, "I2C_SDA", "VL53L0X SDA"), (5, "GND", "VL53L0X GND")]),
    ("J4 — kamera kartı", "erkek pin 1x4 (Dupont)", "sol-ön, 'KAMERA' yazısı",
     "ESP32-S3-CAM kartına 4 damar (UART)",
     [(1, "+5V", "kamera kartı 5V"), (2, "GND", "kamera kartı GND"),
      (3, "CAM_RXD", "kameranın TX'i → ESP RX (GPIO41)"),
      (4, "CAM_TXD", "kameranın RX'i ← ESP TX (GPIO42)")]),
    ("J5 — 5 V giriş", "vidalı klemens, 2 uç", "sağ-ön",
     "kendi güç devrenizin 5 V çıkışı (2–2,5 A tepe)",
     [(1, "VIN_5V", "güç devresi +5 V (SW1'den geçer)"), (2, "GND", "güç devresi GND")]),
    ("SW1 — açma/kapama", "erkek pin 1x3", "sağ-ön köşe (kapakta çentik)",
     "dışarıdaki anahtara 2 damar (orta + bir uç)",
     [(1, "VIN_5V", "J5'ten gelen 5 V → anahtar"), (2, "+5V", "anahtardan karta 5 V"),
      (3, "—", "boş (anahtarın 3. ucu)")]),
    ("J6 — pil ölçümü", "erkek pin 1x2", "sol-ön",
     "pilin + ucu ve GND (yalnız ölçüm, besleme değil)",
     [(1, "VBAT", "pil + → 100k/100k bölücü → GPIO1"), (2, "GND", "pil −")]),
]

KOL, SATIR = 3, 3
KW, KH = 520, 300
BOSLUK = 30
W = KOL * KW + (KOL + 1) * BOSLUK
H = SATIR * KH + (SATIR + 1) * BOSLUK + 200

fig = plt.figure(figsize=(W / 100, H / 100), dpi=150)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(H, 0)
ax.axis("off")
ax.text(W / 2, 45, "RosCar v2 ana kart — hangi kabloya ne takılır (üstten bakış)",
        ha="center", fontsize=16, fontweight="bold")
ax.text(W / 2, 80, "Pin 1 = kartta kare pedli olan uç. Renk: kırmızı 5 V · turuncu 3,3 V · siyah GND · "
        "mavi sinyal", ha="center", fontsize=10, color="#555")

for i, (bas, tip, yer, kablo, pinler) in enumerate(KABLOLAR):
    x0 = BOSLUK + (i % KOL) * (KW + BOSLUK)
    y0 = 110 + (i // KOL) * (KH + BOSLUK)
    ax.add_patch(FancyBboxPatch((x0, y0), KW, KH, boxstyle="round,pad=0,rounding_size=12",
                                fc="#fafafa", ec="#444", lw=1.4))
    ax.text(x0 + 16, y0 + 28, bas, fontsize=13, fontweight="bold", va="center")
    ax.text(x0 + 16, y0 + 54, f"{tip} · {yer}", fontsize=8.5, color="#555", va="center")
    ax.text(x0 + 16, y0 + 76, "Takılan: " + kablo, fontsize=8.5, color="#222", va="center",
            style="italic")
    ax.plot([x0 + 12, x0 + KW - 12], [y0 + 92, y0 + 92], color="#ccc", lw=1)
    adim = min(32, (KH - 110) / len(pinler))
    for k, (p, ag, uc) in enumerate(pinler):
        y = y0 + 112 + k * adim
        r = RENK.get(ag, SINYAL if ag != "—" else "#999")
        ax.add_patch(FancyBboxPatch((x0 + 16, y - 11), 22, 22,
                                    boxstyle="round,pad=0,rounding_size=3" if p == 1 else
                                    "round,pad=0,rounding_size=11",
                                    fc="#f5c518", ec="#222", lw=1))
        ax.text(x0 + 27, y, str(p), ha="center", va="center", fontsize=9, fontweight="bold")
        ax.plot([x0 + 44, x0 + 74], [y, y], color=r, lw=4, solid_capstyle="round")
        ax.text(x0 + 84, y, ag, va="center", fontsize=9.5, fontweight="bold", color=r)
        ax.text(x0 + 190, y, uc, va="center", fontsize=9.5)

yalt = 110 + SATIR * (KH + BOSLUK) + 10
ax.text(BOSLUK, yalt, "Kablo takılmayanlar (karta lehimlenir):", fontsize=11, fontweight="bold")
ax.text(BOSLUK, yalt + 30,
        "• W1 +5V 12,7 mm · W2 GND 12,7 mm · W3 +3V3 20,3 mm · W4 GND 5,1 mm: kartın üstünden düz köprü teli, "
        "uçları alttan lehim.\n"
        "• IMU (LSM6DS3, U3A 7 pin + U3B 5 pin): soketsiz, modülün kendi pinleriyle en alçak lehim, ilk bu takılır.\n"
        "• ESP32-S3 DevKitC (U1A/U1B 1x22) ve TB6612 (U2A/U2B 1x8): dişi soketlere modül olarak takılır, kablo yok.\n"
        "Yerleri için: uretim/soket_haritasi.png · motor kablosu yönü için: uretim/montaj_imu_motor.png",
        fontsize=9.5, va="top", linespacing=1.6)

cikti = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..", "uretim", "kablo_listesi.png")
fig.savefig(cikti, dpi=150, facecolor="white")
print("yazıldı:", os.path.normpath(cikti))
