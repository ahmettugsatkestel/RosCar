"""IMU + motor bağlantı şeması (ESP32-S3 -> TB6612 -> N20 motorlar, ESP32-S3 <-> LSM6DS3).

Ağlar roscar_v2.kicad_pcb'deki pad ağlarından alındı (2026-12-03).
Kullanım:  python baglanti_semasi.py [cikti.png]
Varsayılan çıktı: ../uretim/baglanti_imu_motor.png
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

W, H = 1600, 960
fig = plt.figure(figsize=(W / 100, H / 100), dpi=150)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(H, 0)
ax.axis("off")

RENK = {
    "pwm": "#d4380d", "yon": "#1d39c4", "stby": "#7c3aed",
    "enk": "#08979c", "mot": "#cf1322", "i2c": "#389e0d",
}
GUC = {"+3V3": "#fa8c16", "+5V": "#cf1322", "GND": "#262626", "boş": "#8c8c8c"}


def kutu(x0, y0, x1, y1, renk, baslik, alt=None):
    ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0,
                                boxstyle="round,pad=0,rounding_size=10",
                                fc=renk, ec="#222", lw=1.5, zorder=2))
    ax.text((x0 + x1) / 2, y0 - 26, baslik, ha="center", va="center",
            fontsize=12, fontweight="bold")
    if alt:
        ax.text((x0 + x1) / 2, y0 - 8, alt, ha="center", va="center",
                fontsize=8.5, color="#555")


def pin(x, y, yazi, taraf):
    """taraf: 'R' kutunun sağ kenarı, 'L' sol kenarı."""
    ax.plot([x], [y], "o", ms=6, mfc="#f5c518", mec="#222", zorder=4)
    if taraf == "R":
        ax.text(x - 12, y, yazi, ha="right", va="center", fontsize=9, zorder=5)
    else:
        ax.text(x + 12, y, yazi, ha="left", va="center", fontsize=9, zorder=5)


def guc(x, y, ag, taraf="R"):
    renk = GUC[ag]
    if taraf == "R":
        ax.plot([x, x + 30], [y, y], color=renk, lw=2, zorder=3)
        ax.text(x + 34, y, ag, ha="left", va="center", fontsize=8.5,
                color="white" if ag != "boş" else "#444", fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.25", fc=renk if ag != "boş" else "#eee",
                          ec=renk), zorder=5)
    else:
        ax.plot([x - 30, x], [y, y], color=renk, lw=2, zorder=3)
        ax.text(x - 34, y, ag, ha="right", va="center", fontsize=8.5,
                color="white" if ag != "boş" else "#444", fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.25", fc=renk if ag != "boş" else "#eee",
                          ec=renk), zorder=5)


def tel(noktalar, renk, ad=None, ad_xy=None):
    xs, ys = zip(*noktalar)
    ax.plot(xs, ys, color=renk, lw=2.2, zorder=3, solid_joinstyle="round")
    if ad:
        x, y = ad_xy
        ax.text(x, y - 9, ad, ha="center", va="center", fontsize=8,
                color=renk, fontweight="bold", zorder=5,
                bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none"))


ax.text(W / 2, 28, "RosCar v2 — IMU ve motor bağlantıları (ana kart, roscar_v2.kicad_pcb)",
        ha="center", fontsize=15, fontweight="bold")

# ---------------- ESP32-S3 DevKitC-1 ----------------
EX0, EX1 = 70, 330
kutu(EX0, 110, EX1, 900, "#e8eefc", "ESP32-S3-DevKitC-1 (U1)", "J1 = U1A, J3 = U1B")
esp = {  # ağ: (y, etiket)
    "PWMA": (150, "J1-7 · GPIO7"), "AIN2": (186, "J1-8 · GPIO15"),
    "AIN1": (222, "J1-9 · GPIO16"), "STBY": (258, "J1-10 · GPIO17"),
    "BIN1": (294, "J1-11 · GPIO18"), "BIN2": (330, "J1-12 · GPIO8"),
    "PWMB": (366, "J1-15 · GPIO9"),
    "ENC_LA": (450, "J1-4 · GPIO4"), "ENC_LB": (486, "J1-5 · GPIO5"),
    "ENC_RA": (560, "J1-19 · GPIO13"), "ENC_RB": (596, "J1-18 · GPIO12"),
    "I2C_SCL": (700, "J3-16 · GPIO48"), "I2C_SDA": (736, "J3-17 · GPIO47"),
}
for ag, (y, et) in esp.items():
    pin(EX1, y, et, "R")
for y, et, ag in [(800, "J1-1/2 · 3V3", "+3V3"), (830, "J1-21 · 5V (W1)", "+5V"),
                  (860, "J3-1/21/22 · GND", "GND")]:
    pin(EX1, y, et, "R")
    guc(EX1, y, ag)
ax.text((EX0 + EX1) / 2, 410, "sürücü", ha="center", fontsize=8, color="#888", style="italic")
ax.text((EX0 + EX1) / 2, 525, "enkoderler", ha="center", fontsize=8, color="#888", style="italic")
ax.text((EX0 + EX1) / 2, 664, "I2C (VL53L0X ile ortak)", ha="center", fontsize=8,
        color="#888", style="italic")

# ---------------- TB6612FNG ----------------
TX0, TX1 = 640, 840
kutu(TX0, 120, TX1, 400, "#ffe1e1", "TB6612FNG modülü (U2)", "U2A kontrol sırası · U2B güç sırası")
tb_sol = {"PWMA": "1 PWMA", "AIN2": "2 AIN2", "AIN1": "3 AIN1", "STBY": "4 STBY",
          "BIN1": "5 BIN1", "BIN2": "6 BIN2", "PWMB": "7 PWMB"}
for ag, et in tb_sol.items():
    pin(TX0, esp[ag][0], et, "L")
pin(TX0, 392, "8 GND", "L")
guc(TX0, 392, "GND", "L")

tb_sag = [(150, "VM · 1", "+5V"), (180, "VCC · 2", "+3V3"), (210, "GND · 3", "boş")]
for y, et, ag in tb_sag:
    pin(TX1, y, et, "R")
    guc(TX1, y, ag)
cikis = {"MA1": (250, "AO1 · 4"), "MA2": (280, "AO2 · 5"),
         "MB2": (310, "BO2 · 6"), "MB1": (340, "BO1 · 7")}
for ag, (y, et) in cikis.items():
    pin(TX1, y, et, "R")
pin(TX1, 372, "GND · 8", "R")
guc(TX1, 372, "GND")

# sinyal telleri ESP -> TB6612 (düz)
for ag in tb_sol:
    y = esp[ag][0]
    r = RENK["pwm"] if ag.startswith("PWM") else RENK["stby"] if ag == "STBY" else RENK["yon"]
    tel([(EX1, y), (TX0, y)], r, ag, ((EX1 + TX0) / 2 + 40, y))
# STBY çekme direnci
ax.text((EX1 + TX0) / 2 + 40, esp["STBY"][0] + 13, "R3 10k → GND (reset anında motorlar kapalı)",
        ha="center", va="center", fontsize=7, color=RENK["stby"], zorder=5,
        bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none"))

# ---------------- Motor konnektörleri ----------------
MX0, MX1 = 1260, 1450


def motor(y0, ad, alt, pinler):
    kutu(MX0, y0, MX1, y0 + 6 * 34 + 14, "#efe3f7", ad, alt)
    ys = {}
    for i, (ag, et) in enumerate(pinler):
        y = y0 + 24 + i * 34
        pin(MX0, y, f"{i + 1} · {et}", "L")
        ys[ag] = y
    return ys


j2 = motor(150, "J2 — SOL motor (N20 enk.)", "JST PH 2.0, 6 pin",
           [("MA1", "M+"), ("+3V3", "Enk VCC"), ("ENC_LA", "A"), ("ENC_LB", "B"),
            ("GND", "Enk GND"), ("MA2", "M−")])
j3 = motor(500, "J3 — SAĞ motor (N20 enk.)", "JST PH 2.0, 6 pin",
           [("MB1", "M+"), ("+3V3", "Enk VCC"), ("ENC_RA", "A"), ("ENC_RB", "B"),
            ("GND", "Enk GND"), ("MB2", "M−")])
for ys in (j2, j3):
    guc(MX0, ys["+3V3"], "+3V3", "L")
    guc(MX0, ys["GND"], "GND", "L")

# motor uçları TB6612 -> J2/J3
for ag, kanal, hedef in [("MA1", 940, j2), ("MA2", 960, j2), ("MB2", 980, j3), ("MB1", 1000, j3)]:
    y = cikis[ag][0]
    ty = hedef[ag]
    tel([(TX1, y), (kanal, y), (kanal, ty), (MX0, ty)], RENK["mot"], ag,
        ((kanal + MX0) / 2 + 20, ty))

# enkoder telleri ESP -> J2/J3
for ag, kanal, hedef in [("ENC_LA", 1040, j2), ("ENC_LB", 1060, j2),
                         ("ENC_RA", 1080, j3), ("ENC_RB", 1100, j3)]:
    y = esp[ag][0]
    ty = hedef[ag]
    tel([(EX1, y), (kanal, y), (kanal, ty), (MX0, ty)], RENK["enk"], ag,
        ((EX1 + TX0) / 2 + 40, y))

# ---------------- LSM6DS3 IMU ----------------
IX0, IX1 = 640, 840
kutu(IX0, 650, IX1, 900, "#f3e6fb", "LSM6DS3 IMU (U3)", "I2C adres 0x6A · (0,0) teker ekseni ortası")
for ag in ("I2C_SCL", "I2C_SDA"):
    y = esp[ag][0]
    pin(IX0, y, "4 SCL" if ag == "I2C_SCL" else "5 SDA", "L")
    tel([(EX1, y), (IX0, y)], RENK["i2c"], ag, ((EX1 + IX0) / 2 + 40, y))
imu_sag = [(680, "VIN · 1", "boş"), (708, "3V3 · 2", "+3V3"), (736, "GND · 3", "GND"),
           (764, "CS · 6 (I2C seç)", "+3V3"), (792, "SA0 · 7 (0x6A)", "GND"),
           (828, "SCX · U3B-4", "GND"), (856, "SDX · U3B-5", "GND"),
           (884, "OCS, INT2, INT1", "boş")]
for y, et, ag in imu_sag:
    pin(IX1, y, et, "R")
    guc(IX1, y, ag)

# ---------------- Açıklama ----------------
LX, LY = 1010, 790
ax.text(LX, LY - 20, "Renkler", fontsize=10, fontweight="bold")
for i, (ad, r) in enumerate([("PWM (hız)", RENK["pwm"]), ("Yön (IN1/IN2)", RENK["yon"]),
                             ("STBY", RENK["stby"]), ("Motor ucu", RENK["mot"]),
                             ("Enkoder A/B", RENK["enk"]), ("I2C", RENK["i2c"])]):
    x = LX + (i % 2) * 230
    y = LY + (i // 2) * 24
    ax.plot([x, x + 34], [y, y], color=r, lw=3)
    ax.text(x + 42, y, ad, va="center", fontsize=9)
ax.text(LX, LY + 84, "Motorlar 5 V'tan (VM = +5V), enkoderler 3,3 V'tan beslenir.\n"
        "Yazılımda I2C: Wire.begin(47, 48)  (SDA, SCL).", fontsize=8.5, va="top", color="#333")

cikti = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..", "uretim", "baglanti_imu_motor.png")
fig.savefig(cikti, dpi=150, facecolor="white")
print("yazıldı:", os.path.normpath(cikti))
