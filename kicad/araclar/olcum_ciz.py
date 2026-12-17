"""RosCar v2 ölçüm haritası: pcb.json (KiCad'den) -> parça yüzü ve lehim yüzü (aynalı) PNG.
Kullanım: python olcum_ciz.py pcb.json cikti_klasoru
"""
import json, sys, os
from PIL import Image, ImageDraw, ImageFont

src, outdir = sys.argv[1], sys.argv[2]
d = json.load(open(src))
S = 13.0                      # px / mm
X0, Y0, X1, Y1 = 46, 46, 154, 154
UST = 170                     # başlık + açıklama yüksekliği
W, H = int((X1 - X0) * S), int((Y1 - Y0) * S) + UST
FONT = "C:/Windows/Fonts/arial.ttf"
FONTB = "C:/Windows/Fonts/arialbd.ttf"
f_lbl = ImageFont.truetype(FONTB, 13)
f_ref = ImageFont.truetype(FONTB, 17)
f_tit = ImageFont.truetype(FONTB, 26)
f_txt = ImageFont.truetype(FONT, 16)
f_id = ImageFont.truetype(FONTB, 15)

def renk(net):
    if net == "GND": return (70, 70, 70)
    if net == "+5V": return (220, 30, 30)
    if net == "VIN_5V": return (150, 0, 90)
    if net == "+3V3": return (240, 140, 0)
    if net in ("VBAT", "VBAT_ADC"): return (130, 60, 200)
    if net.startswith("I2C"): return (0, 150, 60)
    if net.startswith("ENC"): return (0, 120, 200)
    if net.startswith(("MA", "MB")): return (160, 90, 30)
    if net.startswith(("AIN", "BIN", "PWM", "STBY")): return (20, 170, 170)
    if net.startswith(("CAM", "XSHUT")): return (200, 60, 160)
    return (150, 150, 150)

KISA = {"+5V": "5V", "+3V3": "3V3", "VIN_5V": "5V GİRİŞ", "I2C_SDA": "SDA", "I2C_SCL": "SCL",
        "VBAT_ADC": "VBAT/2", "CAM_RXD": "CAM RX", "CAM_TXD": "CAM TX"}

# Gerilim ölçüm noktaları (güç açık, siyah uç J5-2 GND): kimlik, ref, pin, beklenen
VOLT = [("V1", "J5", "1", "5 V"), ("V2", "C3", "1", "5 V"), ("V3", "U1A", "21", "5 V"),
        ("V4", "U2B", "1", "5 V"), ("V5", "J4", "1", "5 V"), ("V6", "U1A", "1", "3,3 V"),
        ("V7", "U2B", "2", "3,3 V"), ("V8", "U3A", "2", "3,3 V"), ("V9", "J2", "2", "3,3 V"),
        ("V10", "J3", "2", "3,3 V"), ("V11", "J1", "1", "3,3 V"), ("V12", "R3", "1", "3,3 V*"),
        ("G", "J5", "2", "SİYAH UÇ")]

ROZET = {"V1": (40, 24), "G": (-40, 24), "V2": (40, 12), "V3": (50, 22), "V4": (-30, -36), "V5": (0, -38),
         "V6": (-42, 12), "V7": (8, -40), "V8": (-38, -20), "V9": (0, 32), "V10": (0, 32), "V11": (-32, 30),
         "V12": (-30, 22)}
pads = d["pads"]
pad_by = {(p[0], p[1]): p for p in pads}
fps = {f[0]: f for f in d["fps"]}

def ciz(aynali, dosya, baslik, alt):
    img = Image.new("RGB", (W, H), "white")
    g = ImageDraw.Draw(img)
    def P(x, y):
        if aynali: x = (X0 + X1) - x
        return ((x - X0) * S, (y - Y0) * S + UST)
    # başlık
    g.text((15, 10), baslik, font=f_tit, fill="black")
    for i, s in enumerate(alt):
        g.text((15, 48 + i * 21), s, font=f_txt, fill="black")
    # kart kenarı + GND dolgusu
    for e in d["edges"]:
        g.line([P(e[1], e[2]), P(e[3], e[4])], fill="black", width=3)
    for z in d["zones"]:
        if z and z[0] == "hole": continue
        g.polygon([P(*q) for q in z], fill=(222, 222, 222) if aynali else (238, 238, 238))
    # yollar
    for net, x1, y1, x2, y2, w in d["tracks"]:
        c = renk(net)
        if not aynali: c = tuple(int(v + (255 - v) * 0.55) for v in c)   # üstten: soluk (yol altta)
        g.line([P(x1, y1), P(x2, y2)], fill=c, width=max(2, int(w * S)))
        for x, y in ((x1, y1), (x2, y2)):
            r = w * S / 2
            px, py = P(x, y); g.ellipse([px - r, py - r, px + r, py + r], fill=c)
    # köprü telleri (üst yüzde tel)
    for ref in ("W1", "W2", "W3", "W4"):
        a, b = pad_by[(ref, "1")], pad_by[(ref, "2")]
        (ax, ay), (bx, by) = P(a[3], a[4]), P(b[3], b[4])
        g.line([(ax, ay), (bx, by)], fill=renk(a[2]), width=5)
        mx, my = (ax + bx) / 2, (ay + by) / 2
        g.rectangle([mx - 16, my - 11, mx + 16, my + 11], fill="white", outline=renk(a[2]), width=2)
        g.text((mx, my), ref, font=f_lbl, fill="black", anchor="mm")
    # pedler
    for ref, num, net, x, y, sx, sy, sh, dr, ori in pads:
        if int(round(ori)) % 180 == 90: sx, sy = sy, sx
        px, py = P(x, y)
        c = renk(net) if net else (190, 190, 190)
        rx, ry = sx * S / 2, sy * S / 2
        if sh in (1, 4):
            g.rectangle([px - rx, py - ry, px + rx, py + ry], fill=c, outline="black")
        else:
            g.ellipse([px - rx, py - ry, px + rx, py + ry], fill=c, outline="black")
        r = max(dr * S / 2, 2)
        g.ellipse([px - r, py - r, px + r, py + r], fill="white")
    # ped etiketleri
    grup = {}
    for p in pads:
        if p[1]: grup.setdefault(p[0], []).append(p)
    DONDUR = {"U1A": -1, "U1B": 1, "U2A": 1, "U2B": 1, "J2": -1, "J3": -1, "SW1": -1, "J5": -1, "J6": -1}
    YAN = {"J4": True, "U3A": True, "U3B": False}
    def etiket_dondur(t, renk_, px, py, off, yon):
        tw = int(g.textlength(t, font=f_lbl)) + 4
        tmp = Image.new("RGBA", (tw, 16), (255, 255, 255, 230))
        ImageDraw.Draw(tmp).text((2, 0), t, font=f_lbl, fill=renk_)
        tmp = tmp.rotate(90, expand=True)
        oy = int(py - off - tmp.height) if yon < 0 else int(py + off)
        img.paste(tmp, (int(px - 8), oy), tmp)
    def etiket_yan(t, renk_, px, py, off, sag):
        x = px + off if sag else px - off
        bb = g.textbbox((x, py), t, font=f_lbl, anchor="lm" if sag else "rm")
        g.rectangle([bb[0] - 1, bb[1] - 1, bb[2] + 1, bb[3] + 1], fill="white")
        g.text((x, py), t, font=f_lbl, fill=renk_, anchor="lm" if sag else "rm")
    for ref, ps in grup.items():
        if ref.startswith(("W", "R", "C")) or ref in ("J1", "J7"): continue
        for p in ps:
            net = p[2]
            t = (KISA.get(net, net) + f" ·{p[1]}") if net else f"·{p[1]}"
            c = renk(net) if net else (150, 150, 150)
            px, py = P(p[3], p[4])
            off = max(p[5], p[6]) * S / 2 + 3
            if ref in DONDUR:
                etiket_dondur(t, c, px, py, off, DONDUR[ref])
            elif ref == "J8":
                t = {"GND": "GND", "I2C_SDA": "SDA", "I2C_SCL": "SCL", "+3V3": "3V3"}.get(net, "XSHUT")
                t += "   ← J1 · J7 · J8 aynı sıra" if net == "GND" else ""
                etiket_yan(t, c, px, py, off, not aynali)
            else:
                sag = YAN[ref]
                etiket_yan(t, c, px, py, off, sag != aynali)
    # parça adları (kart koordinatı, mm)
    ADLAR = [("ESP32 (J3 tarafı)", 79, 96), ("ESP32 (J1 tarafı)", 79, 104.5), ("TB6612 kontrol", 100, 115.2),
             ("TB6612 güç", 100, 132.3), ("IMU", 100, 100), ("J1 VL53L0X", 91.1, 69), ("J7", 96.2, 66.3),
             ("J8", 101.3, 66.3), ("J4 KAMERA", 83.5, 66.2), ("J5 5V GİRİŞ", 118.5, 67.3), ("SW1 ANAHTAR", 129.5, 63.3),
             ("J6 PİL ÖLÇ.", 65.3, 67.2), ("J2 SOL MOTOR", 75, 130.3), ("J3 SAĞ MOTOR", 125, 130.3),
             ("R1", 67.5, 74), ("R2", 76, 68), ("C4", 80.3, 75), ("R3", 102.5, 128.8), ("C1", 88, 144.3), ("C3", 132, 68.7)]
    for t, x, y in ADLAR:
        px, py = P(x, y)
        tw = g.textlength(t, font=f_ref)
        g.rectangle([px - tw / 2 - 3, py - 11, px + tw / 2 + 3, py + 11], fill=(255, 255, 210), outline="black")
        g.text((px, py), t, font=f_ref, fill="black", anchor="mm")
    # gerilim noktaları
    for kid, ref, num, bek in VOLT:
        p = pad_by[(ref, num)]
        px, py = P(p[3], p[4])
        r = 13
        g.ellipse([px - r - 4, py - r - 4, px + r + 4, py + r + 4], outline=(0, 0, 255), width=4)
        dx, dy = ROZET[kid]
        if aynali: dx = -dx
        bx, by = px + dx, py + dy
        g.line([(px, py), (bx, by)], fill=(0, 0, 255), width=2)
        tw = g.textlength(kid, font=f_id)
        g.rounded_rectangle([bx - tw / 2 - 5, by - 11, bx + tw / 2 + 5, by + 11], 5, fill=(0, 0, 255))
        g.text((bx, by), kid, font=f_id, fill="white", anchor="mm")
    # lejant
    lx, ly = W - 330, 12
    for i, (ad, net) in enumerate([("GND", "GND"), ("5 V (anahtardan sonra)", "+5V"), ("5 V giriş (anahtardan önce)", "VIN_5V"),
                                    ("3,3 V", "+3V3"), ("Pil ölçüm", "VBAT"), ("I2C", "I2C_SDA"), ("Enkoder", "ENC_LA"),
                                    ("Motor çıkışı", "MA1")]):
        yy = ly + i * 19
        g.rectangle([lx, yy + 3, lx + 26, yy + 15], fill=renk(net))
        g.text((lx + 34, yy), ad, font=f_txt, fill="black")
    img.save(os.path.join(outdir, dosya))

ciz(False, "olcum_parca_yuzu.png", "RosCar v2 — PARÇA YÜZÜ (soketler üstte, üstten bakış)",
    ["Yollar altta olduğu için soluk çizildi. Mavi daire = gerilim ölçüm noktası (OLCUM.md tablosu).",
     "Etiket: ağ adı ·pin no. W1–W4 = üstten lehimlenen köprü telleri.",
     "Güç AÇIK ölçümde siyah uç G (J5 GND), kırmızı uç V1…V12."])
ciz(True, "olcum_lehim_yuzu.png", "RosCar v2 — LEHİM YÜZÜ (kartı ters çevirince gördüğün, bakır yollar)",
    ["Bu görüntü AYNALI: kartı sağdan-sola çevirdiğinde böyle görünür. Gri alan = GND bakır dolgusu.",
     "Ölçüm uçlarını yolun üstüne ya da ped lehimine değdir; lak / kalay örtüsü varsa hafifçe kazı.",
     "Mavi daire = gerilim ölçüm noktası (OLCUM.md tablosu)."])
print("tamam")
