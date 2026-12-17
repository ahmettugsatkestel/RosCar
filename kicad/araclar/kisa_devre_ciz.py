"""5 V - GND kısa devre arama haritası: pcb.json -> kisa_devre_parca_yuzu.png / kisa_devre_lehim_yuzu.png
Yalnız 5 V ağları renkli, ölçülecek uç çiftleri sırayla numaralı.
Kullanım: python kisa_devre_ciz.py pcb.json cikti_klasoru
"""
import json, sys, os
from PIL import Image, ImageDraw, ImageFont

src, outdir = sys.argv[1], sys.argv[2]
KIP = sys.argv[3] if len(sys.argv) > 3 else "1"
d = json.load(open(src))
S = 13.0
X0, Y0, X1, Y1 = 46, 46, 154, 154
UST = 250
W, H = int((X1 - X0) * S), int((Y1 - Y0) * S) + UST
F = lambda n, b=False: ImageFont.truetype("C:/Windows/Fonts/arialbd.ttf" if b else "C:/Windows/Fonts/arial.ttf", n)
f_lbl, f_tit, f_txt, f_no, f_ref = F(14, True), F(26, True), F(17), F(20, True), F(16, True)
pad_by = {(p[0], p[1]): p for p in d["pads"]}

# (no, renk, kırmızı uç, siyah uç, kısa açıklama)
ADIMLAR = [
    (1, (0, 90, 255), ("J5", "1"), ("J5", "2"), "SW1 köprüsü ÇIKARILMIŞ. Bip -> kısa devre J5 ile SW1 arasında"),
    (2, (0, 170, 80), ("SW1", "2"), ("J5", "2"), "Bip -> kısa devre anahtardan sonraki 5 V hattında, 3'e geç"),
    (3, (230, 120, 0), ("U1A", "21"), ("U1B", "1"), "W1 SÖKÜLMÜŞ. Bip -> kısa devre ESP 5V pininin çevresinde"),
    (4, (200, 0, 200), ("SW1", "2"), ("J5", "2"), "W1 sökülü iken tekrar. Bip -> kısa devre uzun 5 V yolunda"),
]

SUPHE = [("A", 84.75, 73.65, 2.6),    # J4 ·1 (5V) - J4 ·2 (GND) arası lehim
         ("B", 136.0, 68.75, 2.6),   # C3 pedleri arası
         ("C", 88.0, 141.5, 2.6),    # C1 pedleri arası
         ("D", 136.83, 108.5, 2.0),  # W1 sağ pedi
         ("E", 91.11, 135.56, 2.0),  # TB6612 5V ·1 pedi
         ("F", 130.8, 58.5, 2.3)]    # SW1 ·2 - ·3 arası
KESIM = [("KESİM 1", 127.5, 55.0, 127.5, 57.0),     # üst yol: SW1 -> J4 kolu
         ("KESİM 2", 142.5, 80.0, 144.5, 80.0)]     # sağ kenar: C3'ten sonra, W1/TB6612 kolu

def renk(net):
    if net == "+5V": return (225, 20, 20)
    if net == "VIN_5V": return (150, 0, 110)
    if net == "GND": return (90, 90, 90)
    return (215, 215, 215)

def ciz(aynali, dosya, baslik):
    img = Image.new("RGB", (W, H), "white")
    g = ImageDraw.Draw(img)
    def P(x, y):
        if aynali: x = (X0 + X1) - x
        return ((x - X0) * S, (y - Y0) * S + UST)
    g.text((15, 10), baslik, font=f_tit, fill="black")
    for i, (no, c, a, b, t) in enumerate(ADIMLAR):
        y = 50 + i * 27
        g.ellipse([15, y, 37, y + 22], fill=c)
        g.text((26, y + 11), str(no), font=f_lbl, fill="white", anchor="mm")
        g.text((46, y + 2), t if KIP == "2" else f"{a[0]} ·{a[1]}  ↔  {b[0]} ·{b[1]}   —  {t}", font=f_txt, fill="black")
    g.text((15, 50 + 4 * 27 + 6), "Güç KAPALI, multimetre BİP kademesinde. Kırmızı = 5 V yolu (anahtardan sonra), mor = 5 V giriş, gri = GND.",
           font=f_txt, fill="black")
    g.text((15, 50 + 4 * 27 + 30), "Sarı kenarlar: 5 V yolunun GND dolgusuna en yakın geçtiği kenarlar — bakır kılı / kalay buralarda aranır.",
           font=f_txt, fill="black")
    for e in d["edges"]:
        g.line([P(e[1], e[2]), P(e[3], e[4])], fill="black", width=3)
    for z in d["zones"]:
        if z and z[0] == "hole": continue
        g.polygon([P(*q) for q in z], fill=(225, 225, 225))
    # önce diğer yollar soluk, sonra 5 V yolları üstte
    for kat in (0, 1):
        for net, x1, y1, x2, y2, w in d["tracks"]:
            ust = net in ("+5V", "VIN_5V")
            if ust != bool(kat): continue
            c = renk(net)
            if ust:   # kenar vurgusu: sarı hale = dolguya yakın kenar
                g.line([P(x1, y1), P(x2, y2)], fill=(255, 215, 0), width=int((w + 1.0) * S))
            g.line([P(x1, y1), P(x2, y2)], fill=c, width=max(2, int(w * S)))
            for x, y in ((x1, y1), (x2, y2)):
                r = w * S / 2; px, py = P(x, y)
                g.ellipse([px - r, py - r, px + r, py + r], fill=c)
    for ref in ("W1", "W2", "W3", "W4"):
        a, b = pad_by[(ref, "1")], pad_by[(ref, "2")]
        (ax, ay), (bx, by) = P(a[3], a[4]), P(b[3], b[4])
        c = renk(a[2]) if a[2] != "+3V3" else (215, 215, 215)
        g.line([(ax, ay), (bx, by)], fill=c, width=5)
        mx, my = (ax + bx) / 2, (ay + by) / 2
        t = "W1 (3'te SÖK)" if ref == "W1" else ref
        tw = g.textlength(t, font=f_lbl)
        g.rectangle([mx - tw / 2 - 4, my - 11, mx + tw / 2 + 4, my + 11], fill="white", outline=c, width=2)
        g.text((mx, my), t, font=f_lbl, fill="black", anchor="mm")
    for ref, num, net, x, y, sx, sy, sh, dr, ori in d["pads"]:
        if not num: continue
        if int(round(ori)) % 180 == 90: sx, sy = sy, sx
        px, py = P(x, y); rx, ry = sx * S / 2, sy * S / 2
        c = renk(net) if net else (235, 235, 235)
        box = [px - rx, py - ry, px + rx, py + ry]
        (g.rectangle if sh in (1, 4) else g.ellipse)(box, fill=c, outline=(120, 120, 120))
        r = max(dr * S / 2, 2); g.ellipse([px - r, py - r, px + r, py + r], fill="white")
    # parça adları
    for t, x, y in [("J5", 118.5, 70.5), ("SW1", 134.5, 61.5), ("ESP soketi (J1 tarafı)", 100, 116.2),
                    ("ESP soketi (J3 tarafı)", 100, 91.2), ("TB6612", 100, 139.8), ("J4", 79.5, 72.4),
                    ("C3 yeri", 140.5, 68.7), ("C1 yeri", 88, 144.6)]:
        px, py = P(x, y); tw = g.textlength(t, font=f_ref)
        g.rectangle([px - tw / 2 - 3, py - 10, px + tw / 2 + 3, py + 10], fill=(255, 255, 210), outline="black")
        g.text((px, py), t, font=f_ref, fill="black", anchor="mm")
    if KIP == "2":
        # şüpheli noktalar (kart mm): harf, x, y, yarıçap mm
        for h, x, y, r in SUPHE:
            px, py = P(x, y); rr = r * S
            g.ellipse([px - rr, py - rr, px + rr, py + rr], outline=(0, 90, 255), width=5)
            bx, by = px + (rr + 18) * (1 if not aynali else -1) * (1 if x < 130 else -1), py - rr - 6
            g.rounded_rectangle([bx - 16, by - 15, bx + 16, by + 15], 8, fill=(0, 90, 255))
            g.text((bx, by), h, font=f_no, fill="white", anchor="mm")
        for k, x1, y1, x2, y2 in KESIM:
            (ax, ay), (bx2, by2) = P(x1, y1), P(x2, y2)
            g.line([(ax, ay), (bx2, by2)], fill=(0, 0, 0), width=7)
            g.line([(ax, ay), (bx2, by2)], fill=(255, 255, 255), width=3)
            mx, my = (ax + bx2) / 2, (ay + by2) / 2
            if k == "KESİM 1": my -= 30
            ox = 46 if (x1 + x2) / 2 < 140 else -46
            if aynali: ox = -ox
            t = k; tw = g.textlength(t, font=f_lbl)
            g.rectangle([mx + ox - tw / 2 - 4, my - 11, mx + ox + tw / 2 + 4, my + 11], fill="black")
            g.text((mx + ox, my), t, font=f_lbl, fill="white", anchor="mm")
        img.save(os.path.join(outdir, dosya)); return
    # uç çiftleri (2 ve 4 aynı uçlar: tek çizgi)
    for no, c, a, b, t in ADIMLAR:
        if no == 4: continue
        pa, pb = pad_by[a], pad_by[b]
        (ax, ay), (bx, by) = P(pa[3], pa[4]), P(pb[3], pb[4])
        mx, my = (ax + bx) / 2, (ay + by) / 2
        if no == 1: mx, my = mx, my + 70
        if no == 2: mx, my = mx + (60 if not aynali else -60), my + 140
        if no == 3: my -= 0
        for (px, py) in ((ax, ay), (bx, by)):
            g.ellipse([px - 17, py - 17, px + 17, py + 17], outline=c, width=4)
            g.line([(px, py), (mx, my)], fill=c, width=3)
        t = "2 / 4" if no == 2 else str(no)
        tw = g.textlength(t, font=f_no)
        g.rounded_rectangle([mx - tw / 2 - 9, my - 15, mx + tw / 2 + 9, my + 15], 12, fill=c)
        g.text((mx, my), t, font=f_no, fill="white", anchor="mm")
    # pin adları (yalnız ölçülen pedler), ekran koordinatında yana açılır
    j1 = P(*pad_by[("J5", "1")][3:5]); j2 = P(*pad_by[("J5", "2")][3:5])
    sx = 1 if j1[0] > j2[0] else -1
    yaz = [(("J5", "1"), "J5·1  5V giriş", (sx * 62, 34)), (("J5", "2"), "J5·2  GND", (-sx * 48, 34)),
           (("SW1", "2"), "SW1·2  5V", (0, -32)), (("U1A", "21"), "U1A·21  ESP 5V", (0, 34)),
           (("U1B", "1"), "U1B·1  GND", (0, 34))]
    for k, t, (dx, dy) in yaz:
        p = pad_by[k]; px, py = P(p[3], p[4])
        bb = g.textbbox((px + dx, py + dy), t, font=f_lbl, anchor="mm")
        g.rectangle([bb[0] - 3, bb[1] - 2, bb[2] + 3, bb[3] + 2], fill="white", outline="black")
        g.text((px + dx, py + dy), t, font=f_lbl, fill="black", anchor="mm")
    img.save(os.path.join(outdir, dosya))

if KIP == "2":
    ADIMLAR = [
        (1, (0, 90, 255), ("J4", "1"), ("J4", "2"), "Mavi daireler A–F: önce GÖZLE bak (büyüteç). Kalay / bakır köprüsü varsa temizle, 2'yi yeniden ölç"),
        (2, (0, 170, 80), ("SW1", "2"), ("J5", "2"), "Hâlâ ötüyorsa KESİM 1: üst yolu maket bıçağıyla ince kes -> J4 ·1 ↔ J5 ·2 öter mi?"),
        (3, (230, 120, 0), ("SW1", "2"), ("J5", "2"), "KESİM 2: sağ kenar yolunu kes -> SW1 ·2 ↔ J5 ·2 ve W1 sağ pedi ↔ J5 ·2 ölç"),
        (4, (200, 0, 200), ("SW1", "2"), ("J5", "2"), "Kısa devre bulunca kesikleri birer damla lehimle birleştir"),
    ]
    ciz(False, "kisa_devre2_parca_yuzu.png", "5 V kısa devre: şüpheli yerler (A–F) ve kesim yerleri · PARÇA YÜZÜ")
    ciz(True, "kisa_devre2_lehim_yuzu.png", "5 V kısa devre: şüpheli yerler (A–F) ve kesim yerleri · LEHİM YÜZÜ (aynalı)")
    sys.exit()
ciz(False, "kisa_devre_parca_yuzu.png", "5 V – GND kısa devre arama · PARÇA YÜZÜ (üstten)")
ciz(True, "kisa_devre_lehim_yuzu.png", "5 V – GND kısa devre arama · LEHİM YÜZÜ (ters çevrilmiş, aynalı)")
print("tamam")
