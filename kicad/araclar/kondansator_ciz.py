"""Kondansatör yerleri ve yönleri: pcb.json -> kondansator_yerleri.png (parça yüzü, üstten)."""
import json, sys, os
from PIL import Image, ImageDraw, ImageFont
d = json.load(open(sys.argv[1])); outdir = sys.argv[2]
S = 13.0; X0, Y0, X1, Y1 = 46, 46, 154, 154; UST = 150
W, H = int((X1 - X0) * S), int((Y1 - Y0) * S) + UST
F = lambda n, b=False: ImageFont.truetype("C:/Windows/Fonts/arialbd.ttf" if b else "C:/Windows/Fonts/arial.ttf", n)
img = Image.new("RGB", (W, H), "white"); g = ImageDraw.Draw(img)
P = lambda x, y: ((x - X0) * S, (y - Y0) * S + UST)
g.text((15, 10), "Kondansatörlerin yeri ve yönü · PARÇA YÜZÜ (soketler üstte)", font=F(26, True), fill="black")
for i, t in enumerate(["Elektrolitik (C1, C3): uzun bacak = +, gövdedeki ŞERİT = −. Şeritli bacak GND (−) deliğine girer.",
                       "C3 = 100 µF (SW1'in yanında).  C1 = tasarımda 470 µF; 100 µF de olur (TB6612'nin yanında).",
                       "C4 = 100 nF seramik (pil ölçümü): yönü yok, iki yönde de takılır. Gerilim en az 10 V olsun."]):
    g.text((15, 50 + i * 24), t, font=F(17), fill="black")
for e in d["edges"]: g.line([P(e[1], e[2]), P(e[3], e[4])], fill="black", width=3)
for z in d["zones"]:
    if z and z[0] != "hole": g.polygon([P(*q) for q in z], fill=(238, 238, 238))
for net, x1, y1, x2, y2, w in d["tracks"]:
    g.line([P(x1, y1), P(x2, y2)], fill=(205, 205, 205), width=max(2, int(w * S)))
for ref, num, net, x, y, sx, sy, sh, dr, ori in d["pads"]:
    if not num: continue
    px, py = P(x, y); r = sx * S / 2
    g.ellipse([px - r, py - r, px + r, py + r], fill=(190, 190, 190)); rr = dr * S / 2
    g.ellipse([px - rr, py - rr, px + rr, py + rr], fill="white")
pad = {(p[0], p[1]): p for p in d["pads"]}
for ref, x, y in [("J5", 118.5, 67.3), ("SW1", 129.5, 62.6), ("TB6612", 100, 139.8), ("ESP soketi", 100, 116.2), ("J4", 79.5, 72.4)]:
    px, py = P(x, y); tw = g.textlength(ref, font=F(15, True))
    g.rectangle([px - tw / 2 - 3, py - 10, px + tw / 2 + 3, py + 10], fill=(255, 255, 210), outline="black")
    g.text((px, py), ref, font=F(15, True), fill="black", anchor="mm")
def kond(ref, renk, etiket, lx, ly, polar=True):
    a, b = pad[(ref, "1")], pad[(ref, "2")]
    (ax, ay), (bx, by) = P(a[3], a[4]), P(b[3], b[4])
    cx, cy = (ax + bx) / 2, (ay + by) / 2
    R = 3.4 * S if polar else 2.6 * S
    g.ellipse([cx - R, cy - R, cx + R, cy + R], outline=renk, width=5)
    for (px, py), t, c in (((ax, ay), "+" if polar else "", (220, 0, 0)), ((bx, by), "−" if polar else "", (0, 0, 0))):
        g.ellipse([px - 11, py - 11, px + 11, py + 11], fill=c if polar else (120, 120, 120))
        g.text((px, py), t, font=F(20, True), fill="white", anchor="mm")
    g.line([(cx, cy), (lx, ly)], fill=renk, width=3)
    lines = etiket.split("\n"); h = len(lines) * 22
    tw = max(g.textlength(l, font=F(16, True)) for l in lines)
    g.rectangle([lx - tw / 2 - 8, ly - h / 2 - 6, lx + tw / 2 + 8, ly + h / 2 + 6], fill="white", outline=renk, width=3)
    for i, l in enumerate(lines):
        g.text((lx, ly - h / 2 + 11 + i * 22), l, font=F(16, True), fill="black", anchor="mm")
kond("C3", (0, 90, 255), "C3 · 100 µF\n+ : alt pedi (kartın içine doğru)\n− (şerit): üst pedi (kenara doğru)", *P(118, 84))
kond("C1", (0, 150, 70), "C1 · 470 µF (100 µF olur)\n+ : sağ (TB6612 tarafı)\n− (şerit): sol", *P(66, 138))
kond("C4", (200, 0, 200), "C4 · 100 nF seramik\nyönü yok", *P(64, 92), polar=False)
img.save(os.path.join(outdir, "kondansator_yerleri.png")); print("tamam")
