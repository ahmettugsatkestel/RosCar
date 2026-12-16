"""Test yazılımıyla (pio run -e test) ROS'suz dönerek tarama yapar ve sonucu yukarıdan görünüşle çizer.

Kullanım (Windows, kart USB'de, seri monitör KAPALI):
    python -X utf8 tarama_ciz.py COM5
Pencerede: t = yeni tarama, s = son taramayı CSV kaydet, q = çık.
Çizim: araç ortada, ön (sensörün baktığı yön) YUKARI. Halkalar 25 cm arayla. Kırmızı = duvar, gri çizgi = o yönde
1,2 m içinde duvar yok. Kare bir kutunun ortasında taradığında köşeleri yuvarlak görmen normal: VL53L0X 25° geniş bakar.
"""
import math, sys, threading, time, datetime, os
import tkinter as tk
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"
OLCEK = 250          # piksel / metre
BOY = 700

s = serial.Serial(PORT, 115200, timeout=0.2)
son = []             # [(aci_der, mesafe)]
bilgi = "t'ye bas: araç yerinde ~370° dönecek"
kilit = threading.Lock()


def okuyucu():
    global son, bilgi
    tampon = []
    while True:
        line = s.readline().decode("utf-8", "replace").strip()
        if not line:
            continue
        print(line, flush=True)
        if line.startswith("TARAMA_BASLA"):
            p = line.split()
            tampon = []
            bilgi = f"{p[2]} ölçüm, {p[3]} s, gyro {p[4]}°"
        elif line.startswith("T ") and len(line.split()) == 4:
            _, _, a, r = line.split()
            tampon.append((float(a), float(r)))
        elif line.startswith("TARAMA_BITTI"):
            with kilit:
                son = tampon
        elif line.startswith("TARAMA HATA") or line.startswith("Tarama başlamadı") or line.startswith("Önce"):
            bilgi = line


def ciz():
    c.delete("all")
    m = BOY / 2
    for k in range(1, 6):
        r = k * 0.25 * OLCEK
        c.create_oval(m - r, m - r, m + r, m + r, outline="#ddd")
        c.create_text(m + 3, m - r + 8, text=f"{k * 25} cm", fill="#aaa", anchor="w")
    c.create_line(m, m, m, m - 30, arrow="last", fill="blue", width=2)
    with kilit:
        veri = list(son)
    for a, r in veri:
        # a: ROS açısı (0 = ön, + = sol). Ekranda ön yukarı, sol sola.
        t = math.radians(a)
        if math.isinf(r):
            x, y = -math.sin(t) * 1.2, -math.cos(t) * 1.2
            c.create_line(m, m, m + x * OLCEK, m + y * OLCEK, fill="#eee")
        elif not math.isnan(r):
            x, y = -math.sin(t) * r, -math.cos(t) * r
            px, py = m + x * OLCEK, m + y * OLCEK
            c.create_oval(px - 3, py - 3, px + 3, py + 3, fill="red", outline="")
    etiket.configure(text=bilgi)
    kok.after(300, ciz)


def tus(e):
    global bilgi
    k = e.keysym.lower()
    if k == "t":
        bilgi = "tarıyor..."
        s.write(b"t\n")
    elif k == "s" and son:
        os.makedirs("taramalar", exist_ok=True)
        ad = os.path.join("taramalar", datetime.datetime.now().strftime("tarama_%Y%m%d_%H%M%S.csv"))
        with open(ad, "w", encoding="utf-8") as f:
            f.write("aci_derece,mesafe_m\n")
            for a, r in son:
                f.write(f"{a},{r}\n")
        bilgi = "kaydedildi: " + ad
    elif k in ("q", "escape"):
        kok.destroy()


threading.Thread(target=okuyucu, daemon=True).start()
kok = tk.Tk()
kok.title("RosCar dönerek tarama — t: tara  s: kaydet  q: çık")
c = tk.Canvas(kok, width=BOY, height=BOY, bg="white")
c.pack()
etiket = tk.Label(kok, font=("Consolas", 11), anchor="w")
etiket.pack(fill="x")
kok.bind("<Key>", tus)
ciz()
kok.mainloop()
