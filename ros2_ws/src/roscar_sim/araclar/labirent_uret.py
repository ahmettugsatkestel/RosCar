"""1 m x 1 m labirent üretir: Gazebo dünyası (.sdf) + RViz için duvar listesi (.json).

Izgara N x N hücre; hücre adımı = 1 m / N. Varsayılan N = 4 -> 25 cm koridor
(duvar 12 mm kalın olunca ~23,8 cm boş geçiş). RosCar 100 x 100 mm, köşegeni 141 mm:
koridorda yerinde dönebilir, iki yanda ~6,9 cm pay kalır.
Duvar yüksekliği 10 cm (VL53L0X yerden 47 mm'de).

Labirent "mükemmel" labirenttir (her hücreye tek yol), sabit tohumla hep aynı çıkar.
Başlangıç sol-alt hücre (B), hedef sağ-üst hücre (H). Dış duvar kapalı.

Kullanım:
  python3 labirent_uret.py                 # N=4, tohum=7
  python3 labirent_uret.py --n 5 --tohum 3 --ad labirent_5x5
"""
import argparse
import json
import math
import os
import random

KENAR = 1.0        # m
KALINLIK = 0.012   # m
YUKSEKLIK = 0.10   # m

ap = argparse.ArgumentParser()
ap.add_argument("--n", type=int, default=4)
ap.add_argument("--tohum", type=int, default=7)
ap.add_argument("--ad", default="labirent_1m")
ap.add_argument("--nesne", choices=["kup", "levha"], default="kup",
                help="kup: ortaya yakın tek kırmızı küp (aranan nesne); levha: duvarlarda 5 renkli şekil")
a = ap.parse_args()
N = a.n
ADIM = KENAR / N
rnd = random.Random(a.tohum)

# --- hücre duvarları: dikey[i][j] = hücre (i,j) ile (i+1,j) arası; yatay[i][j] = (i,j)-(i,j+1)
dikey = [[True] * N for _ in range(N - 1)]
yatay = [[True] * (N - 1) for _ in range(N)]
gor = {(0, 0)}
yigin = [(0, 0)]
while yigin:
    i, j = yigin[-1]
    kom = [(i + di, j + dj) for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
           if 0 <= i + di < N and 0 <= j + dj < N and (i + di, j + dj) not in gor]
    if not kom:
        yigin.pop()
        continue
    ni, nj = rnd.choice(kom)
    if ni != i:
        dikey[min(i, ni)][j] = False
    else:
        yatay[i][min(j, nj)] = False
    gor.add((ni, nj))
    yigin.append((ni, nj))

# --- duvar parçaları (merkez x, y, boy x, boy y), labirent merkezi (0,0)
o = -KENAR / 2
duvarlar = []
L = KENAR + KALINLIK
duvarlar += [(0, o, L, KALINLIK), (0, -o, L, KALINLIK), (o, 0, KALINLIK, L), (-o, 0, KALINLIK, L)]
for i in range(N - 1):
    for j in range(N):
        if dikey[i][j]:
            duvarlar.append((o + (i + 1) * ADIM, o + (j + 0.5) * ADIM, KALINLIK, ADIM + KALINLIK))
for i in range(N):
    for j in range(N - 1):
        if yatay[i][j]:
            duvarlar.append((o + (i + 0.5) * ADIM, o + (j + 1) * ADIM, ADIM + KALINLIK, KALINLIK))

# --- başlangıç: (0,0) hücresi, açık olan yöne bakar
# --- renkli şekiller: duvar yüzlerine yapışık 6 cm levhalar, merkezleri kamera yüksekliğinde
# (hücre i, j, duvar tarafı K/G/D/B = kuzey +y / güney -y / doğu +x / batı -x)
SEKIL_BOY = 0.06
SEKIL_Z = 0.066          # kamera merkezi yerden 65,75 mm
RENKLER = {"kirmizi": (0.85, 0.1, 0.1), "mavi": (0.1, 0.25, 0.9), "sari": (0.95, 0.85, 0.1),
           "mor": (0.55, 0.15, 0.75)}
SEKIL_LISTESI = [("kirmizi", "kare", 0, 3, "K"), ("mavi", "daire", 3, 0, "D"),
                 ("sari", "ucgen", 1, 2, "B"), ("mor", "ucgen", 2, 1, "B"),
                 ("mavi", "kare", 3, 3, "D")]


def duvar_var(i, j, taraf):
    if taraf == "K":
        return j == N - 1 or yatay[i][j]
    if taraf == "G":
        return j == 0 or yatay[i][j - 1]
    if taraf == "D":
        return i == N - 1 or dikey[i][j]
    return i == 0 or dikey[i - 1][j]


# --- aranan 3B nesne: 6 cm kırmızı küp, yerde, labirent merkezine en yakın çıkmaz hücrenin ortasında
# (koridoru kapatmasın diye çıkmaz hücre seçilir)
KUP_BOY = 0.06


def cikmaz_mi(i, j):
    return sum(duvar_var(i, j, t) for t in "KGDB") == 3


sekiller = []
if a.nesne == "kup":
    adaylar = sorted(((i, j) for i in range(N) for j in range(N)
                      if cikmaz_mi(i, j) and (i, j) not in ((0, 0), (N - 1, N - 1))),
                     key=lambda h: math.hypot(o + (h[0] + 0.5) * ADIM, o + (h[1] + 0.5) * ADIM))
    i, j = adaylar[0]
    sekiller.append({"renk": "kirmizi", "sekil": "kare", "tip": "kup", "hucre": [i, j], "duvar": "-",
                     "x": round(o + (i + 0.5) * ADIM, 4), "y": round(o + (j + 0.5) * ADIM, 4),
                     "z": KUP_BOY / 2, "yon": 0.0})
    SEKIL_LISTESI = []
for renk, sekil, i, j, taraf in SEKIL_LISTESI:
    if not duvar_var(i, j, taraf):
        print(f"uyarı: ({i},{j}) {taraf} tarafında duvar yok, {renk} {sekil} konmadı")
        continue
    cx, cy = o + (i + 0.5) * ADIM, o + (j + 0.5) * ADIM
    yuz = ADIM / 2 - KALINLIK / 2 - 0.0015
    x, y, psi = {"K": (cx, cy + yuz, -math.pi / 2), "G": (cx, cy - yuz, math.pi / 2),
                 "D": (cx + yuz, cy, math.pi), "B": (cx - yuz, cy, 0.0)}[taraf]
    sekiller.append({"renk": renk, "sekil": sekil, "hucre": [i, j], "duvar": taraf,
                     "x": round(x, 4), "y": round(y, 4), "z": SEKIL_Z, "yon": psi})

bx, by = o + ADIM / 2, o + ADIM / 2
byaw = 0.0 if not dikey[0][0] else math.pi / 2
hx, hy = o + (N - 0.5) * ADIM, o + (N - 0.5) * ADIM

kok = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
modeller = []
for k, (x, y, sx, sy) in enumerate(duvarlar):
    modeller.append(f"""      <link name="duvar_{k}">
        <pose>{x:.4f} {y:.4f} {YUKSEKLIK / 2:.4f} 0 0 0</pose>
        <collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} {YUKSEKLIK}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} {YUKSEKLIK}</size></box></geometry>
          <material><ambient>0.92 0.92 0.88 1</ambient><diffuse>0.92 0.92 0.88 1</diffuse></material></visual>
      </link>""")

def sekil_sdf(k, s):
    r, g, bb = RENKLER[s["renk"]]
    mat = f"<material><ambient>{r} {g} {bb} 1</ambient><diffuse>{r} {g} {bb} 1</diffuse></material>"
    h = SEKIL_BOY / 2
    if s.get("tip") == "kup":
        geo = f"<box><size>{KUP_BOY} {KUP_BOY} {KUP_BOY}</size></box>"
        return f"""      <link name="nesne_{k}_kirmizi_kup">
        <pose>{s['x']} {s['y']} {s['z']} 0 0 0</pose>
        <collision name="c"><geometry>{geo}</geometry></collision>
        <visual name="v"><geometry>{geo}</geometry>{mat}</visual>
      </link>"""
    if s["sekil"] == "kare":
        geo = f"<box><size>0.002 {SEKIL_BOY} {SEKIL_BOY}</size></box>"
        vpoz = "0 0 0 0 0 0"
    elif s["sekil"] == "daire":
        geo = f"<cylinder><radius>{h}</radius><length>0.002</length></cylinder>"
        vpoz = "0 0 0 0 1.5708 0"
    else:   # eşkenar üçgen, yüksekliği SEKIL_BOY, ucu yukarıda (görsel x ekseni aşağı bakar)
        kenar = SEKIL_BOY * 2 / math.sqrt(3)
        geo = (f"<polyline><point>{-h} 0</point><point>{h} {kenar / 2:.4f}</point>"
               f"<point>{h} {-kenar / 2:.4f}</point><height>0.002</height></polyline>")
        vpoz = "0 0 -0.001 0 1.5708 0"
    return f"""      <link name="sekil_{k}_{s['renk']}_{s['sekil']}">
        <pose>{s['x']} {s['y']} {s['z']} 0 0 {s['yon']:.4f}</pose>
        <visual name="v"><pose>{vpoz}</pose><geometry>{geo}</geometry>{mat}</visual>
      </link>"""


SEKIL_SDF = "\n".join(sekil_sdf(k, s) for k, s in enumerate(sekiller))

sdf = f"""<?xml version="1.0"?>
<!-- labirent_uret.py ile üretildi: N={N}, tohum={a.tohum}, hücre {ADIM * 100:.1f} cm, duvar {KALINLIK * 1000:.0f} mm x {YUKSEKLIK * 100:.0f} cm -->
<sdf version="1.9">
  <world name="labirent">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="gunes">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <model name="zemin">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>4 4</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>4 4</size></plane></geometry>
          <material><ambient>0.35 0.4 0.45 1</ambient><diffuse>0.35 0.4 0.45 1</diffuse></material></visual>
      </link>
    </model>

    <!-- tepe kamerası: labirenti yukarıdan izlemek için (robotta değil, dünyada sabit) -->
    <model name="tepe_kamera">
      <static>true</static>
      <pose>0 0 1.25 0 1.5708 1.5708</pose>
      <link name="link">
        <sensor name="tepe_kamera" type="camera">
          <topic>tepe_kamera</topic>
          <update_rate>5</update_rate>
          <always_on>true</always_on>
          <camera>
            <horizontal_fov>0.9</horizontal_fov>
            <image><width>640</width><height>640</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>5</far></clip>
          </camera>
        </sensor>
      </link>
    </model>

    <model name="labirent">
      <static>true</static>
{chr(10).join(modeller)}
{SEKIL_SDF}
      <link name="hedef">
        <pose>{hx:.4f} {hy:.4f} 0.0005 0 0 0</pose>
        <visual name="v"><geometry><box><size>{ADIM * 0.6:.3f} {ADIM * 0.6:.3f} 0.001</size></box></geometry>
          <material><ambient>0.2 0.8 0.3 1</ambient><diffuse>0.2 0.8 0.3 1</diffuse></material></visual>
      </link>
    </model>
  </world>
</sdf>
"""
with open(os.path.join(kok, "worlds", a.ad + ".sdf"), "w") as f:
    f.write(sdf)
with open(os.path.join(kok, "config", a.ad + ".json"), "w") as f:
    json.dump({"n": N, "tohum": a.tohum, "adim": ADIM, "kalinlik": KALINLIK, "yukseklik": YUKSEKLIK,
               "baslangic": [bx, by, byaw], "hedef": [hx, hy], "nesne": a.nesne,
               "duvarlar": [list(d) for d in duvarlar],
               "sekiller": sekiller}, f, indent=1)

# terminalde kaba çizim (yukarı = +y)
for j in range(N - 1, -1, -1):
    ust = "+"
    for i in range(N):
        ust += ("---" if (j == N - 1 or yatay[i][j]) else "   ") + "+"
    print(ust)
    satir = "|"
    for i in range(N):
        h = " B " if (i, j) == (0, 0) else " H " if (i, j) == (N - 1, N - 1) else "   "
        satir += h + ("|" if (i == N - 1 or dikey[i][j]) else " ")
    print(satir)
print("+" + "---+" * N)
for s in sekiller:
    yer = "küp, hücre ortası" if s.get("tip") == "kup" else f"{s['duvar']} duvarı"
    print(f"  {s['renk']} {s['sekil']}: hücre {tuple(s['hucre'])} {yer} ({s['x']}, {s['y']})")
print(f"{len(duvarlar)} duvar, {len(sekiller)} şekil, başlangıç ({bx:.3f}, {by:.3f}) yaw {math.degrees(byaw):.0f}°")
