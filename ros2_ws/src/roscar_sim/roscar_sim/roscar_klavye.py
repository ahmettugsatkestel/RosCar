"""RosCar v2'yi terminalden klavyeyle sürme + teker testi. Ekranda canlı enkoder / mesafe / konum.

  ros2 run roscar_sim roscar_klavye      (gercek.launch.py çalışırken, ayrı terminalde)

Sürüş (basılan komut SPACE'e kadar sürer):
  w ileri   s geri   a sola dön   d sağa dön   SPACE dur
  + / -  hızı artır / azalt
Teker testi (araç HAVADAYKEN, 0,6 s döner):
  1 sol teker ileri   2 sol teker geri   3 sağ teker ileri   4 sağ teker geri
Haritalama (harita her an canlı çizilir, RViz'de görünür):
  t  yerinde 360° dön ve çevreyi tara
  m  haritayı kaydet (~/roscar_suru/haritalar/harita_<saat>.pgm + .png)
Otomatik keşif:  k başlat   l durdur   (w/a/s/d'ye basınca otomatik keşif durur)
Güvenlik: ileri giderken VL53L0X önde 12 cm'den yakın engel görürse araç durur.
Çıkış:  Ctrl+C ya da ESC
"""
import json
import math
import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, String

TEST_PWM = 400
ON_DUR = 0.12        # m: ileri giderken bu mesafede dur
TARAMA_W = 0.7       # rad/s


class Klavye(Node):
    def __init__(self):
        super().__init__("roscar_klavye")
        self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.komut = self.create_publisher(String, "roscar/komut", 10)
        self.kesif = self.create_publisher(Bool, "kesif_aktif", 10)
        self.create_subscription(String, "roscar/durum", self.durum_geldi, 10)
        self.create_subscription(Odometry, "odom", self.odom_geldi, 10)
        self.create_subscription(Range, "vl53l0x/range", self.mesafe_geldi, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "map", self.harita_geldi,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.yaw = None
        self.onde = math.inf
        self.harita = None
        self.tarama = None        # [dönülen açı, önceki yaw]
        self.otomatik = False
        self.durum = {}
        self.v = self.w = 0.0
        self.hiz = 0.10
        self.test = None          # (pwm_sol, pwm_sag, bitis)
        self.test_enc0 = None
        self.mesaj = "hazır"

    def durum_geldi(self, m):
        try:
            self.durum = json.loads(m.data)
        except ValueError:
            pass

    def odom_geldi(self, m):
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def mesafe_geldi(self, m):
        self.onde = m.range if math.isfinite(m.range) else math.inf

    def harita_geldi(self, m):
        self.harita = m

    def harita_kaydet(self):
        h = self.harita
        if h is None:
            return "harita henüz yok"
        klasor = os.path.expanduser("~/roscar_suru/haritalar")
        os.makedirs(klasor, exist_ok=True)
        ad = os.path.join(klasor, time.strftime("harita_%H%M%S"))
        w, y = h.info.width, h.info.height
        # PGM (map_server biçimi): boş 254, dolu 0, bilinmiyor 205; satırlar yukarıdan aşağı
        piksel = bytearray()
        for j in range(y - 1, -1, -1):
            for v in h.data[j * w:(j + 1) * w]:
                piksel.append(205 if v < 0 else (0 if v > 65 else (254 if v < 35 else 205)))
        with open(ad + ".pgm", "wb") as f:
            f.write(f"P5\n{w} {y}\n255\n".encode() + bytes(piksel))
        with open(ad + ".yaml", "w") as f:
            f.write(f"image: {os.path.basename(ad)}.pgm\nresolution: {h.info.resolution}\n"
                    f"origin: [{h.info.origin.position.x}, {h.info.origin.position.y}, 0.0]\n"
                    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
        try:
            import numpy as np
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            plt.imsave(ad + ".png", np.frombuffer(bytes(piksel), np.uint8).reshape(y, w), cmap="gray")
        except Exception:
            pass
        return f"harita kaydedildi: {ad}.pgm"

    def otomatigi_durdur(self):
        if self.otomatik:
            self.kesif.publish(Bool(data=False))
            self.otomatik = False

    def tus(self, c):
        if c in "wasdt12345":
            self.otomatigi_durdur()
        if c in "wasd 1234kl":
            self.tarama = None
        if c == "t":
            self.v = self.w = 0.0
            self.tarama = [0.0, self.yaw]
            self.mesaj = "360° tarama"
        elif c == "m":
            self.mesaj = self.harita_kaydet()
        elif c == "w":
            self.v, self.w, self.mesaj = self.hiz, 0.0, "ileri"
        elif c == "s":
            self.v, self.w, self.mesaj = -self.hiz, 0.0, "geri"
        elif c == "a":
            self.v, self.w, self.mesaj = 0.0, self.hiz * 15, "sola dön"
        elif c == "d":
            self.v, self.w, self.mesaj = 0.0, -self.hiz * 15, "sağa dön"
        elif c == " ":
            self.v = self.w = 0.0
            self.test = None
            self.mesaj = "dur"
        elif c in "+=":
            self.hiz = min(0.25, self.hiz + 0.02)
            self.mesaj = f"hız {self.hiz:.2f} m/s"
        elif c == "-":
            self.hiz = max(0.04, self.hiz - 0.02)
            self.mesaj = f"hız {self.hiz:.2f} m/s"
        elif c in "1234":
            self.v = self.w = 0.0
            pl, pr = {"1": (TEST_PWM, 0), "2": (-TEST_PWM, 0),
                      "3": (0, TEST_PWM), "4": (0, -TEST_PWM)}[c]
            self.test = (pl, pr, time.time() + 0.6)
            self.test_enc0 = list(self.durum.get("enc", [0, 0]))
            self.mesaj = {"1": "TEST sol ileri", "2": "TEST sol geri",
                          "3": "TEST sağ ileri", "4": "TEST sağ geri"}[c]
        elif c == "k":
            self.v = self.w = 0.0
            self.kesif.publish(Bool(data=True))
            self.otomatik = True
            self.mesaj = "otomatik keşif başladı (dön, en açık yöne git)"
        elif c == "l":
            self.kesif.publish(Bool(data=False))
            self.otomatik = False
            self.v = self.w = 0.0
            self.mesaj = "keşif durdu"

    def gonder(self):
        if self.test:
            pl, pr, bitis = self.test
            if time.time() < bitis:
                self.komut.publish(String(data=f"P {pl} {pr}"))
                return
            self.komut.publish(String(data="S"))
            e0, e1 = self.test_enc0, self.durum.get("enc", [0, 0])
            self.mesaj += f" bitti -> enkoder değişimi sol {e1[0] - e0[0]:+d}, sağ {e1[1] - e0[1]:+d}"
            self.test = None
            return
        if self.tarama is not None:
            if self.yaw is None:
                return
            if self.tarama[1] is not None:
                self.tarama[0] += abs(math.atan2(math.sin(self.yaw - self.tarama[1]),
                                                 math.cos(self.yaw - self.tarama[1])))
            self.tarama[1] = self.yaw
            if self.tarama[0] >= 2 * math.pi:
                self.tarama = None
                self.cmd.publish(Twist())
                self.mesaj = "tarama bitti"
                return
            t = Twist()
            t.angular.z = TARAMA_W
            self.cmd.publish(t)
            return
        if self.v > 0 and self.onde < ON_DUR:
            self.v = self.w = 0.0
            self.cmd.publish(Twist())
            self.mesaj = f"DUR: önde engel {self.onde * 100:.0f} cm"
            return
        if self.v or self.w:
            t = Twist()
            t.linear.x, t.angular.z = self.v, self.w
            self.cmd.publish(t)

    def satir(self):
        d = self.durum
        k = d.get("konum", [0, 0, 0])
        mm = d.get("mm", 0)
        return (f"enk sol {d.get('enc', [0, 0])[0]:>7} sağ {d.get('enc', [0, 0])[1]:>7} | "
                f"mesafe {mm:>5} mm | x {k[0]:+.2f} y {k[1]:+.2f} yön {k[2]:+6.1f}° | "
                f"{d.get('hz', 0)} paket/s | {self.mesaj}")


def main():
    rclpy.init()
    n = Klavye()
    print(__doc__)
    eski = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        son_gonder = son_yaz = 0.0
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.02)
            if select.select([sys.stdin], [], [], 0)[0]:
                c = sys.stdin.read(1)
                if c == "\x1b":
                    break
                n.tus(c.lower())
            t = time.time()
            if t - son_gonder > 0.1:
                son_gonder = t
                n.gonder()
            if t - son_yaz > 0.2:
                son_yaz = t
                sys.stdout.write("\r\033[K" + n.satir())
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        n.cmd.publish(Twist())
        n.komut.publish(String(data="S"))
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, eski)
        print()


if __name__ == "__main__":
    main()
