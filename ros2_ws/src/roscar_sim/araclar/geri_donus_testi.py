#!/usr/bin/env python3
"""RosCar geri dönüş (kapalı rota) testi.

Araç başlangıç noktasına göre bir rota izler (ileri, sola, sağa), sonra AYNI yoldan
geri gelip başlangıç noktasında başlangıç yönüne döner. Odometriye göre hata ~0 olur;
gerçekteki kayma (bantla ölçülen) toplam odometri hatasını gösterir.

Kullanım:  python3 geri_donus_testi.py            (varsayılan rota)
           python3 geri_donus_testi.py --olcek 0.5 (rotayı yarı boyuta küçült)
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

# Başlangıca göre noktalar (m): +x ileri, +y sol
GIDIS = [(0.50, 0.0), (0.50, 0.30), (0.90, 0.30)]
# --rota kare: 60 ileri, sağ, 60, sağ, 85, sağ, 60, sağ, 25 -> başlangıçta kapanır (geri dönmeden)
ROTALAR = {"kare": [(0.60, 0.0), (0.60, -0.60), (-0.25, -0.60), (-0.25, 0.0), (0.0, 0.0)]}

V_MAKS, V_MIN = 0.08, 0.03       # m/s
W_MAKS, W_MIN = 0.8, 0.30        # rad/s
ACI_TOL = math.radians(1.5)
MESAFE_TOL = 0.005               # m
BEKLE = 0.6                      # s, her duruştan sonra
ZAMAN_ASIMI = 400.0              # s
ENGEL = 0.06                     # m: düz giderken ToF bundan yakını görürse dur
ENGEL_BEKLE = 10.0               # s: engel kalkmazsa rotayı bırak


def norm(a):
    return math.atan2(math.sin(a), math.cos(a))


def sinirla(x, lo, hi):
    return max(lo, min(hi, x))


class GeriDonus(Node):
    def __init__(self, olcek, rota="", tara=False, tara_w=0.4):
        super().__init__("geri_donus_testi")
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Odometry, "odom", self.odom_cb, 50)
        self.create_subscription(Range, "vl53l0x/range", self.tof_cb, qos_profile_sensor_data)
        self.on = math.inf            # ön ToF (m)
        self.engel_t = None
        self.poz = None
        self.bas = None
        gidis = [(x * olcek, y * olcek) for x, y in GIDIS]
        self.rota = gidis + list(reversed(gidis[:-1])) + [(0.0, 0.0)]
        if rota:
            self.rota = [(x * olcek, y * olcek) for x, y in ROTALAR[rota]]
        self.i = 0
        self.tara = tara              # her noktada (ve başta) yerinde 360° ToF taraması
        self.tara_w = tara_w
        self.sonraki = "don"
        self.donulen = 0.0
        self.once_yaw = None
        self.evre = "bekle_odom"
        self.evre_t = time.time()
        self.bas_t = time.time()
        self.onceki = (0.0, 0.0)
        self.tamam_say = 0
        self.create_timer(0.05, self.dongu)

    def odom_cb(self, m):
        q = m.pose.pose.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        self.poz = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def tof_cb(self, m):
        self.on = m.range if math.isfinite(m.range) and m.range > 0 else math.inf

    def dunya(self, p):
        x0, y0, a0 = self.bas
        return (x0 + p[0] * math.cos(a0) - p[1] * math.sin(a0),
                y0 + p[0] * math.sin(a0) + p[1] * math.cos(a0))

    def yerel(self):
        x0, y0, a0 = self.bas
        dx, dy = self.poz[0] - x0, self.poz[1] - y0
        return (dx * math.cos(a0) + dy * math.sin(a0),
                -dx * math.sin(a0) + dy * math.cos(a0),
                math.degrees(norm(self.poz[2] - a0)))

    def gonder(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.pub.publish(t)

    def gec(self, evre):
        self.gonder()
        self.evre = evre
        self.evre_t = time.time()
        self.tamam_say = 0

    def dongu(self):
        if self.poz is None:
            return
        if time.time() - self.bas_t > ZAMAN_ASIMI and self.evre != "bitti":
            self.get_logger().error("zaman aşımı, duruyorum")
            self.gec("bitti")
            raise SystemExit
            return
        if self.evre == "bekle_odom":
            self.bas = self.poz
            self.get_logger().info(
                f"başlangıç: x={self.bas[0]:.3f} y={self.bas[1]:.3f} yön={math.degrees(self.bas[2]):.1f}°")
            self.get_logger().info("rota: " + " -> ".join(f"({x:.2f},{y:.2f})" for x, y in self.rota))
            self.tara_basla("don")
            return
        if time.time() - self.evre_t < BEKLE:      # her adımdan önce dur ve otur
            self.gonder()
            return

        x, y, yaw = self.poz
        if self.evre == "tara":
            if self.once_yaw is not None:
                self.donulen += abs(norm(yaw - self.once_yaw))
            self.once_yaw = yaw
            if self.donulen < 2 * math.pi:
                self.gonder(0.0, -self.tara_w)     # sağa (rota da sağa dönüyor)
            else:
                self.get_logger().info("tarama bitti")
                self.gec(self.sonraki)
            return
        if self.evre in ("don", "son_don"):
            if self.evre == "don":
                tx, ty = self.dunya(self.rota[self.i])
                hedef = math.atan2(ty - y, tx - x)
            else:
                hedef = self.bas[2]
            hata = norm(hedef - yaw)
            if abs(hata) < ACI_TOL:
                self.tamam_say += 1
                self.gonder()
                if self.tamam_say >= 4:
                    if self.evre == "don":
                        self.gec("git")
                    else:
                        self.bitir()
                return
            self.tamam_say = 0
            w = sinirla(2.0 * hata, -W_MAKS, W_MAKS)
            if abs(w) < W_MIN:
                w = math.copysign(W_MIN, w)
            self.gonder(0.0, w)
            return

        if self.evre == "git":
            tx, ty = self.dunya(self.rota[self.i])
            sx, sy = self.dunya(self.onceki)
            seg = math.atan2(ty - sy, tx - sx)
            kalan = (tx - x) * math.cos(seg) + (ty - y) * math.sin(seg)
            if kalan < MESAFE_TOL:
                lx, ly, la = self.yerel()
                self.get_logger().info(
                    f"nokta {self.i + 1}/{len(self.rota)} {self.rota[self.i]} -> "
                    f"odom: ({lx:.3f}, {ly:.3f}) yön {la:.1f}°")
                self.onceki = self.rota[self.i]
                self.i += 1
                self.tara_basla("son_don" if self.i >= len(self.rota) else "don")
                return
            if self.on < ENGEL and kalan > self.on - 0.02:   # hedef engelden önce değilse
                if self.engel_t is None:
                    self.engel_t = time.time()
                    self.get_logger().warn(f"önde engel {self.on * 100:.0f} cm, bekliyorum")
                self.gonder()
                if time.time() - self.engel_t > ENGEL_BEKLE:
                    self.get_logger().error("engel kalkmadı, rota bırakıldı")
                    self.gec("bitti")
                    raise SystemExit
                return
            if self.engel_t is not None:
                self.get_logger().info("engel kalktı, devam")
                self.engel_t = None
            hata = norm(math.atan2(ty - y, tx - x) - yaw) if kalan > 0.03 else 0.0
            v = sinirla(0.8 * kalan, V_MIN, V_MAKS)
            self.gonder(v, sinirla(2.0 * hata, -0.5, 0.5))

    def tara_basla(self, sonraki):
        if not self.tara or (sonraki == "son_don"):   # bitişte başlangıç taraması zaten var
            self.gec(sonraki)
            return
        self.sonraki = sonraki
        self.donulen, self.once_yaw = 0.0, None
        self.get_logger().info(f"nokta {self.i}: 360° tarama")
        self.gec("tara")

    def bitir(self):
        self.gonder()
        lx, ly, la = self.yerel()
        self.get_logger().info("=" * 50)
        self.get_logger().info(
            f"BİTTİ. Odometriye göre başlangıçtan fark: ileri {lx * 1000:.1f} mm, "
            f"sol {ly * 1000:.1f} mm, yön {la:.2f}°")
        self.get_logger().info("Şimdi gerçek kaymayı bantla ölçün.")
        self.evre = "bitti"
        raise SystemExit


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--olcek", type=float, default=1.0)
    ap.add_argument("--rota", default="", choices=[""] + list(ROTALAR))
    ap.add_argument("--tara", action="store_true", help="her noktada 360° ToF taraması")
    ap.add_argument("--tara_w", type=float, default=0.4, help="tarama dönüş hızı (rad/s)")
    a = ap.parse_args()
    rclpy.init()
    n = GeriDonus(a.olcek, a.rota, a.tara, a.tara_w)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit, Exception):
        pass
    finally:
        try:
            for _ in range(5):
                n.gonder()
                time.sleep(0.02)
        except Exception:
            pass


if __name__ == "__main__":
    main()
