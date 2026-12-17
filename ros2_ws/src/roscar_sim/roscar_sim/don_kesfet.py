"""Tek VL53L0X ile "kendi ekseninde dön, en açık yöne git" keşfi (labirent bilgisi gerekmez).

Döngü:
  TARA  yerinde 360° döner, her VL53L0X ölçümünü (yön, mesafe) kaydeder (haritalama bu sırada çevreyi çizer)
  SEC   10°'lik dilimlerde (komşularıyla birlikte) en yakın engeli bulur; önü en az `guvenli` m açık
        olan yönler içinden en uzağını, daha önce gidilmiş yerlere götürenleri cezalandırarak seçer
  DON   o yöne döner
  GIT   `adim` m ya da önünde `dur_mesafe` kalana kadar düz gider, sonra yeniden TARA
Açık yön yoksa durur. /kesif_aktif (std_msgs/Bool) ile durdurulup başlatılır.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import Bool


def fark(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class DonKesfet(Node):
    def __init__(self):
        super().__init__("don_kesfet")
        p = self.declare_parameter
        self.aktif = p("aktif", True).value
        self.tarama_w = p("tarama_w", 0.7).value     # rad/s: 30 Hz ölçümle ~1,3° aralık
        self.donus_w = p("donus_w", 1.2).value
        self.ileri_v = p("ileri_v", 0.10).value
        self.adim = p("adim", 0.30).value            # bir taramadan sonra gidilecek en uzun yol (m)
        self.dur_mesafe = p("dur_mesafe", 0.15).value
        self.guvenli = p("guvenli", 0.30).value
        self.menzil = p("menzil", 1.2).value

        self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Odometry, "odom", self.odom, 10)
        self.create_subscription(Range, "vl53l0x/range", self.mesafe, qos_profile_sensor_data)
        self.create_subscription(Bool, "kesif_aktif", self.aktiflik, 10)

        self.konum = None          # (x, y, yaw)
        self.r = None
        self.durum = "TARA"
        self.ornekler = []
        self.donulen = 0.0
        self.once_yaw = None
        self.hedef_yaw = 0.0
        self.baslangic = None
        self.git_boy = self.adim
        self.ziyaret = []
        self.create_timer(0.05, self.adim_at)
        self.get_logger().info("dön-keşfet hazır" + ("" if self.aktif else " (beklemede: /kesif_aktif true)"))

    def aktiflik(self, m: Bool):
        self.aktif = m.data
        self.get_logger().info("keşif " + ("başladı" if m.data else "durdu"))
        if m.data:
            self.yeni_tarama()
        else:
            self.cmd.publish(Twist())

    def odom(self, m: Odometry):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.konum = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def mesafe(self, m: Range):
        self.r = m.range if math.isfinite(m.range) else math.inf
        if self.durum == "TARA" and self.konum and self.aktif:
            self.ornekler.append((self.konum[2], min(self.r, self.menzil)))

    def yeni_tarama(self):
        self.durum = "TARA"
        self.ornekler = []
        self.donulen = 0.0
        self.once_yaw = None
        if self.konum:
            self.ziyaret.append(self.konum[:2])

    def surus(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd.publish(t)

    def sec(self):
        dilim = math.radians(10)
        n = 36
        en_yakin = [None] * n
        for yaw, r in self.ornekler:
            k = int(((yaw + math.pi) % (2 * math.pi)) / dilim) % n
            en_yakin[k] = r if en_yakin[k] is None else min(en_yakin[k], r)
        x, y, _ = self.konum
        en_iyi, en_iyi_puan = None, -1e9
        for k in range(n):
            komsu = [en_yakin[(k + d) % n] for d in (-1, 0, 1)]
            if any(v is None for v in komsu):
                continue
            acik = min(komsu)
            if acik < self.guvenli:
                continue
            yon = -math.pi + (k + 0.5) * dilim
            hx, hy = x + 0.35 * math.cos(yon), y + 0.35 * math.sin(yon)
            ceza = sum(0.5 for zx, zy in self.ziyaret if math.hypot(hx - zx, hy - zy) < 0.25)
            puan = min(acik, 1.0) - min(ceza, 1.0)
            if puan > en_iyi_puan:
                en_iyi, en_iyi_puan, en_iyi_acik = yon, puan, acik
        if en_iyi is None:
            return None, 0.0
        return en_iyi, en_iyi_acik

    def adim_at(self):
        if not self.aktif or self.konum is None:
            return
        x, y, yaw = self.konum

        if self.durum == "TARA":
            if self.once_yaw is not None:
                self.donulen += abs(fark(yaw, self.once_yaw))
            self.once_yaw = yaw
            if self.donulen < 2 * math.pi + 0.3:
                self.surus(0, self.tarama_w)
                return
            self.surus(0, 0)
            yon, acik = self.sec()
            if yon is None:
                self.get_logger().warn("açık yön yok (her yön < %.2f m), keşif durdu" % self.guvenli)
                self.aktif = False
                return
            self.hedef_yaw = yon
            self.git_boy = min(self.adim, acik - self.dur_mesafe)
            self.get_logger().info(
                f"tarama bitti ({len(self.ornekler)} ölçüm): {math.degrees(yon):.0f}° yönü "
                f"{acik:.2f} m açık, {self.git_boy:.2f} m gidiyorum")
            self.durum = "DON"

        elif self.durum == "DON":
            e = fark(self.hedef_yaw, yaw)
            if abs(e) < 0.05:
                self.surus(0, 0)
                self.baslangic = (x, y)
                self.durum = "GIT"
                return
            w = max(-self.donus_w, min(self.donus_w, 2.5 * e))
            if abs(w) < 0.5:
                w = math.copysign(0.5, w)
            self.surus(0, w)

        elif self.durum == "GIT":
            gidilen = math.hypot(x - self.baslangic[0], y - self.baslangic[1])
            onde = self.r if self.r is not None else math.inf
            if onde < self.dur_mesafe or gidilen >= self.git_boy:
                self.surus(0, 0)
                self.yeni_tarama()
                return
            self.surus(self.ileri_v, 2.0 * fark(self.hedef_yaw, yaw))


def main():
    rclpy.init()
    rclpy.spin(DonKesfet())


if __name__ == "__main__":
    main()
