"""Gerçek RosCar v2 ile WiFi (UDP) köprüsü.

Araçtaki firmware (roscar_v2/firmware/roscar_wifi) ile konuşur ve simülasyondaki konuları üretir,
böylece haritalama ve keşif düğümleri gerçek araçta da aynen çalışır.

Giriş:  /cmd_vel (geometry_msgs/Twist)
        /roscar/komut (std_msgs/String): firmware'e ham komut, örn. "?" ya da "C 1 0 0 0 0 0"
Çıkış:  /odom + tf odom->base_footprint, /joint_states, /imu,
        /vl53l0x/scan (LaserScan, VL53L0X'in tek mesafesi birkaç ışınlık dar koni olarak),
        /vl53l0x/range (Range), /roscar/durum (String, saniyede bir)

Araç bulunması: `esp_ip` boşsa aracın 8889'a yaptığı "ROSCAR <ip>" yayını beklenir.
"""
import json
import math
import socket

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, LaserScan, Range
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

PORT_ARAC, PORT_YAYIN = 8888, 8889


def aci_farki(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class RoscarKopru(Node):
    def __init__(self):
        super().__init__("roscar_kopru")
        p = self.declare_parameter
        self.esp_ip = p("esp_ip", "").value
        self.otomatik = not self.esp_ip                 # IP yayından bulunduysa, susunca yeniden ara
        self.sessiz = 0
        self.son_ham = None
        self.tik_tur = p("tik_tur", 330.0).value        # teker bir turda enkoder tiki (half-quad)
        self.teker_r = p("teker_r", 0.017).value
        self.iz = p("iz", 0.083).value                  # iki teker arası (m)
        self.maks_v = p("maks_v", 0.25).value
        self.maks_w = p("maks_w", 3.0).value
        self.ivme = p("ivme", 0.6).value                # m/s² (teker başına)
        self.yaw_imu = p("yaw_imu", True).value         # yaw IMU'dan (false: enkoderden)
        # Gyro ölçek düzeltmesi: gerçek açı / IMU'nun ölçtüğü açı (1.0 = düzeltme yok).
        # Yaw artışı ve açısal hız (gz) bununla çarpılır.
        self.imu_olcek = p("imu_olcek", 1.0).value
        self.menzil_maks = p("menzil_maks", 1.2).value  # VL53L0X varsayılan kipte güvenilir menzil
        self.isin_sayisi = p("isin_sayisi", 3).value
        self.isin_acisi = p("isin_acisi", 0.17).value   # koninin toplam açısı (rad)
        self.tof_cerceve = p("tof_cerceve", "tof_on_link").value
        # Firmware'in "sol" kanalı aslında SAĞ tekeri sürüp ölçüyorsa (motor+enkoder kabloları
        # yer değiştirmiş): komutlar ve telemetri burada sağ/sol takas edilir.
        self.taraf_takas = p("taraf_takas", True).value

        self.sok = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sok.bind(("", 0))
        self.sok.setblocking(False)
        self.yayin = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.yayin.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.yayin.bind(("", PORT_YAYIN))
        self.yayin.setblocking(False)

        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.js_pub = self.create_publisher(JointState, "joint_states", 10)
        self.imu_pub = self.create_publisher(Imu, "imu", 10)
        self.scan_pub = self.create_publisher(LaserScan, "vl53l0x/scan", 10)
        self.range_pub = self.create_publisher(Range, "vl53l0x/range", 10)
        self.durum_pub = self.create_publisher(String, "roscar/durum", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, "cmd_vel", self.cmd_vel, 10)
        self.create_subscription(String, "roscar/komut", self.ham_komut, 10)

        self.v = self.w = 0.0
        self.son_cmd = self.get_clock().now()
        self.hedef_l = self.hedef_r = 0.0               # m/s, ivme sınırlı
        self.x = self.y = self.yaw = 0.0
        self.once = None                                # (encL, encR, yaw_imu)
        self.son_rseq = None
        self.son_paket = None
        self.paket_say = 0
        self.son = {}
        self.ters_say = 0

        self.create_timer(0.005, self.oku)
        self.create_timer(0.05, self.gonder)
        self.create_timer(1.0, self.durum)
        self.get_logger().info(
            f"RosCar köprüsü: araç {'IP ' + self.esp_ip if self.esp_ip else 'yayını bekleniyor (8889)'}")

    # ---------- PC -> araç ----------
    def cmd_vel(self, m: Twist):
        self.v = max(-self.maks_v, min(self.maks_v, m.linear.x))
        self.w = max(-self.maks_w, min(self.maks_w, m.angular.z))
        self.son_cmd = self.get_clock().now()

    def yolla(self, metin):
        if self.esp_ip:
            try:
                self.sok.sendto(metin.encode(), (self.esp_ip, PORT_ARAC))
            except OSError as e:
                self.get_logger().warn(f"gönderilemedi: {e}", throttle_duration_sec=5.0)

    def ham_komut(self, m: String):
        if m.data.startswith("P"):        # ham PWM testi: bu sırada hız komutu gönderme
            self.son_ham = self.get_clock().now()
            p = m.data.split()
            if self.taraf_takas and len(p) == 3:
                self.yolla(f"P {p[2]} {p[1]}")
                return
        else:
            self.get_logger().info(f"araca: {m.data}")
        self.yolla(m.data)

    def gonder(self):   # 20 Hz; komut gelmese de gönderilir (araç 400 ms'de durur)
        if self.son_ham and (self.get_clock().now() - self.son_ham).nanoseconds < 3e8:
            return
        if (self.get_clock().now() - self.son_cmd).nanoseconds > 5e8:
            self.v = self.w = 0.0
        hl = self.v - self.w * self.iz / 2
        hr = self.v + self.w * self.iz / 2
        adim = self.ivme * 0.05
        self.hedef_l += max(-adim, min(adim, hl - self.hedef_l))
        self.hedef_r += max(-adim, min(adim, hr - self.hedef_r))
        if hl == 0 and abs(self.hedef_l) < adim:
            self.hedef_l = 0.0
        if hr == 0 and abs(self.hedef_r) < adim:
            self.hedef_r = 0.0
        k = self.tik_tur / (2 * math.pi * self.teker_r)     # m/s -> tik/s
        l, r = self.hedef_l * k, self.hedef_r * k
        if self.taraf_takas:
            l, r = r, l
        self.yolla(f"V {l:.1f} {r:.1f}")

    # ---------- araç -> PC ----------
    def oku(self):
        while True:
            try:
                veri, adres = self.yayin.recvfrom(256)
            except BlockingIOError:
                break
            metin = veri.decode(errors="ignore")
            if metin.startswith("ROSCAR ") and not self.esp_ip:
                self.esp_ip = metin.split()[1]
                self.get_logger().info(f"araç bulundu: {self.esp_ip}")
                self.yolla("?")
        while True:
            try:
                veri, adres = self.sok.recvfrom(512)
            except BlockingIOError:
                break
            metin = veri.decode(errors="ignore").strip()
            if metin.startswith("T,"):
                self.telemetri(metin)
            elif metin.startswith("A,"):
                self.ayarlar(metin)

    def ayarlar(self, metin):
        a = metin.split(",")[1:]
        adlar = ["sol_A", "sol_ters", "sag_ters", "sol_enk_ters", "sag_enk_ters", "imu_ters",
                 "kp", "ki", "kf", "olu", "imu_ok", "tof_ok", "gyro_sapma", "enk_takas"]
        self.get_logger().info("araç ayarları: " + ", ".join(f"{k}={v}" for k, v in zip(adlar, a)))

    def telemetri(self, metin):
        try:
            _, ms, el, er, yaw_i, gz, mm, rseq, vbat, pl, pr, imu_ok, tof_ok = metin.split(",")
            el, er, rseq = int(el), int(er), int(rseq)
            if self.taraf_takas:
                el, er, pl, pr = er, el, pr, pl
            yaw_i, gz, mm = float(yaw_i), float(gz) * self.imu_olcek, int(mm)
            imu_ok, tof_ok = imu_ok == "1", tof_ok == "1"
        except ValueError:
            return
        self.paket_say += 1
        simdi = self.get_clock().now()
        self.son = {"vbat_mV": int(vbat), "pwm": [int(pl), int(pr)], "imu": imu_ok, "tof": tof_ok,
                    "enc": [el, er], "mm": mm}
        m_tik = 2 * math.pi * self.teker_r / self.tik_tur

        if self.once is None:
            self.once = (el, er, yaw_i)
        dl, dr = (el - self.once[0]) * m_tik, (er - self.once[1]) * m_tik
        dyaw_enk = (dr - dl) / self.iz
        dyaw_imu = aci_farki(yaw_i, self.once[2]) * self.imu_olcek
        dt = 0.02
        if self.son_paket is not None:
            dt = max(1e-3, (simdi - self.son_paket).nanoseconds * 1e-9)
        self.son_paket = simdi
        self.once = (el, er, yaw_i)
        if abs(dl) > 0.05 or abs(dr) > 0.05:   # bozuk paket / enkoder sıçraması
            return

        # IMU işaret denetimi: tekerler dönerken gyro ters yöne gösteriyorsa uyar
        if imu_ok and abs(dyaw_enk) / dt > 0.8:
            self.ters_say = self.ters_say + 1 if dyaw_enk * dyaw_imu < 0 else 0
            if self.ters_say == 25:
                self.get_logger().warn(
                    "gyro ile enkoder yönü ters! Motor/enkoder yönleri doğruysa "
                    "imu_ters=1 yapın (README: kalibrasyon)")

        dyaw = dyaw_imu if (self.yaw_imu and imu_ok) else dyaw_enk
        d = (dl + dr) / 2
        orta = self.yaw + dyaw / 2
        self.x += d * math.cos(orta)
        self.y += d * math.sin(orta)
        self.yaw = aci_farki(self.yaw + dyaw, 0.0)
        damga = simdi.to_msg()
        q = (0.0, 0.0, math.sin(self.yaw / 2), math.cos(self.yaw / 2))

        t = TransformStamped()
        t.header.stamp = damga
        t.header.frame_id, t.child_frame_id = "odom", "base_footprint"
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = q
        self.tf.sendTransform(t)

        o = Odometry()
        o.header.stamp = damga
        o.header.frame_id, o.child_frame_id = "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y,
         o.pose.pose.orientation.z, o.pose.pose.orientation.w) = q
        o.twist.twist.linear.x = d / dt
        o.twist.twist.angular.z = gz if (self.yaw_imu and imu_ok) else dyaw_enk / dt
        self.odom_pub.publish(o)

        js = JointState()
        js.header.stamp = damga
        js.name = ["sol_teker_joint", "sag_teker_joint"]
        js.position = [el * 2 * math.pi / self.tik_tur, er * 2 * math.pi / self.tik_tur]
        self.js_pub.publish(js)

        if imu_ok:
            i = Imu()
            i.header.stamp = damga
            i.header.frame_id = "imu_link"
            i.orientation.z, i.orientation.w = q[2], q[3]
            i.angular_velocity.z = gz
            i.linear_acceleration_covariance[0] = -1.0
            self.imu_pub.publish(i)

        if tof_ok and rseq != self.son_rseq:
            self.son_rseq = rseq
            self.mesafe_yayinla(mm, damga)

    def mesafe_yayinla(self, mm, damga):
        if mm < 20:                           # bozuk/çok yakın okuma: hiç kullanma
            return
        r = mm / 1000.0
        if mm >= 8000 or r > self.menzil_maks:
            r = math.inf                      # hedef yok: koni boyunca boş
        s = LaserScan()
        s.header.stamp = damga
        s.header.frame_id = self.tof_cerceve
        n = max(1, self.isin_sayisi)
        if n == 1:
            s.angle_min = s.angle_max = 0.0
            s.angle_increment = 0.0
        else:
            s.angle_min, s.angle_max = -self.isin_acisi / 2, self.isin_acisi / 2
            s.angle_increment = self.isin_acisi / (n - 1)
        s.range_min, s.range_max = 0.03, self.menzil_maks
        s.ranges = [r] * n
        self.scan_pub.publish(s)
        g = Range()
        g.header = s.header
        g.radiation_type = Range.INFRARED
        g.field_of_view = 0.436
        g.min_range, g.max_range = 0.03, self.menzil_maks
        g.range = r
        self.range_pub.publish(g)

    def durum(self):
        d = dict(self.son, esp_ip=self.esp_ip, hz=self.paket_say,
                 konum=[round(self.x, 3), round(self.y, 3), round(math.degrees(self.yaw), 1)])
        self.paket_say = 0
        self.durum_pub.publish(String(data=json.dumps(d)))
        if self.esp_ip and d["hz"] == 0:
            self.sessiz += 1
            self.get_logger().warn(f"araçtan veri gelmiyor ({self.esp_ip})", throttle_duration_sec=5.0)
            if self.otomatik and self.sessiz >= 3:
                self.get_logger().info("araç yeniden aranıyor (8889 yayını)")
                self.esp_ip = ""
                self.once = None
        else:
            self.sessiz = 0


def main():
    rclpy.init()
    rclpy.spin(RoscarKopru())


if __name__ == "__main__":
    main()
