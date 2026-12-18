"""Gerçek RosCar v2 ile WiFi (UDP) köprüsü.

Araçtaki firmware (firmware/roscar_wifi) ile konuşur ve simülasyondaki konuları üretir,
böylece haritalama ve keşif düğümleri gerçek araçta da aynen çalışır.

Giriş:  /cmd_vel (geometry_msgs/Twist)
        /roscar/komut (std_msgs/String): firmware'e ham komut, örn. "?" ya da "C 1 0 0 0 0 0"
Çıkış:  /odom + tf odom->base_footprint, /joint_states, /imu,
        (EKF kipinde: odom_konu:=odom_teker, tf_yayinla:=false, yaw_imu:=false; /odom ve TF'yi
         robot_localization üretir, bkz. config/ekf.yaml)
        /vl53l0x/scan (LaserScan, VL53L0X'in tek mesafesi birkaç ışınlık dar koni olarak),
        /vl53l0x/range (Range), /roscar/durum (String, saniyede bir)
        Yan VL53L0X'ler takılıysa (firmware 2026-12-18+): /vl53l0x_sol/scan|range, /vl53l0x_sag/scan|range
        Kamera kartı J4'e takılı ve ağa katıldıysa: /kamera/url (String, görüntü adresi)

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
        # Varsayılanlar 2026-12-15 kalibrasyonundan (belgeler/KALIBRASYON.md)
        self.tik_tur = p("tik_tur", 858.9).value        # teker bir turda enkoder tiki (ölçüldü)
        self.teker_r = p("teker_r", 0.01625).value      # teker yarıçapı (Ø32,5 mm)
        self.iz = p("iz", 0.0851).value                 # etkin iz genişliği (m), dönüş kaymasıyla
        self.maks_v = p("maks_v", 0.25).value
        self.maks_w = p("maks_w", 3.0).value
        self.ivme = p("ivme", 0.6).value                # m/s² (teker başına)
        self.yaw_imu = p("yaw_imu", True).value         # yaw IMU'dan (false: enkoderden)
        # Gyro ölçek ve işaret düzeltmesi: gerçek açı / IMU'nun ölçtüğü açı (1.0 = düzeltme yok).
        # Yaw artışı ve açısal hız (gz) bununla çarpılır. Bu araçta gyro Z ters ve %2,2 eksik
        # ölçüyor (elle 5 tur: IMU −1760,9°) -> −1.022.
        self.imu_olcek = p("imu_olcek", -1.022).value
        # EKF (robot_localization) ile kullanım: odometri başka konuya, TF'yi EKF yayınlar.
        self.odom_konu = p("odom_konu", "odom").value
        self.tf_yayinla = p("tf_yayinla", True).value
        # Ölçüm varyansları (EKF ağırlıkları için): teker ileri hızı, teker açısal hızı
        # (dönüşte kayma var: büyük), gyro açısal hızı (durağan gürültü σ≈0,002 rad/s).
        self.kov_vx = p("kov_vx", 1e-4).value
        self.kov_wz_teker = p("kov_wz_teker", 0.02).value
        self.kov_wz_imu = p("kov_wz_imu", 2e-5).value
        self.kov_yaw_imu = p("kov_yaw_imu", 1e-4).value  # /imu yönü (araçta tümlenmiş gyro)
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

        self.odom_pub = self.create_publisher(Odometry, self.odom_konu, 10)
        self.js_pub = self.create_publisher(JointState, "joint_states", 10)
        self.imu_pub = self.create_publisher(Imu, "imu", 10)
        self.scan_pub = self.create_publisher(LaserScan, "vl53l0x/scan", 10)
        self.range_pub = self.create_publisher(Range, "vl53l0x/range", 10)
        self.yan_pub = {
            ad: (self.create_publisher(LaserScan, f"vl53l0x_{ad}/scan", 10),
                 self.create_publisher(Range, f"vl53l0x_{ad}/range", 10))
            for ad in ("sol", "sag")}
        self.son_yan_seq = {"sol": None, "sag": None}
        self.kamera_pub = self.create_publisher(String, "kamera/url", 10)
        self.kamera_url = ""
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
        self.son_ms = None                              # firmware zaman damgası (ms)
        self.imu_yaw = 0.0                              # IMU'dan tümlenmiş yaw (ZUPT'lu)
        self.durgun_say = 0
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
            elif metin.startswith("U,"):
                url = metin[2:]
                if url != self.kamera_url:
                    self.get_logger().info(f"kamera görüntüsü: {url}")
                self.kamera_url = url
                self.kamera_pub.publish(String(data=url))

    def ayarlar(self, metin):
        a = metin.split(",")[1:]
        adlar = ["sol_A", "sol_ters", "sag_ters", "sol_enk_ters", "sag_enk_ters", "imu_ters",
                 "kp", "ki", "kf", "olu", "imu_ok", "tof_ok", "gyro_sapma", "enk_takas"]
        self.get_logger().info("araç ayarları: " + ", ".join(f"{k}={v}" for k, v in zip(adlar, a)))

    def telemetri(self, metin):
        try:
            alan = metin.split(",")
            _, ms, el, er, yaw_i, gz, mm, rseq, vbat, pl, pr, imu_ok, tof_ok = alan[:13]
            yan = {}                                     # yeni firmware: sol/sağ VL53L0X
            if len(alan) >= 19:
                yan = {"sol": (int(alan[13]), int(alan[14]), alan[17] == "1"),
                       "sag": (int(alan[15]), int(alan[16]), alan[18] == "1")}
            ms, el, er, rseq = int(ms), int(el), int(er), int(rseq)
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
        for ad, (ymm, _, var) in yan.items():
            self.son[f"mm_{ad}"] = ymm if var else None
        if self.kamera_url:
            self.son["kamera"] = self.kamera_url
        m_tik = 2 * math.pi * self.teker_r / self.tik_tur

        if self.once is None:
            self.once = (el, er, yaw_i)
        dl, dr = (el - self.once[0]) * m_tik, (er - self.once[1]) * m_tik
        dyaw_enk = (dr - dl) / self.iz
        dyaw_imu = aci_farki(yaw_i, self.once[2]) * self.imu_olcek
        # dt firmware saatinden: WiFi paketleri yığılarak gelse de hız doğru kalır
        dt = 0.02
        if self.son_ms is not None and 0 < ms - self.son_ms < 500:
            dt = (ms - self.son_ms) * 1e-3
        elif self.son_paket is not None:
            dt = max(1e-3, (simdi - self.son_paket).nanoseconds * 1e-9)
        self.son_ms = ms
        self.son_paket = simdi
        teker_durgun = (el, er) == self.once[:2]
        self.once = (el, er, yaw_i)

        # Durağanlık (ZUPT): tekerler kıpırdamıyor ve hareket komutu yoksa gyro'nun kalan
        # sapması yaw'a eklenmez (dururken yön kaymasın).
        ham_yeni = self.son_ham is not None and (simdi - self.son_ham).nanoseconds < 5e8
        komut_yok = self.v == 0.0 and self.w == 0.0 and not ham_yeni
        self.durgun_say = self.durgun_say + 1 if (teker_durgun and komut_yok) else 0
        durgun = self.durgun_say >= 10                  # ~0,2 s
        if durgun:
            dyaw_imu, gz = 0.0, 0.0
        # IMU yaw'ı firmware'in 208 Hz tümlevinden (WiFi gecikmesinden etkilenmez)
        if imu_ok:
            self.imu_yaw = aci_farki(self.imu_yaw + dyaw_imu, 0.0)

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

        if self.tf_yayinla:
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
        kp = o.pose.covariance                 # 6x6 (x y z rx ry rz), satır düzeni
        kp[0] = kp[7] = 1e-3
        kp[14] = kp[21] = kp[28] = 1e6
        kp[35] = 1e-2
        kt = o.twist.covariance
        kt[0] = self.kov_vx
        kt[7] = 1e-6                           # yana hız: diferansiyel sürüşte 0
        kt[14] = kt[21] = kt[28] = 1e6
        kt[35] = self.kov_wz_imu if (self.yaw_imu and imu_ok) else self.kov_wz_teker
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
            i.orientation.z, i.orientation.w = math.sin(self.imu_yaw / 2), math.cos(self.imu_yaw / 2)
            i.angular_velocity.z = gz
            i.orientation_covariance[0] = i.orientation_covariance[4] = 1e6
            i.orientation_covariance[8] = self.kov_yaw_imu
            i.angular_velocity_covariance[0] = i.angular_velocity_covariance[4] = 1e6
            i.angular_velocity_covariance[8] = self.kov_wz_imu
            i.linear_acceleration_covariance[0] = -1.0
            self.imu_pub.publish(i)

        if tof_ok and rseq != self.son_rseq:
            self.son_rseq = rseq
            self.mesafe_yayinla(mm, damga)
        for ad, (ymm, yseq, var) in yan.items():
            if var and yseq != self.son_yan_seq[ad]:
                self.son_yan_seq[ad] = yseq
                self.mesafe_yayinla(ymm, damga, f"tof_{ad}_link", *self.yan_pub[ad])

    def mesafe_yayinla(self, mm, damga, cerceve=None, scan_pub=None, range_pub=None):
        if mm < 20:                           # bozuk/çok yakın okuma: hiç kullanma
            return
        r = mm / 1000.0
        if mm >= 8000 or r > self.menzil_maks:
            r = math.inf                      # hedef yok: koni boyunca boş
        s = LaserScan()
        s.header.stamp = damga
        s.header.frame_id = cerceve or self.tof_cerceve
        n = max(1, self.isin_sayisi)
        if n == 1:
            s.angle_min = s.angle_max = 0.0
            s.angle_increment = 0.0
        else:
            s.angle_min, s.angle_max = -self.isin_acisi / 2, self.isin_acisi / 2
            s.angle_increment = self.isin_acisi / (n - 1)
        s.range_min, s.range_max = 0.03, self.menzil_maks
        s.ranges = [r] * n
        (scan_pub or self.scan_pub).publish(s)
        g = Range()
        g.header = s.header
        g.radiation_type = Range.INFRARED
        g.field_of_view = 0.436
        g.min_range, g.max_range = 0.03, self.menzil_maks
        g.range = r
        (range_pub or self.range_pub).publish(g)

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
