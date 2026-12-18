"""Kameradaki NanoDet tespitinden (roscar_kamera) aranan nesneyi haritaya koyar: gerçek araçta bardak arama.

roscar_kamera/nesne_tani her karede /kamera/tespitler (vision_msgs/Detection2DArray, class_id Türkçe ad) yayınlar.
Bu düğüm aranan türü (ör. "bardak") son `pencere_s` saniyede en az `en_az` karede görürse:
  - yönü kutunun yatay konumundan (kamera görüş açısı `gorus_derece`),
  - uzaklığı: nesne öndeyse (±`on_derece`) ön VL53L0X'ten, değilse kutunun yüksekliğinden
    (derinlik = f * `nesne_boy_m` / piksel yüksekliği) bulur,
  - tf ile map'teki yerini hesaplar ve BİR KEZ yayınlar:
      /nesne_bulundu  geometry_msgs/PointStamped (map)  -> kesif düğümü durur
      /kesif_aktif    std_msgs/Bool false               -> don_kesfet (serbest alan) durur
      /nesne_isaret   visualization_msgs/Marker         -> RViz'de yeşil silindir
Bir kez bulunca susar; `tekrar:=true` verilirse her bulunuşta yeniden yayınlar.
"""
import math
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Range
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker
from vision_msgs.msg import Detection2DArray


class NesneKonum(Node):
    def __init__(self):
        super().__init__("nesne_konum")
        p = self.declare_parameter
        self.aranan = {a.strip() for a in str(p("aranan", "bardak").value).split(",") if a.strip()}
        self.esik = float(p("esik", 0.35).value)
        self.en_az = int(p("en_az", 3).value)
        self.pencere = float(p("pencere_s", 3.0).value)
        self.genislik = float(p("genislik", 320).value)         # kamera görüntüsü, piksel
        self.gorus = math.radians(float(p("gorus_derece", 66.0).value))
        self.nesne_boy = float(p("nesne_boy_m", 0.10).value)    # bardak yüksekliği
        self.on_aci = math.radians(float(p("on_derece", 8.0).value))
        self.menzil_maks = float(p("menzil_maks", 1.2).value)
        self.cerceve = str(p("kamera_cerceve", "kamera_link").value)
        self.tekrar = bool(p("tekrar", False).value)
        self.f = (self.genislik / 2) / math.tan(self.gorus / 2)

        self.gorulen = []                  # monotonic zamanlar
        self.bulundu = False
        self.on_mesafe = (math.inf, 0.0)   # (m, zaman)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        # kesif TRANSIENT_LOCAL ile dinler (sekil_bul ile aynı): sonradan açılan da görsün
        self.pub = self.create_publisher(
            PointStamped, "nesne_bulundu", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.kesif_pub = self.create_publisher(Bool, "kesif_aktif", 10)
        self.isaret = self.create_publisher(Marker, "nesne_isaret", 10)
        self.create_subscription(Detection2DArray, "kamera/tespitler", self.tespit, 10)
        self.create_subscription(Range, "vl53l0x/range", self.on, qos_profile_sensor_data)
        self.get_logger().info(f"aranan: {', '.join(sorted(self.aranan))} (en az {self.en_az} kare / {self.pencere:.0f} s)")

    def on(self, r: Range):
        self.on_mesafe = (r.range, time.monotonic())

    def tespit(self, m: Detection2DArray):
        if self.bulundu and not self.tekrar:
            return
        en_iyi = None
        for d in m.detections:
            for h in d.results:
                if h.hypothesis.class_id in self.aranan and h.hypothesis.score >= self.esik:
                    if en_iyi is None or h.hypothesis.score > en_iyi[1]:
                        en_iyi = (d, h.hypothesis.score, h.hypothesis.class_id)
        simdi = time.monotonic()
        self.gorulen = [t for t in self.gorulen if simdi - t < self.pencere]
        if en_iyi is None:
            return
        self.gorulen.append(simdi)
        if len(self.gorulen) < self.en_az:
            return
        d, skor, ad = en_iyi
        cx = d.bbox.center.position.x
        aci = math.atan2(-(cx - self.genislik / 2), self.f)       # sola pozitif (ROS)
        mesafe, kaynak = None, ""
        tof, tof_t = self.on_mesafe
        if abs(aci) < self.on_aci and simdi - tof_t < 0.5 and math.isfinite(tof) and tof < self.menzil_maks:
            mesafe, kaynak = tof + 0.01, "VL53L0X"                # bardağın merkezine yaklaşık 1 cm
        elif d.bbox.size_y > 4:
            mesafe, kaynak = self.f * self.nesne_boy / d.bbox.size_y, "kutu boyu"
        if mesafe is None:
            return
        mesafe = min(mesafe, 2.0)
        try:
            tr = self.tf.lookup_transform("map", self.cerceve, Time(), timeout=Duration(seconds=0.2))
        except Exception as e:   # tf henüz yok
            self.get_logger().warn(f"map -> {self.cerceve} yok: {e}", throttle_duration_sec=5.0)
            return
        q = tr.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x = tr.transform.translation.x + mesafe * math.cos(yaw + aci)
        y = tr.transform.translation.y + mesafe * math.sin(yaw + aci)

        n = PointStamped()
        n.header.frame_id = "map"
        n.header.stamp = self.get_clock().now().to_msg()
        n.point.x, n.point.y = x, y
        self.pub.publish(n)
        self.kesif_pub.publish(Bool(data=False))
        k = Marker()
        k.header = n.header
        k.ns, k.id, k.type, k.action = "nesne", 0, Marker.CYLINDER, Marker.ADD
        k.pose.position.x, k.pose.position.y, k.pose.position.z = x, y, self.nesne_boy / 2
        k.pose.orientation.w = 1.0
        k.scale.x = k.scale.y = 0.07
        k.scale.z = self.nesne_boy
        k.color.g, k.color.a = 0.9, 0.9
        self.isaret.publish(k)
        self.bulundu = True
        self.gorulen.clear()
        self.get_logger().info(
            f"{ad.upper()} BULUNDU (%{skor * 100:.0f}): haritada ({x:.2f}, {y:.2f}) m, "
            f"{mesafe:.2f} m uzakta ({kaynak}), {math.degrees(aci):+.0f}°")


def main():
    rclpy.init()
    n = NesneKonum()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
