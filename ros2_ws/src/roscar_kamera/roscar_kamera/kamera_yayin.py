"""ROS 2 düğümü: kamera kartının JPEG karelerini /kamera/image/compressed olarak yayınlar (yeniden sıkıştırmadan).

Parametreler:
  kaynak    'seri' (USB kablosu, kamera_seri.ino) ya da 'http' (Wi-Fi, CameraWebServer)
  port      seri port (varsayılan /dev/ttyACM0 = kartın doğal USB portu)
  baud      2000000 (doğal USB portunda önemsiz)
  url       http://<kamera IP>:81/stream; "oto" = adresi /kamera/url konusundan al (ana kart / roscar_kopru
            yayınlar; kamera IP'si değişirse yeniden bağlanır)
  frame_id  kamera_link
Koparsa 1 s arayla yeniden bağlanır. Kamera ayar satırları (KAMERA ...) günlüğe yazılır.
"""
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from roscar_kamera.kaynak import seri_kareler, mjpeg_kareler


class KameraYayin(Node):
    def __init__(self):
        super().__init__("kamera_yayin")
        self.kaynak = self.declare_parameter("kaynak", "seri").value
        self.port = self.declare_parameter("port", "/dev/ttyACM0").value
        self.baud = int(self.declare_parameter("baud", 2000000).value)
        self.url = self.declare_parameter("url", "http://192.168.4.2:81/stream").value
        self.frame_id = self.declare_parameter("frame_id", "kamera_link").value
        self.yayin = self.create_publisher(CompressedImage, "kamera/image/compressed", qos_profile_sensor_data)
        self.oto = self.kaynak == "http" and self.url in ("", "oto")
        if self.oto:
            self.url = ""
            self.create_subscription(String, "kamera/url", self.url_geldi, 10)
        self.calis = True
        self.say, self.t0 = 0, time.time()
        self.create_timer(5.0, self.hiz_yaz)
        threading.Thread(target=self.okuyucu, daemon=True).start()
        nereden = self.port if self.kaynak == "seri" else self.url
        self.get_logger().info(f"kaynak={self.kaynak} {nereden} -> /kamera/image/compressed")

    def url_geldi(self, m):
        if m.data and m.data != self.url:
            self.get_logger().info(f"kamera adresi: {m.data}")
            self.url = m.data

    def okuyucu(self):
        while self.calis and rclpy.ok():
            if self.oto and not self.url:
                self.get_logger().info("kamera adresi bekleniyor (/kamera/url)", throttle_duration_sec=10.0)
                time.sleep(0.5)
                continue
            try:
                if self.kaynak == "seri":
                    akis = seri_kareler(self.port, self.baud, lambda: self.calis,
                                        metin=lambda l: self.get_logger().info(l))
                elif self.kaynak == "http":
                    url = self.url
                    akis = mjpeg_kareler(url, lambda: self.calis and self.url == url)
                else:
                    self.get_logger().error(f"bilinmeyen kaynak '{self.kaynak}' (seri | http)")
                    return
                for jpg in akis:
                    m = CompressedImage()
                    m.header.stamp = self.get_clock().now().to_msg()
                    m.header.frame_id = self.frame_id
                    m.format = "jpeg"
                    m.data = jpg
                    self.yayin.publish(m)
                    self.say += 1
            except Exception as e:   # port yok, kablo çıktı, Wi-Fi koptu: yeniden dene
                self.get_logger().warn(f"bağlantı yok ({e.__class__.__name__}: {e}), 1 s sonra yeniden", throttle_duration_sec=10.0)
            time.sleep(1.0)

    def hiz_yaz(self):
        t = time.time()
        self.get_logger().info(f"{self.say / (t - self.t0):.1f} kare/s")
        self.say, self.t0 = 0, t


def main():
    rclpy.init()
    n = KameraYayin()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.calis = False
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
