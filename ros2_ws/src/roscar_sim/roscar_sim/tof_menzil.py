"""VL53L0X ışın demetini (LaserScan) tek bir mesafeye (sensor_msgs/Range) çevirir.

Gerçek VL53L0X görüş alanındaki en yakın yüzeyi verir; burada da geçerli ışınların en küçüğü alınır.
Giriş:  <ad>/scan  (sensor_msgs/LaserScan)
Çıkış:  <ad>/range (sensor_msgs/Range); <ad> parametresi: vl53l0x (ön), vl53l0x_sol, vl53l0x_sag
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class TofMenzil(Node):
    def __init__(self):
        super().__init__("tof_menzil")
        ad = self.declare_parameter("ad", "vl53l0x").value
        self.pub = self.create_publisher(Range, f"{ad}/range", 10)
        self.create_subscription(LaserScan, f"{ad}/scan", self.geldi, qos_profile_sensor_data)

    def geldi(self, s: LaserScan):
        gecerli = [r for r in s.ranges if math.isfinite(r) and s.range_min <= r <= s.range_max]
        m = Range()
        m.header = s.header
        m.radiation_type = Range.INFRARED
        m.field_of_view = (s.angle_max - s.angle_min) if s.angle_max > s.angle_min else 0.436
        m.min_range = s.range_min
        m.max_range = s.range_max
        m.range = min(gecerli) if gecerli else math.inf
        self.pub.publish(m)


def main():
    rclpy.init()
    rclpy.spin(TofMenzil())


if __name__ == "__main__":
    main()
