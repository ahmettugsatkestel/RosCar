"""Labirent duvarlarını RViz'de göstermek için MarkerArray yayınlar (frame: map).

Duvarlar labirent_uret.py'nin yazdığı .json'dan okunur; Gazebo dünyasıyla aynı kaynak.
Ayrıca robotun gittiği yolu /iz (nav_msgs/Path, frame odom) olarak yayınlar.
"""
import json

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray


class LabirentRviz(Node):
    def __init__(self):
        super().__init__("labirent_rviz")
        dosya = self.declare_parameter("labirent_json", "").value
        with open(dosya) as f:
            self.lab = json.load(f)
        kalici = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, "labirent", kalici)
        self.iz_pub = self.create_publisher(Path, "iz", 10)
        self.iz = Path()
        self.iz.header.frame_id = "odom"
        self.create_subscription(Odometry, "odom", self.odom_geldi, 10)
        self.yayinla()
        self.create_timer(2.0, self.yayinla)

    def yayinla(self):
        dizi = MarkerArray()
        h = float(self.lab["yukseklik"])
        for k, (x, y, sx, sy) in enumerate(self.lab["duvarlar"]):
            m = Marker()
            m.header.frame_id = "map"
            m.ns, m.id, m.type, m.action = "duvar", k, Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), h / 2
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(h)
            m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.9, 0.85, 0.25
            dizi.markers.append(m)
        hx, hy = self.lab["hedef"]
        m = Marker()
        m.header.frame_id = "map"
        m.ns, m.id, m.type, m.action = "hedef", 0, Marker.CYLINDER, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(hx), float(hy), 0.001
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = float(self.lab["adim"]) * 0.6
        m.scale.z = 0.002
        m.color.g, m.color.r, m.color.b, m.color.a = 0.8, 0.2, 0.3, 0.8
        dizi.markers.append(m)
        self.pub.publish(dizi)

    def odom_geldi(self, o: Odometry):
        if self.iz.poses:
            s = self.iz.poses[-1].pose.position
            p = o.pose.pose.position
            if (s.x - p.x) ** 2 + (s.y - p.y) ** 2 < 0.005 ** 2:
                return
        ps = PoseStamped()
        ps.header = o.header
        ps.pose = o.pose.pose
        self.iz.poses.append(ps)
        self.iz.header.stamp = o.header.stamp
        self.iz_pub.publish(self.iz)


def main():
    rclpy.init()
    rclpy.spin(LabirentRviz())


if __name__ == "__main__":
    main()
