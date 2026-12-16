"""Robotun /odom mesajını odom -> base_link TF'sine çevirir.

Robot TF'yi kendisi yayınlamıyor: tf2_msgs her micro-ROS derlemesinde bulunmayabiliyor, /odom ise
nav_msgs ile hep var. Zaman damgası robottan gelir (ajanla eşitlenmiş saat), slam_toolbox taramayı
o anın TF'siyle eşler.
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTf(Node):
    def __init__(self):
        super().__init__("odom_tf")
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, "odom", self.geldi, 50)

    def geldi(self, m: Odometry):
        t = TransformStamped()
        t.header = m.header
        t.child_frame_id = m.child_frame_id or "base_link"
        p = m.pose.pose.position
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = m.pose.pose.orientation
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    dugum = OdomTf()
    try:
        rclpy.spin(dugum)
    except KeyboardInterrupt:
        pass
    finally:
        dugum.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
