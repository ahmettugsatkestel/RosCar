import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped, Quaternion
import tf2_ros
import math

class ImuOdomFusion(Node):
    def __init__(self):
        super().__init__('imu_fusion_node')
        
        # Abonelikler
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        
        # Yayıncılar
        self.fused_odom_pub = self.create_publisher(Odometry, '/odom_fused', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # Değişkenler
        self.current_v = 0.0
        self.current_yaw = 0.0
        self.imu_q = Quaternion()
        self.x = 0.0
        self.y = 0.0
        
        self.last_time = self.get_clock().now()
        self.get_logger().info("🌐 LSM6DS3 IMU + Enkoder Sensör Füzyonu Aktif!")

    def euler_from_quaternion(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def imu_callback(self, msg):
        # Yönelim (Orientation) bilgisini doğrudan IMU'dan alıyoruz
        self.imu_q = msg.orientation
        self.current_yaw = self.euler_from_quaternion(self.imu_q)

    def odom_callback(self, msg):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt <= 0.0:
            return

        # İleri hızı (Linear Velocity) Enkoderden (Gazebo diff_drive) al
        self.current_v = msg.twist.twist.linear.x

        # Kinematik Entegrasyon: Yeni X ve Y konumunu IMU açısıyla (Yaw) hesapla
        self.x += self.current_v * math.cos(self.current_yaw) * dt
        self.y += self.current_v * math.sin(self.current_yaw) * dt

        # TF Yayını (Füzyonlanmış veriyi RViz'e gönder)
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = self.imu_q # Dönüş doğrudan IMU'dan
        
        self.tf_broadcaster.sendTransform(t)

        # Otonom algoritmalar için /odom_fused yayını
        fused_odom = Odometry()
        fused_odom.header.stamp = current_time.to_msg()
        fused_odom.header.frame_id = 'odom'
        fused_odom.child_frame_id = 'base_link'
        fused_odom.pose.pose.position.x = self.x
        fused_odom.pose.pose.position.y = self.y
        fused_odom.pose.pose.orientation = self.imu_q
        self.fused_odom_pub.publish(fused_odom)

        self.last_time = current_time

def main(args=None):
    rclpy.init(args=args)
    node = ImuOdomFusion()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
