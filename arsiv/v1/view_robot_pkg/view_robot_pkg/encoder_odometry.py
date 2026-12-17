import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
import tf2_ros
import math

class EncoderOdometry(Node):
    def __init__(self):
        super().__init__('encoder_odometry_node')

        self.R = 0.02
        self.L = 0.07
        self.PPR = 330

        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.current_left_ticks = 0
        self.current_right_ticks = 0
        self.last_left_ticks = 0
        self.last_right_ticks = 0

        self.last_time = self.get_clock().now()

        self.sub_left = self.create_subscription(Int32, '/wheel/enc_left', self.left_callback, 10)
        self.sub_right = self.create_subscription(Int32, '/wheel/enc_right', self.right_callback, 10)

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.timer = self.create_timer(0.05, self.update_odometry)

        self.get_logger().info('Timer Tabanlı Odometri Düğümü (20Hz) Başarı ile Başlatıldı!')

    def left_callback(self, msg):
        self.current_left_ticks = msg.data

    def right_callback(self, msg):
        self.current_right_ticks = msg.data

    def update_odometry(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt <= 0.0:
            return

        delta_left = self.current_left_ticks - self.last_left_ticks
        delta_right = self.current_right_ticks - self.last_right_ticks

        self.last_left_ticks = self.current_left_ticks
        self.last_right_ticks = self.current_right_ticks

        d_left = (2 * math.pi * self.R * delta_left) / self.PPR
        d_right = (2 * math.pi * self.R * delta_right) / self.PPR 

        d_center = (d_right + d_left) / 2.0
        d_theta = (d_right - d_left) / self.L

        self.x += d_center * math.cos(self.th)
        self.y += d_center * math.sin(self.th)
        self.th += d_theta

        q = self.euler_to_quaternion(0, 0, self.th)

        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = q
        
        odom.twist.twist.linear.x = d_center / dt
        odom.twist.twist.angular.z = d_theta / dt

        self.odom_pub.publish(odom)
        self.last_time = current_time

    def euler_to_quaternion(self, roll, pitch, yaw):
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return Quaternion(x=qx, y=qy, z=qz, w=qw)

def main(args=None):
    rclpy.init(args=args)
    node = EncoderOdometry()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
