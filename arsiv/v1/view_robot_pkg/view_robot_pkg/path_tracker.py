import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

class PathTracker(Node):
    def __init__(self):
        super().__init__('path_tracker_node')
        
        # /odom başlığını dinle, biriktirip /robot_path olarak yayınla
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.path_pub = self.create_publisher(Path, '/robot_path', 10)
        
        self.path = Path()
        self.path.header.frame_id = 'odom' # Çizginin kilitleneceği dünya koordinatı

        self.get_logger().info('Yörünge Çizgi Takipçisi Başlatıldı!')

    def odom_callback(self, msg):
        # Yeni bir konum noktası oluştur
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        
        # Listeye ekle (çizgiyi uzat)
        self.path.poses.append(pose)
        self.path.header.stamp = self.get_clock().now().to_msg()
        
        # RViz için yayınla
        self.path_pub.publish(self.path)

def main(args=None):
    rclpy.init(args=args)
    node = PathTracker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
