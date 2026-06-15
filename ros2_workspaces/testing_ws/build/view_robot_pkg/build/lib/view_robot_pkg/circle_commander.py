import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import sys

class CircleCommander(Node):
    def __init__(self, radius):
        super().__init__('circle_commander_node')
        
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # Hoca'nın Girdiği Yarıçap (Metre)
        self.target_radius = radius
        
        # Hız Optimizasyonu (v = w * r)
        self.linear_speed = 0.3  # İleri gitme hızı (Sabit 0.3 m/s)
        self.angular_speed = self.linear_speed / self.target_radius # Otonom hesaplanan dönüş hızı
        
        # Konum ve Açı Takibi (Odometri)
        self.prev_yaw = None
        self.total_yaw_traveled = 0.0
        self.is_finished = False

        self.get_logger().info(f"OTONOM ÇEMBER BAŞLADI: Yarıçap = {self.target_radius}m, Dönüş Hızı = {self.angular_speed:.2f} rad/s")

    def euler_from_quaternion(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def odom_callback(self, msg):
        if self.is_finished:
            return

        current_yaw = self.euler_from_quaternion(msg.pose.pose.orientation)

        if self.prev_yaw is None:
            self.prev_yaw = current_yaw
            return

        cmd = Twist()

        # Robotun döndüğü toplam açıyı (Kümülatif Yaw) hesapla
        diff = current_yaw - self.prev_yaw
        
        # -Pi / +Pi sıçramalarını (wrap-around) düzelt
        while diff > math.pi: diff -= 2 * math.pi
        while diff < -math.pi: diff += 2 * math.pi

        self.total_yaw_traveled += abs(diff)
        self.prev_yaw = current_yaw

        # Hedef tam bir tur (360 derece = 2 * Pi Radyan) dönmek
        if self.total_yaw_traveled < (2 * math.pi):
            cmd.linear.x = self.linear_speed
            cmd.angular.z = self.angular_speed
        else:
            self.get_logger().info("360 Derece Çember Yörüngesi Tamamlandı. Motorlar Durduruluyor.")
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.is_finished = True
            
        self.cmd_pub.publish(cmd)

def main(args=None):
    print("\n" + "="*45)
    print(" ⭕ OTONOM ÇEMBER YÖRÜNGE KONSOLU (GÖREV A) ")
    print("="*45)
    try:
        # Hoca çap söylerse yarısını al (yarıçap)
        cap = float(input("Çizilecek Çemberin Çapını Girin (Metre) [Örn: 1.0]: "))
        radius = cap / 2.0
    except ValueError:
        print("\n[HATA] Sayısal bir değer girmediniz!")
        sys.exit(1)
        
    print(f"\n[BİLGİ] Yarıçap ({radius}m) Olarak Ayarlandı. Hedefe Gidiliyor...")
    print("="*45 + "\n")

    rclpy.init(args=args)
    node = CircleCommander(radius)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist()) # E-Stop
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
