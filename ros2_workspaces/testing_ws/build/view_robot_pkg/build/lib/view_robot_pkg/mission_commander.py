import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import sys

class MissionCommander(Node):
    def __init__(self, dist1, angle_deg, dist2):
        super().__init__('mission_commander_node')
        
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # Hoca'nın Terminalden Girdiği Parametreler
        self.dist1 = dist1
        self.target_angle_deg = angle_deg
        self.dist2 = dist2
        
        self.state = 0  # 0: İlk Gidiş, 1: Dönüş, 2: İkinci Gidiş, 3: Bitiş
        
        self.start_x = None
        self.start_y = None
        self.target_yaw = None
        
        # Hız ve Tolerans Limitleri
        self.linear_speed = 0.3
        self.angular_speed = 0.4
        self.angle_tolerance = 0.05

        self.get_logger().info("OTONOM GÖREV BAŞLADI! Sensör verisi bekleniyor...")

    def euler_from_quaternion(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def odom_callback(self, msg):
        if self.state == 3:
            return

        current_x = msg.pose.pose.position.x
        current_y = msg.pose.pose.position.y
        current_yaw = self.euler_from_quaternion(msg.pose.pose.orientation)

        if self.start_x is None:
            self.start_x = current_x
            self.start_y = current_y
            return

        cmd = Twist()

        # ─── STATE 0: İLK MESAFEYİ GİT ──────────────────────────────
        if self.state == 0:
            if self.dist1 == 0.0:
                self.target_yaw = current_yaw + math.radians(self.target_angle_deg)
                self.state = 1
                return

            distance = math.sqrt((current_x - self.start_x)**2 + (current_y - self.start_y)**2)
            if distance < self.dist1:
                cmd.linear.x = self.linear_speed
                cmd.angular.z = 0.0
            else:
                self.get_logger().info(f"{self.dist1}m Hedefine Ulaşıldı. Dönüş Başlıyor.")
                cmd.linear.x = 0.0
                # Dönüş hedefini anlık açıya ekleyerek mühürle
                self.target_yaw = current_yaw + math.radians(self.target_angle_deg)
                self.state = 1

        # ─── STATE 1: BELİRTİLEN DERECE KADAR DÖN ────────────────────
        elif self.state == 1:
            if self.target_angle_deg == 0.0:
                self.start_x = current_x
                self.start_y = current_y
                self.state = 2
                return

            # Hedef ile anlık açı arasındaki farkı bul ve -pi ile pi arasına sıkıştır
            diff = self.target_yaw - current_yaw
            while diff > math.pi: diff -= 2 * math.pi
            while diff < -math.pi: diff += 2 * math.pi

            if abs(diff) < self.angle_tolerance:
                self.get_logger().info(f"{self.target_angle_deg} Derece Dönüş Tamamlandı.")
                cmd.angular.z = 0.0
                self.start_x = current_x
                self.start_y = current_y
                self.state = 2
            else:
                cmd.linear.x = 0.0
                # Açı farkı pozitifse sola, negatifse sağa dön
                cmd.angular.z = self.angular_speed if diff > 0 else -self.angular_speed

        # ─── STATE 2: DÖNÜŞ SONRASI İKİNCİ MESAFEYİ GİT ──────────────
        elif self.state == 2:
            if self.dist2 == 0.0:
                self.get_logger().info("GÖREV TAMAMLANDI. Motorlar Durduruluyor.")
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
                self.state = 3
                self.cmd_pub.publish(cmd)
                return

            distance = math.sqrt((current_x - self.start_x)**2 + (current_y - self.start_y)**2)
            if distance < self.dist2:
                cmd.linear.x = self.linear_speed
                cmd.angular.z = 0.0
            else:
                self.get_logger().info(f"Son Görev ({self.dist2}m) Tamamlandı. Motorlar Durduruluyor.")
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
                self.state = 3

        self.cmd_pub.publish(cmd)


def main(args=None):
    # Terminal UI (Hocanın göreceği ekran)
    print("\n" + "="*40)
    print(" 🚀 LUPUS ARM - OTONOM GÖREV KONSOLU ")
    print("="*40)
    try:
        dist1 = float(input("1. İleri Gidilecek Mesafe (Metre) [Örn: 0.3]: "))
        angle = float(input("2. Dönüş Açısı (Sola +, Sağa - Derece) [Örn: 90, 180]: "))
        dist2 = float(input("3. Döndükten Sonra Gidilecek Mesafe (Metre): "))
    except ValueError:
        print("\n[HATA] Geçersiz karakter girdiniz! Sistem kapatılıyor.")
        sys.exit(1)
        
    print("\n[BİLGİ] Görev ROS 2 Motoruna İletiliyor...")
    print("="*40 + "\n")

    rclpy.init(args=args)
    node = MissionCommander(dist1, angle, dist2)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist()) # Acil stop
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
