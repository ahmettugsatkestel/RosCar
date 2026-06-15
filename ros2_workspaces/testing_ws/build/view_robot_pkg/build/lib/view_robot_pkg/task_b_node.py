import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math

class TaskBController(Node):
    def __init__(self):
        super().__init__('task_b_controller')
        
        # ─── YAYINCI VE ABONE ────────────────────────────────────────
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # ─── DURUM MAKİNESİ (STATE MACHINE) ──────────────────────────
        self.state = 0  # 0: İleri Git, 1: Dön, 2: Başlangıca Dön, 3: Bitir
        
        # ─── KİNEMATİK REFERANSLAR ───────────────────────────────────
        self.start_x = None
        self.start_y = None
        self.start_yaw = None
        
        self.target_distance = 5.0      # Metre (Hocanın PRD kriteri)
        self.target_angle = math.pi     # 180 Derece (Radyan cinsinden)
        
        self.linear_speed = 0.3         # m/s
        self.angular_speed = 0.4        # rad/s
        self.angle_tolerance = 0.05     # Radyan hata payı

        self.get_logger().info("GÖREV B OTONOM SİSTEMİ BAŞLATILDI: 5m İleri -> 180° Dön -> 5m Geri")

    def euler_from_quaternion(self, q):
        # Quaternion'dan Z ekseni dönüş açısını (Yaw) elde etme
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def odom_callback(self, msg):
        if self.state == 3:
            return # Görev bittiyse işlem yapma

        # Anlık konum ve yönelim verilerini çek
        current_x = msg.pose.pose.position.x
        current_y = msg.pose.pose.position.y
        current_yaw = self.euler_from_quaternion(msg.pose.pose.orientation)

        # İlk veri geldiğinde başlangıç noktasını mühürle
        if self.start_x is None:
            self.start_x = current_x
            self.start_y = current_y
            self.start_yaw = current_yaw
            return

        cmd = Twist()

        # ─── STATE 0: 5 METRE İLERİ GİT ──────────────────────────────
        if self.state == 0:
            distance = math.sqrt((current_x - self.start_x)**2 + (current_y - self.start_y)**2)
            if distance < self.target_distance:
                cmd.linear.x = self.linear_speed
                cmd.angular.z = 0.0
            else:
                self.get_logger().info("Hedefe Ulaşıldı (5m). 180 Derece Dönüş Manevrası Başlıyor.")
                cmd.linear.x = 0.0
                self.start_yaw = current_yaw # Dönüş için yeni referans
                self.state = 1

        # ─── STATE 1: 180 DERECE (PI RADYAN) DÖN ─────────────────────
        elif self.state == 1:
            # -PI ile PI arasındaki açı farkını normalize et
            diff = math.atan2(math.sin(current_yaw - self.start_yaw), math.cos(current_yaw - self.start_yaw))
            if abs(diff) < (self.target_angle - self.angle_tolerance):
                cmd.linear.x = 0.0
                cmd.angular.z = self.angular_speed
            else:
                self.get_logger().info("180 Derece Dönüş Tamamlandı. Başlangıç Noktasına Dönülüyor.")
                cmd.angular.z = 0.0
                self.start_x = current_x # Geri dönüş için yeni X referansı
                self.start_y = current_y # Geri dönüş için yeni Y referansı
                self.state = 2

        # ─── STATE 2: 5 METRE GERİ (BAŞLANGICA) GİT ──────────────────
        elif self.state == 2:
            distance = math.sqrt((current_x - self.start_x)**2 + (current_y - self.start_y)**2)
            if distance < self.target_distance:
                # Robot 180 derece döndüğü için fiziksel olarak "İleri" gitmesi onu başlangıca götürür.
                cmd.linear.x = self.linear_speed 
                cmd.angular.z = 0.0
            else:
                self.get_logger().info("GÖREV B TAMAMLANDI! Robot başlangıç noktasına ulaştı ve durduruluyor.")
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
                self.state = 3

        # Hesaplanmış komutu motora bas
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = TaskBController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Acil durumda veya kapatılırken motorları güvenlice durdur
        stop_cmd = Twist()
        node.cmd_pub.publish(stop_cmd)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
