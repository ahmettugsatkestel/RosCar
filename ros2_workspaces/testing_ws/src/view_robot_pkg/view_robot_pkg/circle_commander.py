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

        # Hoca sadece yarıçapı girer
        self.target_radius = abs(radius)
        
        # PRD Kriteri: Minimum hız >= 0.2 m/s
        self.linear_speed = 0.3
        
        # Sola doğru (Pozitif) dönüş
        self.angular_speed = self.linear_speed / self.target_radius
        
        # PRD Kriteri: 2 Tam Tur (4 * Pi Radyan)
        self.target_angle_rad = 4 * math.pi
        
        self.prev_yaw = None
        self.total_yaw_traveled = 0.0
        self.is_finished = False

        # --- HATA HESAPLAMA (RMS & MAE) DEĞİŞKENLERİ ---
        self.start_x = None
        self.start_y = None
        self.center_x = None
        self.center_y = None
        
        self.error_sum_sq = 0.0
        self.error_sum_abs = 0.0
        self.sample_count = 0

    def euler_from_quaternion(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def odom_callback(self, msg):
        if self.is_finished:
            return

        current_x = msg.pose.pose.position.x
        current_y = msg.pose.pose.position.y
        current_yaw = self.euler_from_quaternion(msg.pose.pose.orientation)

        # İlk veride Başlangıç Noktasını ve İdeal Çember Merkezini belirle
        if self.prev_yaw is None:
            self.prev_yaw = current_yaw
            self.start_x = current_x
            self.start_y = current_y
            
            # Sola döneceği için ideal merkez, robotun solundadır
            self.center_x = self.start_x - (self.target_radius * math.sin(current_yaw))
            self.center_y = self.start_y + (self.target_radius * math.cos(current_yaw))
            return

        cmd = Twist()
        
        # Kümülatif dönüş açısını hesapla ve Pi sıçramalarını düzelt
        diff = current_yaw - self.prev_yaw
        while diff > math.pi: diff -= 2 * math.pi
        while diff < -math.pi: diff += 2 * math.pi

        self.total_yaw_traveled += abs(diff)
        self.prev_yaw = current_yaw

        # --- BİLİMSEL HATA ANALİZİ ---
        # Aracın ideal çember merkezine anlık uzaklığı
        dist_to_center = math.sqrt((current_x - self.center_x)**2 + (current_y - self.center_y)**2)
        # Hata = İdeal Yarıçap - Gerçek Uzaklık
        instant_error = abs(self.target_radius - dist_to_center)
        
        self.error_sum_sq += (instant_error ** 2)
        self.error_sum_abs += instant_error
        self.sample_count += 1

        # Belirlenen açıya (2 Tam Tur) henüz ulaşılmadıysa devam et
        if self.total_yaw_traveled < self.target_angle_rad:
            cmd.linear.x = self.linear_speed
            cmd.angular.z = self.angular_speed
        else:
            # Hedef açıya ulaşıldı, sistemi durdur ve raporu bas
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.is_finished = True
            
            rms_error = math.sqrt(self.error_sum_sq / self.sample_count) if self.sample_count > 0 else 0.0
            mae_error = self.error_sum_abs / self.sample_count if self.sample_count > 0 else 0.0
            
            print("\n" + "="*50)
            print(" 🏁 GÖREV A BAŞARIYLA TAMAMLANDI (2 TAM TUR) ")
            print("="*50)
            print(f"📏 Hedef Yarıçap: {self.target_radius}m")
            print(f"📊 Toplam Alınan Veri (Sample): {self.sample_count}")
            print(f"📉 MAE (Ortalama Mutlak Hata) : {mae_error:.4f} Metre")
            print(f"📉 RMS (Kök Ortalama Kare Hata): {rms_error:.4f} Metre")
            print("="*50 + "\n")
            
        self.cmd_pub.publish(cmd)

def main(args=None):
    print("\n" + "="*50)
    print(" ⭕ ROSCAR- ÇEMBER YÖRÜNGE KONSOLU (GÖREV A) ")
    print("="*50)
    try:
        radius = float(input("Çizilecek Çemberin Yarıçapını Girin (Metre) [Örn: 1.0]: "))
    except ValueError:
        print("\n[HATA] Geçersiz sayı formatı! Lütfen rakam girin.")
        sys.exit(1)
        
    print(f"\n[BİLGİ] Otonom Görev Başlatılıyor: Yarıçap = {radius}m | 2 Tam Tur Atılacak")
    print("="*50 + "\n")

    rclpy.init(args=args)
    node = CircleCommander(radius)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist()) # Acil durum durdurması
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
