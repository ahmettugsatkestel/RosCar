import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32
import time
import math
import threading
import sys

# Terminal çıktısının anında ekrana düşmesi için (Buffering iptali)
sys.stdout.reconfigure(line_buffering=True)

class MemoryCommander(Node):
    def __init__(self):
        super().__init__('memory_commander')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Int32, '/wheel/enc_left', self.enc_callback, 10)
        
        self.current_enc_l = 0
        self.memory_stack = [] 
        
        # --- 1. İLERİ/GERİ KALİBRASYONU (KAPALI ÇEVRİM) ---
        self.TICKS_PER_METER = 6909.0 
        
        # --- 2. DÖNÜŞ KALİBRASYONU (KAPALI ÇEVRİM) ---
        self.TICKS_PER_DEGREE = 25.0 
        
        # --- GÜÇ VE TORK YÖNETİMİ ---
        self.v_speed = 0.2  
        # KRİTİK GÜNCELLEME: Batarya BMS devresinin akım kesmesini (Cut-off) engellemek 
        # ve motor sürücüyü korumak için dönüş gücü %35 (PWM ~89) seviyesine limitlendi.
        self.w_speed = 0.35 
        
        print("✅ Lupus_arm Otonom Şasesi Hazır (%100 Kapalı Çevrim & Güvenli Akım Limiti)")

    def enc_callback(self, msg):
        self.current_enc_l = msg.data

    def publish_vel(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def execute_kinematics(self, cmd_type, value, is_returning=False):
        if cmd_type == 'FORWARD':
            target_ticks = abs(value) * self.TICKS_PER_METER
            start_ticks = self.current_enc_l
            v_cmd = self.v_speed if value > 0 else -self.v_speed
            
            prefix = "⏪ EVE DÖNÜŞ:" if is_returning else "⏩ İLERLİYOR:"
            print(f"[{prefix}] {value} metre hedeflendi. (Hedef Tick: {target_ticks:.0f})")
            
            self.publish_vel(v_cmd, 0.0)
            
            while abs(self.current_enc_l - start_ticks) < target_ticks:
                time.sleep(0.01) 
            
            self.publish_vel(0.0, 0.0)
            print(f"✅ Hedefe ulaşıldı. (Okunan Tick Farkı: {abs(self.current_enc_l - start_ticks):.0f})")
            
            if not is_returning:
                self.memory_stack.append(('FORWARD', value))

        elif cmd_type == 'TURN':
            target_ticks = abs(value) * self.TICKS_PER_DEGREE
            start_ticks = self.current_enc_l
            
            w_cmd = self.w_speed if value > 0 else -self.w_speed
            
            prefix = "⏪ EVE DÖNÜŞ:" if is_returning else "🔄 DÖNÜYOR:"
            print(f"[{prefix}] {value} derece hedeflendi. (Hedef Tick: {target_ticks:.0f})")
            
            self.publish_vel(0.0, w_cmd)
            
            while abs(self.current_enc_l - start_ticks) < target_ticks:
                time.sleep(0.01) 
                
            self.publish_vel(0.0, 0.0)
            print(f"✅ Dönüş tamamlandı. (Okunan Tick Farkı: {abs(self.current_enc_l - start_ticks):.0f})")
            
            if not is_returning:
                self.memory_stack.append(('TURN', value))

    def go_home(self):
        if not self.memory_stack:
            print("❌ Hafıza boş! Önce robota bir yol çizmelisiniz.")
            return
            
        print("\n" + "!"*40)
        print(" 🏠 HAFIZA ÇAĞRILIYOR: BAŞLANGIÇA DÖNÜLÜYOR! ")
        print("!"*40)
        
        for cmd_type, value in reversed(self.memory_stack):
            if cmd_type == 'FORWARD':
                self.execute_kinematics('FORWARD', -value, is_returning=True)
            elif cmd_type == 'TURN':
                self.execute_kinematics('TURN', -value, is_returning=True)
            time.sleep(0.5) 
            
        self.memory_stack.clear()
        print("✅ EVE VARIŞ TAMAMLANDI! Hafıza sıfırlandı.")

def ui_thread(node):
    while rclpy.ok():
        print("\n" + "="*50)
        print(" 🤖 LUPUS ARM - DİNAMİK OTONOM GÖREV PANELİ ")
        print("="*50)
        print("1. İLERİ / GERİ GİT (Metre) [Örn: 0.3 veya -0.2]")
        print("2. DÖNÜŞ YAP (Derece) [Sola +, Sağa -] [Örn: 90]")
        print("3. 🏠 EVE DÖN (Hafızadaki Tüm Yolu Tersten Gel)")
        print("4. ÇIKIŞ")
        print("="*50)
        
        try:
            choice = input("Seçiminiz: ")
            
            if choice == '1':
                val = float(input("Gidilecek Mesafe (m): "))
                node.execute_kinematics('FORWARD', val)
            elif choice == '2':
                val = float(input("Dönüş Açısı (Derece): "))
                node.execute_kinematics('TURN', val)
            elif choice == '3':
                node.go_home()
            elif choice == '4':
                print("Program sonlandırılıyor...")
                break
        except ValueError:
            print("❌ Hatalı giriş! Lütfen sadece sayı girin.")

def main(args=None):
    rclpy.init(args=args)
    node = MemoryCommander()
    
    ui = threading.Thread(target=ui_thread, args=(node,))
    ui.daemon = True 
    ui.start()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist()) 
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
