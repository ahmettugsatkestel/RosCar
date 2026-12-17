"""VL53L0X'lerle labirent keşfi, sol el kuralı.

İki kip:
- Üç sensör (yan_sensor:=true; ön + sol J7 + sağ J8): her hücrede durur, üç sensörü birden okur,
  dönmeden sol / düz / sağ'ın açık olup olmadığını görür; ilk açık yöne döner, bir hücre ilerler.
  Yan duvarlar ölçüldüğü için robotun yana kayması da her hücrede düzeltilir.
- Tek ön sensör ("dur - dön - bak"): her hücrede sırayla sola / düz / sağa / geri döner, ön
  sensörle bakar. Gerçek araçta yan sensörler bulunamazsa bu kipe geçilir (TASARIM §6).
Mükemmel labirentte sol el kuralı bütün hücreleri dolaşır.

Nesne arama (nesne_ara:=true): sekil_bul düğümü aranan nesneyi (ör. kırmızı küp) bulup
/nesne_bulundu yayınlayınca robot olduğu yerde durur. Bulana kadar hedefte durmadan gezer.
Bir VL53L0X duvar mesafesi ile açık eşiği arasında bir şey ölçerse (duvar değil, koridor da
değil: hücre ortasında bir engel olabilir), robot o yöne dönüp kameraya baktırır, sonra geri döner.

Konum (gerçek araçta da aynı yöntem):
- Yön: IMU jiroskopu (z açısal hızı) toplanarak. Teker kayınca teker odometrisinin yönü
  bozulur, jiroskop bozulmaz.
- Yol: teker odometrisinden yalnız ileri gidilen mesafe.
- Duvara ortalama: önde duvar varsa robot duvara `d_merkez` kalana kadar ileri/geri oynar;
  böylece hücre ortasına oturur ve o eksendeki konumu hücre merkezine eşitlenir.
- Bu tahmin map -> odom dönüşümü olarak yayınlanır; haritalama düğümü bu konumla çizer.

tam_kesif:=true ise hedefte durmaz: bütün hücreleri gezip başlangıca dönünce durur.

Yol planlama: keşif bitince (ya da planla:=true ile kayıtlı haritayla açılınca) robot "hazır"
bekler. /goal_pose (RViz'deki "2D Goal Pose" aracı) ile bir nokta verilince o noktanın
hücresine, haritalama düğümünün yazdığı hücre duvar haritasında (harita_json) BFS ile en kısa
yolu bulur, /plan olarak yayınlar ve gider. Aynı yöndeki ardışık hücreler tek düz gidiş olur.
Bilinmeyen kenarlar kapalı sayılır.

Giriş:  /odom, /imu, /vl53l0x/range (+ /vl53l0x_sol/range, /vl53l0x_sag/range), /goal_pose,
        /nesne_bulundu
Çıkış:  /cmd_vel, /plan, tf map -> odom
"""
import json
import math
import os
from collections import deque

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range
from tf2_ros import TransformBroadcaster


def aci_fark(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def sinirla(v, s):
    return max(-s, min(s, v))


class Kesif(Node):
    def __init__(self):
        super().__init__("kesif")
        p = self.declare_parameter
        with open(p("labirent_json", "").value) as f:
            lab = json.load(f)
        self.adim, self.n = lab["adim"], lab["n"]
        self.alan = self.adim * self.n
        kalinlik = lab.get("kalinlik", 0.012)
        bx, by, byaw = lab["baslangic"]
        self.hx, self.hy = lab["hedef"]
        self.tam_kesif = p("tam_kesif", False).value
        self.hiz = p("hiz", 0.10).value
        sensor_x = p("sensor_x", 0.0525).value          # VL53L0X'in teker ekseninden önü
        # hücre ortasındaki robotun önündeki duvara ölçeceği mesafe
        self.d_merkez = p("d_merkez", self.adim / 2 - kalinlik / 2 - sensor_x).value
        self.acik_esik = p("acik_esik", self.d_merkez + self.adim / 2).value
        self.harita_json = os.path.expanduser(p("harita_json", "~/.ros/roscar_harita.json").value)
        planla = p("planla", False).value
        self.yan_sensor = p("yan_sensor", False).value
        self.yan_x = p("yan_sensor_y", 0.0525).value     # yan VL53L0X'in merkezden yana uzaklığı
        self.duvar_yuz = self.adim / 2 - kalinlik / 2    # hücre merkezinden duvar yüzüne
        self.nesne_ara = p("nesne_ara", False).value
        # önde duvar beklenen mesafeden bu kadar uzaksa (hücre ortasında 6,7 cm) engel duvar değildir,
        # örneğin hücre ortasındaki nesne: ona yanaşılmaz, konum düzeltilmez
        self.duvar_degil = p("duvar_degil", 0.05).value
        self.oturt = True
        self.bakilan = set()               # (hücre, yön): şüpheli okuma için kameraya bakıldı
        self.yan = {"sol": (math.inf, 0.0), "sag": (math.inf, 0.0)}
        self.rota = []                     # [(yön, hücre sayısı), ...]

        # tahmin (map çerçevesi)
        self.x, self.y, self.yaw = bx, by, byaw
        self.son_odom = None
        self.son_imu_t = None
        self.menzil = math.inf
        self.menzil_t = 0.0
        self.yol = 0.0

        self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.tfb = TransformBroadcaster(self)
        self.create_subscription(Odometry, "odom", self.odom_geldi, 20)
        self.create_subscription(Imu, "imu", self.imu_geldi, qos_profile_sensor_data)
        self.create_subscription(Range, "vl53l0x/range", self.menzil_geldi, 10)
        self.create_subscription(PoseStamped, "goal_pose", self.hedef_geldi, 10)
        if self.yan_sensor:
            for ad in ("sol", "sag"):
                self.create_subscription(Range, f"vl53l0x_{ad}/range",
                                         lambda r, ad=ad: self.yan_geldi(ad, r), 10)
        if self.nesne_ara:
            self.create_subscription(
                PointStamped, "nesne_bulundu", self.nesne_geldi,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.plan_pub = self.create_publisher(
            Path, "plan", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.yon = byaw                    # hedef yön (90°'nin katı)
        self.adaylar = [math.pi / 2, 0.0, -math.pi / 2, math.pi]   # sol, düz, sağ, geri
        self.aday_i = 0
        self.durum, self.zaman = "bekle", None
        self.gezilen = {self.hucre_no(bx, by)}
        self.baslangic_hucre = self.hucre_no(bx, by)
        if planla:
            self.durum = "hazir"
            self.get_logger().info(f"Planlama kipi: harita {self.harita_json}. "
                                   "RViz'de '2D Goal Pose' ile hedef verin.")
        self.create_timer(0.02, self.dongu)
        self.get_logger().info(
            f"Keşif başladı ({'üç VL53L0X' if self.yan_sensor else 'dur-dön-bak'}, sol el"
            f"{', nesne aranıyor' if self.nesne_ara else ''}). Ortada öne mesafe {self.d_merkez * 100:.1f} cm, "
            f"açık eşiği {self.acik_esik * 100:.1f} cm")

    # ---------- algı ----------
    def imu_geldi(self, m: Imu):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.son_imu_t is not None and 0 < t - self.son_imu_t < 0.5:
            self.yaw = math.atan2(math.sin(self.yaw + m.angular_velocity.z * (t - self.son_imu_t)),
                                  math.cos(self.yaw + m.angular_velocity.z * (t - self.son_imu_t)))
        self.son_imu_t = t

    def odom_geldi(self, o: Odometry):
        p, q = o.pose.pose.position, o.pose.pose.orientation
        oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.son_odom is not None:
            px, py, pyaw = self.son_odom
            ds = (p.x - px) * math.cos(pyaw) + (p.y - py) * math.sin(pyaw)
            self.x += ds * math.cos(self.yaw)
            self.y += ds * math.sin(self.yaw)
            self.yol += ds
        self.son_odom = (p.x, p.y, oyaw)
        # map -> odom = tahmin ∘ odom⁻¹
        d = self.yaw - oyaw
        c, s = math.cos(d), math.sin(d)
        t = TransformStamped()
        t.header.stamp = o.header.stamp
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.transform.translation.x = self.x - (c * p.x - s * p.y)
        t.transform.translation.y = self.y - (s * p.x + c * p.y)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(d / 2), math.cos(d / 2)
        self.tfb.sendTransform(t)

    def menzil_geldi(self, r: Range):
        self.menzil = r.range
        self.menzil_t = self.simdi()

    def yan_geldi(self, ad, r: Range):
        self.yan[ad] = (r.range, self.simdi())

    def nesne_geldi(self, m: PointStamped):
        if self.durum == "nesne":
            return
        self.gonder()
        self.durum = "nesne"
        self.rota = []
        self.get_logger().info(
            f"NESNE BULUNDU, DURULDU: ({m.point.x:.3f}, {m.point.y:.3f}); robot ({self.x:.3f}, {self.y:.3f}), "
            f"hücre {self.hucre_no(self.x, self.y)}, {len(self.gezilen)} hücre gezildi")

    # ---------- yardımcılar ----------
    def simdi(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def hucre_no(self, x, y):
        return (int((x + self.alan / 2) // self.adim), int((y + self.alan / 2) // self.adim))

    def merkez(self, i):
        return -self.alan / 2 + (i + 0.5) * self.adim

    def gonder(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.cmd.publish(t)

    def git_durum(self, durum, sure=None):
        self.oturt = True
        self.durum = durum
        self.zaman = self.simdi() + sure if sure else self.simdi()

    def eksene_oturt(self, bakis):
        """Robot önündeki duvara ortalandı: baktığı eksende konumu hücre merkezine eşitle."""
        i, j = self.hucre_no(self.x, self.y)
        if abs(math.cos(bakis)) > 0.5:
            self.x = self.merkez(i)
        else:
            self.y = self.merkez(j)

    def supheli_bak(self):
        """Duvar ile açık arasında bir mesafe okunduysa o yöne kamerayla bakmaya başla."""
        h = self.hucre_no(self.x, self.y)
        for ad, aci, d in (("sol", math.pi / 2, self.yan["sol"][0]), ("ön", 0.0, self.menzil),
                           ("sağ", -math.pi / 2, self.yan["sag"][0])):
            yon = round(((self.yon + aci) % (2 * math.pi)) / (math.pi / 2)) % 4
            if self.d_merkez + self.duvar_degil < d < self.acik_esik and (h, yon) not in self.bakilan:
                self.bakilan.add((h, yon))
                self.get_logger().info(f"{ad} {d:.2f} m: duvar değil, engel olabilir → kamerayla bak")
                self.hedef_yon = self.yon + aci
                self.git_durum("supheli_don")
                return True
        return False

    def yana_oturt(self):
        """Yan duvar(lar)a ölçülen mesafeyle robotun yana kaymasını düzelt (robot self.yon'a bakıyor)."""
        lx, ly = -math.sin(self.yon), math.cos(self.yon)          # sola birim vektör
        sapmalar = []
        ds, dg = self.yan["sol"][0], self.yan["sag"][0]
        beklenen = self.duvar_yuz - self.yan_x                   # ortadayken yan duvara mesafe
        # yalnız duvara uyan okumalar: hücre ortasındaki bir nesne konumu bozmasın
        if abs(ds - beklenen) < self.duvar_degil:
            sapmalar.append(self.duvar_yuz - (ds + self.yan_x))   # merkezden sola
        if abs(dg - beklenen) < self.duvar_degil:
            sapmalar.append(-(self.duvar_yuz - (dg + self.yan_x)))
        if not sapmalar:
            return
        sapma = sum(sapmalar) / len(sapmalar)
        i, j = self.hucre_no(self.x, self.y)
        if abs(lx) > 0.5:
            self.x = self.merkez(i) + sapma * lx
        else:
            self.y = self.merkez(j) + sapma * ly

    def sonraki_aday(self):
        self.aday_i += 1
        if self.aday_i >= len(self.adaylar):           # olmamalı; dört yön de kapalı
            self.get_logger().warn("dört yön de kapalı görünüyor, yeniden bakılıyor")
            self.aday_i = 0
        self.hedef_yon = self.yon + self.adaylar[self.aday_i]
        self.git_durum("don")

    # ---------- yol planlama ----------
    def komsular(self, h, harita):
        """Duvar haritasında açık (0) kenarlardan geçilen komşu hücreler ve yön açısı."""
        i, j = h
        dikey, yatay = harita["dikey"], harita["yatay"]
        if i + 1 < self.n and dikey[i + 1][j] == 0:
            yield (i + 1, j), 0.0
        if i - 1 >= 0 and dikey[i][j] == 0:
            yield (i - 1, j), math.pi
        if j + 1 < self.n and yatay[i][j + 1] == 0:
            yield (i, j + 1), math.pi / 2
        if j - 1 >= 0 and yatay[i][j] == 0:
            yield (i, j - 1), -math.pi / 2

    def bfs(self, bas, hedef, harita):
        onceki = {bas: None}
        kuyruk = deque([bas])
        while kuyruk:
            h = kuyruk.popleft()
            if h == hedef:
                break
            for k, yon in self.komsular(h, harita):
                if k not in onceki:
                    onceki[k] = (h, yon)
                    kuyruk.append(k)
        if hedef not in onceki:
            return None
        adimlar = []
        h = hedef
        while onceki[h] is not None:
            h0, yon = onceki[h]
            adimlar.append((h, yon))
            h = h0
        return list(reversed(adimlar))

    def hedef_geldi(self, m: PoseStamped):
        if self.durum not in ("hazir", "bitti", "nesne"):
            self.get_logger().warn("Robot meşgul (keşif ya da rota sürüyor), hedef yok sayıldı")
            return
        try:
            with open(self.harita_json) as f:
                harita = json.load(f)
        except OSError:
            self.get_logger().error(f"Harita yok: {self.harita_json}. Önce tam_kesif:=true ile haritalayın.")
            return
        hedef = self.hucre_no(m.pose.position.x, m.pose.position.y)
        if not (0 <= hedef[0] < self.n and 0 <= hedef[1] < self.n):
            self.get_logger().warn(f"Hedef labirentin dışında: {hedef}")
            return
        bas = self.hucre_no(self.x, self.y)
        adimlar = self.bfs(bas, hedef, harita)
        if adimlar is None:
            self.get_logger().warn(f"{bas} → {hedef}: haritada yol yok")
            return
        # aynı yöndeki ardışık adımları birleştir
        self.rota = []
        for _, yon in adimlar:
            if self.rota and abs(aci_fark(self.rota[-1][0], yon)) < 0.1:
                self.rota[-1] = (yon, self.rota[-1][1] + 1)
            else:
                self.rota.append((yon, 1))
        plan = Path()
        plan.header.frame_id = "map"
        plan.header.stamp = self.get_clock().now().to_msg()
        for h in [bas] + [h for h, _ in adimlar]:
            ps = PoseStamped()
            ps.header = plan.header
            ps.pose.position.x, ps.pose.position.y = self.merkez(h[0]), self.merkez(h[1])
            ps.pose.position.z = 0.02
            ps.pose.orientation.w = 1.0
            plan.poses.append(ps)
        self.plan_pub.publish(plan)
        yazi = " → ".join(f"{ {0: 'D', 1: 'K', 2: 'B', 3: 'G'}[round((y % (2 * math.pi)) / (math.pi / 2)) % 4] }{k}"
                          for y, k in self.rota)
        self.get_logger().info(f"ROTA {bas} → {hedef}: {len(adimlar)} hücre, {len(self.rota)} düz parça "
                               f"({yazi}; D doğu +x, K kuzey +y, B batı, G güney)")
        self.parca_baslat()

    def parca_baslat(self):
        if not self.rota:
            self.get_logger().info(f"HEDEFE VARILDI: hücre {self.hucre_no(self.x, self.y)}")
            self.durum = "hazir"
            return
        yon, _ = self.rota[0]
        self.hedef_yon = yon
        self.git_durum("rota_don")

    # ---------- durum makinesi ----------
    def dongu(self):
        if self.son_odom is None or self.son_imu_t is None:
            return
        t = self.simdi()

        if self.durum == "bekle":
            if self.son_odom is None:      # araçtan veri gelmeden başlama (gerçek araç)
                return
            if self.zaman is None:
                self.zaman = t
            if t >= self.zaman + 1.0:
                self.bak_baslat()
            return

        if self.durum in ("supheli_don", "supheli_geri"):
            e = aci_fark(self.hedef_yon, self.yaw)
            if abs(e) < 0.015:
                self.gonder()
                if self.durum == "supheli_don":
                    self.git_durum("supheli_bak", 1.5)     # kamera birkaç kare görsün
                else:
                    self.git_durum("yan_bak", 0.3)
            else:
                self.gonder(0.0, sinirla(4.0 * e, 2.0) if abs(e) > 0.05 else math.copysign(0.2, e))
            return

        if self.durum == "supheli_bak":
            if t >= self.zaman:
                self.hedef_yon = self.yon
                self.git_durum("supheli_geri")
            return

        if self.durum == "yan_bak":                    # üç sensörü birden oku, dönmeden seç
            if t < self.zaman or self.menzil_t < self.zaman or \
                    min(self.yan["sol"][1], self.yan["sag"][1]) < self.zaman:
                return
            self.yana_oturt()
            if self.nesne_ara and self.supheli_bak():
                return
            acik = {0: self.yan["sol"][0] > self.acik_esik,      # adaylar sırası: sol, düz, sağ, geri
                    1: self.menzil > self.acik_esik,
                    2: self.yan["sag"][0] > self.acik_esik}
            self.aday_i = next((k for k in (0, 1, 2) if acik[k]), 3)
            self.get_logger().info(
                f"sol {self.yan['sol'][0]:.2f} / ön {self.menzil:.2f} / sağ {self.yan['sag'][0]:.2f} m → "
                f"{['sola', 'düz', 'sağa', 'geri'][self.aday_i]}")
            self.hedef_yon = self.yon + self.adaylar[self.aday_i]
            self.git_durum("don")
            return

        if self.durum == "don":
            e = aci_fark(self.hedef_yon, self.yaw)
            if abs(e) < 0.015:
                self.gonder()
                self.git_durum("olc", 0.35)
            else:
                self.gonder(0.0, sinirla(4.0 * e, 2.0) if abs(e) > 0.05 else math.copysign(0.2, e))
            return

        if self.durum == "olc":
            if t < self.zaman or self.menzil_t < self.zaman:
                return
            if self.menzil > self.acik_esik:
                self.yon = self.hedef_yon
                self.yol = 0.0
                self.get_logger().info(f"açık ({self.menzil:.2f} m) → bir hücre ilerle")
                self.git_durum("git")
            else:
                self.git_durum("ortala")
            return

        if self.durum == "ortala":                     # önde duvar: duvara d_merkez kal
            e = self.menzil - self.d_merkez
            if abs(e) > self.duvar_degil:              # duvar değil (ör. yerdeki nesne): ortalama
                self.gonder()
                self.oturt = False
            if abs(e) < 0.003 or t > self.zaman + 3.0 or not self.oturt:
                self.gonder()
                if self.oturt:
                    self.eksene_oturt(self.hedef_yon)
                self.sonraki_aday()
            else:
                hy = aci_fark(self.hedef_yon, self.yaw)
                self.gonder(sinirla(1.5 * e, 0.05), 3.0 * hy)
            return

        if self.durum == "git":
            if self.yol >= self.adim or self.menzil <= self.d_merkez:
                self.gonder()
                if self.menzil < self.acik_esik:       # önde duvar: tam ortala
                    self.hedef_yon = self.yon
                    self.git_durum("varis_ortala")
                else:
                    self.varis()
                return
            self.gonder(self.hiz, 4.0 * aci_fark(self.yon, self.yaw))
            return

        if self.durum == "varis_ortala":
            e = self.menzil - self.d_merkez
            if abs(e) > self.duvar_degil:              # duvar değil (ör. yerdeki nesne): ortalama
                self.gonder()
                self.oturt = False
            if abs(e) < 0.003 or t > self.zaman + 3.0 or not self.oturt:
                self.gonder()
                if self.oturt:
                    self.eksene_oturt(self.yon)
                self.varis()
            else:
                self.gonder(sinirla(1.5 * e, 0.05), 3.0 * aci_fark(self.yon, self.yaw))
            return

        if self.durum == "rota_don":
            e = aci_fark(self.hedef_yon, self.yaw)
            if abs(e) < 0.015:
                self.gonder()
                self.yon = self.hedef_yon
                self.yol = 0.0
                self.git_durum("rota_git")
            else:
                self.gonder(0.0, sinirla(4.0 * e, 2.0) if abs(e) > 0.05 else math.copysign(0.2, e))
            return

        if self.durum == "rota_git":
            _, k = self.rota[0]
            kalan = k * self.adim - self.yol
            if kalan <= 0 or self.menzil <= self.d_merkez:
                self.gonder()
                self.rota.pop(0)
                self.git_durum("rota_bak", 0.3)
                return
            hiz = self.hiz if kalan > 0.08 else max(0.04, self.hiz * kalan / 0.08)
            self.gonder(hiz, 4.0 * aci_fark(self.yon, self.yaw))
            return

        if self.durum == "rota_bak":                   # dur, ölç; önde duvar varsa ortala
            if t < self.zaman or self.menzil_t < self.zaman:
                return
            if self.menzil < self.acik_esik:
                self.git_durum("rota_ortala")
            else:
                self.parca_baslat()
            return

        if self.durum == "rota_ortala":
            e = self.menzil - self.d_merkez
            if abs(e) > self.duvar_degil:              # duvar değil (ör. yerdeki nesne): ortalama
                self.gonder()
                self.oturt = False
            if abs(e) < 0.003 or t > self.zaman + 3.0 or not self.oturt:
                self.gonder()
                if self.oturt:
                    self.eksene_oturt(self.yon)
                self.parca_baslat()
            else:
                self.gonder(sinirla(1.5 * e, 0.05), 3.0 * aci_fark(self.yon, self.yaw))
            return

        if self.durum in ("bitti", "hazir", "nesne"):
            self.gonder()

    def varis(self):
        h = self.hucre_no(self.x, self.y)
        self.gezilen.add(h)
        if self.tam_kesif or self.nesne_ara:
            self.get_logger().info(f"hücre {h}: {len(self.gezilen)}/{self.n * self.n} gezildi")
            if len(self.gezilen) >= self.n * self.n and h == self.baslangic_hucre:
                if self.nesne_ara:
                    self.get_logger().warn("Bütün labirent gezildi, aranan nesne bulunamadı.")
                self.get_logger().info("KEŞİF TAMAM: bütün hücreler gezildi, başlangıca dönüldü. "
                                       "Hazır: RViz'de '2D Goal Pose' ile hedef verin.")
                self.durum = "hazir"
                return
        elif math.hypot(self.x - self.hx, self.y - self.hy) < self.adim * 0.35:
            self.get_logger().info("HEDEFE ULAŞILDI. Hazır: '2D Goal Pose' ile yeni hedef verilebilir.")
            self.durum = "hazir"
            return
        self.bak_baslat()

    def bak_baslat(self):
        if self.yan_sensor:
            self.git_durum("yan_bak", 0.3)
        else:
            self.aday_i = 0
            self.hedef_yon = self.yon + self.adaylar[0]
            self.git_durum("don")


def main():
    rclpy.init()
    rclpy.spin(Kesif())


if __name__ == "__main__":
    main()
