"""VL53L0X'lerle (ön; varsa sol ve sağ) anlık haritalama.

İki katman üretir:
1. /map (nav_msgs/OccupancyGrid, 1 cm): VL53L0X'in her ışını robotun o anki konumundan
   izlenir; ışın boyunca hücreler "boş", ucundaki hücre "dolu" olur (log-odds).
   Robot dur-dön-bak yaparken sensör döndüğü için çevre taranmış olur.
2. Hücre duvar haritası: labirent ızgarası (N x N, adım a) bilindiği varsayılır; her hücre
   kenarı doluluk haritasından "duvar / açık / bilinmiyor" diye okunur.
   /harita_hucreler (MarkerArray) ile RViz'de gösterilir, `cikti` dosyasına JSON yazılır
   (yol planlama bunu kullanacak).

Gerçek labirentin duvar listesi KULLANILMAZ; yalnız ızgara boyutu (alan, n) parametredir.
Robotun konumu: tf map -> tof_on_link (map->odom başlangıç konumu, odom->base tekerlerden).
"""
import json
import math
import os

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

L_DOLU, L_BOS, L_SINIR = 0.85, -0.4, 4.0
DUVAR, ACIK, BILINMIYOR = 1, 0, -1


class Haritalama(Node):
    def __init__(self):
        super().__init__("haritalama")
        p = self.declare_parameter
        self.alan = p("alan", 1.0).value             # labirent kenarı (m), merkez (0,0)
        self.n = p("n", 4).value                     # hücre sayısı (bir kenarda)
        self.cozunurluk = p("cozunurluk", 0.01).value
        self.pay = p("pay", 0.1).value               # haritanın labirent dışına taşan payı
        self.bos_sinir = p("bos_sinir", 0.8).value   # menzil dışı ışında boş sayılan en uzun yol
        self.cikti = os.path.expanduser(p("cikti", "~/.ros/roscar_harita.json").value)
        self.adim = self.alan / self.n

        kenar = self.alan + 2 * self.pay
        self.boy = int(round(kenar / self.cozunurluk))
        self.orijin = -kenar / 2
        self.lo = np.zeros((self.boy, self.boy), dtype=np.float32)    # [satır=y, sütun=x]
        self.goruldu = np.zeros((self.boy, self.boy), dtype=bool)

        self.tf = Buffer()
        TransformListener(self.tf, self)
        kalici = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.harita_pub = self.create_publisher(OccupancyGrid, "map", kalici)
        self.hucre_pub = self.create_publisher(MarkerArray, "harita_hucreler", kalici)
        self.nokta_pub = self.create_publisher(MarkerArray, "harita_noktalar", kalici)
        self.bekleyen = []
        # her VL53L0X kendi çerçevesiyle gelir (tof_on_link, tof_sol_link, tof_sag_link)
        for konu in p("taramalar", ["vl53l0x/scan"]).value:
            self.create_subscription(LaserScan, konu, self.tarama, qos_profile_sensor_data)
        self.create_timer(0.05, self.bekleyenleri_isle)
        self.create_timer(0.5, self.yayinla)
        if p("hucre_haritasi", True).value:      # labirent hücre kenarları (gerçek araçta kapalı)
            self.create_timer(2.0, self.hucreleri_cikar)
        self.son_ozet = None
        self.get_logger().info(
            f"Haritalama: {self.boy}x{self.boy} hücre, {self.cozunurluk * 100:.0f} cm, "
            f"labirent {self.n}x{self.n} ({self.adim * 100:.0f} cm)")

    # ---------- doluluk haritası ----------
    def hucre(self, x, y):
        return (int((y - self.orijin) / self.cozunurluk), int((x - self.orijin) / self.cozunurluk))

    def tarama(self, s: LaserScan):
        # Taramanın anındaki konum: map->odom biraz geç gelir, bu yüzden tarama sıraya
        # alınır ve dönüşüm hazır olunca işlenir (geleceğe tahmin yapılmaz).
        self.bekleyen.append(s)

    def bekleyenleri_isle(self):
        kalan = []
        simdi = self.get_clock().now()
        for s in self.bekleyen:
            zaman = Time.from_msg(s.header.stamp)
            if self.tf.can_transform("map", s.header.frame_id, zaman):
                self.taramayi_isle(s, self.tf.lookup_transform("map", s.header.frame_id, zaman))
            elif (simdi - zaman) < Duration(seconds=1.0):
                kalan.append(s)
        self.bekleyen = kalan

    def taramayi_isle(self, s: LaserScan, t):
        tx, ty = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        adim = self.cozunurluk / 2
        for i, r in enumerate(s.ranges):
            a = yaw + s.angle_min + i * s.angle_increment
            vurdu = math.isfinite(r) and s.range_min <= r < s.range_max * 0.98
            uzunluk = r if vurdu else min(s.range_max, self.bos_sinir)
            if not math.isfinite(uzunluk):
                continue
            ca, sa = math.cos(a), math.sin(a)
            bos = set()
            for k in range(int(uzunluk / adim)):
                bos.add(self.hucre(tx + ca * k * adim, ty + sa * k * adim))
            son = self.hucre(tx + ca * uzunluk, ty + sa * uzunluk)
            if vurdu:
                bos.discard(son)
            for (j, i2) in bos:
                if 0 <= j < self.boy and 0 <= i2 < self.boy:
                    self.lo[j, i2] = max(-L_SINIR, self.lo[j, i2] + L_BOS)
                    self.goruldu[j, i2] = True
            if vurdu and 0 <= son[0] < self.boy and 0 <= son[1] < self.boy:
                self.lo[son] = min(L_SINIR, self.lo[son] + L_DOLU)
                self.goruldu[son] = True

    def olasilik(self):
        return 1.0 - 1.0 / (1.0 + np.exp(self.lo))

    def yayinla(self):
        m = OccupancyGrid()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = float(self.cozunurluk)
        m.info.width = m.info.height = self.boy
        m.info.origin.position.x = m.info.origin.position.y = float(self.orijin)
        m.info.origin.orientation.w = 1.0
        veri = np.where(self.goruldu, np.round(self.olasilik() * 100), -1).astype(np.int8)
        m.data = veri.flatten().tolist()
        self.harita_pub.publish(m)
        self.nokta_yayinla()

    def nokta_yayinla(self):
        """Haritayı RViz'de küp noktalarla göster (Map gösterimi bazı ekran kartlarında çizilmiyor)."""
        olas = self.olasilik()
        dizi = MarkerArray()
        for k, (maske, renk, z) in enumerate([
                (self.goruldu & (olas > 0.65), (0.95, 0.2, 0.15, 1.0), 0.03),
                (self.goruldu & (olas < 0.35), (0.3, 0.75, 1.0, 0.35), 0.0)]):
            m = Marker()
            m.header.frame_id = "map"
            m.ns, m.id, m.type, m.action = "harita", k, Marker.CUBE_LIST, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = float(self.cozunurluk)
            m.scale.z = 0.06 if k == 0 else 0.002
            m.color.r, m.color.g, m.color.b, m.color.a = renk
            satir, sutun = np.nonzero(maske)
            m.points = [Point(x=float(self.orijin + (i + 0.5) * self.cozunurluk),
                              y=float(self.orijin + (j + 0.5) * self.cozunurluk), z=z)
                        for j, i in zip(satir, sutun)]
            if not m.points:
                m.action = Marker.DELETE
            dizi.markers.append(m)
        self.nokta_pub.publish(dizi)

    # ---------- hücre duvar haritası ----------
    def kenar_durumu(self, x1, y1, x2, y2):
        """(x1,y1)-(x2,y2) kenar çizgisinin orta %60'ını ±1,5 cm şeritte örnekle."""
        olas = self.olasilik()
        dolu = bos = bilinmez = 0
        for k in range(13):
            u = 0.2 + 0.6 * k / 12
            x, y = x1 + (x2 - x1) * u, y1 + (y2 - y1) * u
            en_dolu, gorulen = 0.0, False
            for d in (-0.015, -0.0075, 0.0, 0.0075, 0.015):
                xx, yy = (x + d, y) if x1 == x2 else (x, y + d)
                j, i = self.hucre(xx, yy)
                if 0 <= j < self.boy and 0 <= i < self.boy and self.goruldu[j, i]:
                    gorulen = True
                    en_dolu = max(en_dolu, olas[j, i])
            if not gorulen:
                bilinmez += 1
            elif en_dolu > 0.65:
                dolu += 1
            else:
                bos += 1
        if dolu >= 3:
            return DUVAR
        if bos >= 9:
            return ACIK
        return BILINMIYOR

    def hucreleri_cikar(self):
        n, a, o = self.n, self.adim, -self.alan / 2
        # dikey[i][j]: x = o+(i)*a çizgisi, j. satır (i = 0..n) ; yatay[i][j]: y = o+j*a, i. sütun
        dikey = [[self.kenar_durumu(o + i * a, o + j * a, o + i * a, o + (j + 1) * a)
                  for j in range(n)] for i in range(n + 1)]
        yatay = [[self.kenar_durumu(o + i * a, o + j * a, o + (i + 1) * a, o + j * a)
                  for j in range(n + 1)] for i in range(n)]
        self.hucre_markerlari(dikey, yatay)
        ozet = json.dumps([dikey, yatay])
        if ozet != self.son_ozet:
            self.son_ozet = ozet
            bilinen = sum(v != BILINMIYOR for s in dikey + yatay for v in s)
            toplam = sum(len(s) for s in dikey + yatay)
            self.get_logger().info(f"hücre kenarları: {bilinen}/{toplam} biliniyor\n" +
                                   self.ascii(dikey, yatay))
            with open(self.cikti, "w") as f:
                json.dump({"alan": self.alan, "n": n, "adim": a,
                           "dikey": dikey, "yatay": yatay,
                           "aciklama": "1 duvar, 0 açık, -1 bilinmiyor; dikey[i][j]: "
                                       "x=-alan/2+i*adim çizgisinde j. satır; yatay[i][j]: "
                                       "y=-alan/2+j*adim çizgisinde i. sütun"}, f)

    def ascii(self, dikey, yatay):
        sembol_y = {DUVAR: "---", ACIK: "   ", BILINMIYOR: " ? "}
        sembol_d = {DUVAR: "|", ACIK: " ", BILINMIYOR: "?"}
        satirlar = []
        for j in range(self.n, -1, -1):
            satirlar.append("+" + "+".join(sembol_y[yatay[i][j]] for i in range(self.n)) + "+")
            if j > 0:
                satirlar.append("".join(sembol_d[dikey[i][j - 1]] + ("   " if i < self.n else "")
                                        for i in range(self.n + 1)))
        return "\n".join(satirlar)

    def hucre_markerlari(self, dikey, yatay):
        renk = {DUVAR: (0.9, 0.15, 0.15, 1.0), ACIK: (0.2, 0.8, 0.3, 0.5),
                BILINMIYOR: (1.0, 0.8, 0.1, 0.8)}
        n, a, o = self.n, self.adim, -self.alan / 2
        dizi = MarkerArray()
        for durum in (DUVAR, ACIK, BILINMIYOR):
            m = Marker()
            m.header.frame_id = "map"
            m.ns, m.id, m.type, m.action = "kenar", durum + 1, Marker.LINE_LIST, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = 0.012 if durum == DUVAR else 0.004
            m.color.r, m.color.g, m.color.b, m.color.a = renk[durum]
            for i in range(n + 1):
                for j in range(n):
                    if dikey[i][j] == durum:
                        m.points += [Point(x=o + i * a, y=o + j * a + 0.01, z=0.11),
                                     Point(x=o + i * a, y=o + (j + 1) * a - 0.01, z=0.11)]
            for i in range(n):
                for j in range(n + 1):
                    if yatay[i][j] == durum:
                        m.points += [Point(x=o + i * a + 0.01, y=o + j * a, z=0.11),
                                     Point(x=o + (i + 1) * a - 0.01, y=o + j * a, z=0.11)]
            if not m.points:
                m.action = Marker.DELETE
            dizi.markers.append(m)
        self.hucre_pub.publish(dizi)


def main():
    rclpy.init()
    rclpy.spin(Haritalama())


if __name__ == "__main__":
    main()
