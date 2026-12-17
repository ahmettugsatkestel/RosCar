"""Ön kameradan renkli şekil bulma ve haritaya işaretleme.

Gerçek araçta bu iş ESP32-S3-CAM'deki TinyML (Edge Impulse FOMO) modeline düşer: FOMO her nesne için
etiket + görüntüdeki merkez + kaba boyut verir, kamera kartı bunu UART ile ana ESP'ye yollar.
Simülasyonda aynı çıktıyı OpenCV ile üretiyoruz (renk eşiği + kontur köşe sayısı), böylece
haritaya yerleştirme kısmı gerçek araçta değişmeden kalır.

Akış:
1. Görüntü HSV'ye çevrilir, her renk için maske -> konturlar.
2. Köşe sayısı: 3 = üçgen, 4 = kare, daha çok + yuvarlaklık = daire.
3. Uzaklık: şeklin görüntüdeki DİKEY boyutundan (yandan bakınca da değişmez):
   derinlik = f * gerçek_yükseklik / piksel_yükseklik. Yön: merkezin yatay konumundan.
4. Kameranın o anki konumu (tf map -> kamera_link) ile haritadaki yer hesaplanır.
5. Aynı renk + şekil, birbirine 15 cm'den yakın görülenler birleştirilir (ortalama).
   En az 5 kez görülen şekil "bulundu" sayılır. Aynı renkten iki şekil 10 cm'den yakınsa
   (ör. kare yandan bakınca bir kez üçgen sanılmış) çok daha sık görülen kalır.

Aranan nesne (hedef_nesne, ör. "kirmizi_kare"): bulunduğu an (en_az_gorulme kez görülünce)
/nesne_bulundu (geometry_msgs/PointStamped, map) bir kez yayınlanır; kesif düğümü bunu alınca durur.
3B küpte (kup:=true) görülen yüz küpün ön yüzüdür; haritaya küpün merkezi (yarım boy ileri) yazılır.
Küp yandan bakınca iki yüzü birden görünür: kontur 4–6 köşeli, sınırlayan dikdörtgeni neredeyse
doldurur (doluluk > 0,85). Daire 0,79, üçgen 0,5 doldurur; ayrım buna göre yapılır.

Çıkışlar:
  /kamera/tespitler  std_msgs/String (JSON, FOMO benzeri: etiket, cx, cy, gen, yuk — 0..1)
  /kamera/isaretli   sensor_msgs/Image (bulunan şekiller çerçeveli)
  /sekiller          visualization_msgs/MarkerArray (haritadaki şekiller, map)
  /nesne_bulundu     geometry_msgs/PointStamped (aranan nesne, bir kez)
  ~/.ros/roscar_sekiller.json
"""
import json
import math
import os

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# OpenCV HSV: H 0..180
RENK_ARALIK = {
    "kirmizi": [((0, 120, 60), (8, 255, 255)), ((170, 120, 60), (180, 255, 255))],
    "sari": [((20, 120, 80), (35, 255, 255))],
    "mavi": [((100, 120, 50), (128, 255, 255))],
    "mor": [((135, 80, 40), (165, 255, 255))],
}
RVIZ_RENK = {"kirmizi": (0.9, 0.1, 0.1), "sari": (1.0, 0.85, 0.1), "mavi": (0.15, 0.3, 1.0),
             "mor": (0.6, 0.2, 0.8)}
CIZIM_RENK = {"kirmizi": (255, 60, 60), "sari": (255, 220, 0), "mavi": (60, 110, 255),
              "mor": (200, 80, 255)}


class SekilBul(Node):
    def __init__(self):
        super().__init__("sekil_bul")
        p = self.declare_parameter
        self.hfov = p("yatay_gorus", 1.15).value
        self.boy = p("sekil_boyu", 0.06).value          # şekillerin gerçek yüksekliği (m)
        self.en_az_alan = p("en_az_alan", 60).value     # piksel
        self.en_uzak = p("en_uzak", 0.9).value          # bundan uzak tespitleri haritaya koyma
        self.en_az_gorulme = p("en_az_gorulme", 5).value
        self.cikti = os.path.expanduser(p("cikti", "~/.ros/roscar_sekiller.json").value)
        self.hedef_nesne = p("hedef_nesne", "").value   # ör. "kirmizi_kare"; boş = arama yok
        self.kup = p("kup", False).value                # şekiller 3B küp mü (yerde)
        self.nesne_pub = self.create_publisher(
            PointStamped, "nesne_bulundu", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.kayitlar = []    # {renk, sekil, x, y, n}
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.bekleyen = []
        self.tespit_pub = self.create_publisher(String, "kamera/tespitler", 10)
        self.resim_pub = self.create_publisher(Image, "kamera/isaretli", 2)
        self.sekil_pub = self.create_publisher(
            MarkerArray, "sekiller", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Image, "kamera/image", self.goruntu_geldi, qos_profile_sensor_data)
        self.create_timer(0.05, self.bekleyenleri_isle)
        self.get_logger().info("Şekil bulma başladı (OpenCV; gerçek araçta TinyML/FOMO)")

    # ---------- görüntüden tespit (FOMO'nun yerine) ----------
    def tespit_et(self, rgb):
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        cekirdek = np.ones((3, 3), np.uint8)
        sonuc = []
        for renk, araliklar in RENK_ARALIK.items():
            maske = np.zeros(hsv.shape[:2], np.uint8)
            for alt, ust in araliklar:
                maske |= cv2.inRange(hsv, np.array(alt), np.array(ust))
            maske = cv2.morphologyEx(maske, cv2.MORPH_OPEN, cekirdek)
            konturlar, _ = cv2.findContours(maske, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for k in konturlar:
                alan = cv2.contourArea(k)
                if alan < self.en_az_alan:
                    continue
                x, y, w, h = cv2.boundingRect(k)
                # görüntü kenarına değen (kesik) şekilleri sayma
                if x <= 1 or y <= 1 or x + w >= rgb.shape[1] - 1 or y + h >= rgb.shape[0] - 1:
                    continue
                cevre = cv2.arcLength(k, True)
                yakla = cv2.approxPolyDP(k, 0.045 * cevre, True)
                yuvarlak = 4 * math.pi * alan / (cevre * cevre)
                (_, _), (rw, rh), _ = cv2.minAreaRect(k)
                doluluk = alan / max(rw * rh, 1.0)
                if 4 <= len(yakla) <= 6 and doluluk > 0.85:
                    sekil = "kare"
                elif len(yakla) == 3:
                    sekil = "ucgen"
                elif len(yakla) == 4 and yuvarlak < 0.82:
                    sekil = "kare"
                elif len(yakla) >= 5 and yuvarlak > 0.6:
                    sekil = "daire"
                else:
                    continue
                sonuc.append({"renk": renk, "sekil": sekil, "x": x, "y": y, "w": w, "h": h,
                              "cx": x + w / 2, "cy": y + h / 2, "kontur": yakla})
        return sonuc

    def goruntu_geldi(self, m: Image):
        rgb = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)[:, :, :3].copy()
        tespitler = self.tespit_et(rgb)
        W, H = m.width, m.height
        self.tespit_pub.publish(String(data=json.dumps([
            {"etiket": f"{t['renk']}_{t['sekil']}", "cx": round(t["cx"] / W, 3),
             "cy": round(t["cy"] / H, 3), "gen": round(t["w"] / W, 3), "yuk": round(t["h"] / H, 3)}
            for t in tespitler])))
        # işaretli görüntü
        for t in tespitler:
            cv2.drawContours(rgb, [t["kontur"]], -1, CIZIM_RENK[t["renk"]], 2)
            cv2.putText(rgb, f"{t['renk']} {t['sekil']}", (t["x"], max(10, t["y"] - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
        cikis = Image()
        cikis.header, cikis.height, cikis.width = m.header, H, W
        cikis.encoding, cikis.step = "rgb8", W * 3
        cikis.data = rgb.tobytes()
        self.resim_pub.publish(cikis)
        if tespitler:
            self.bekleyen.append((m.header, W, H, tespitler))

    # ---------- haritaya yerleştirme ----------
    def bekleyenleri_isle(self):
        kalan = []
        simdi = self.get_clock().now()
        for baslik, W, H, tespitler in self.bekleyen:
            zaman = Time.from_msg(baslik.stamp)
            if self.tf.can_transform("map", baslik.frame_id, zaman):
                tr = self.tf.lookup_transform("map", baslik.frame_id, zaman)
                self.yerlestir(tr, W, H, tespitler)
            elif (simdi - zaman) < Duration(seconds=1.0):
                kalan.append((baslik, W, H, tespitler))
        self.bekleyen = kalan

    def yerlestir(self, tr, W, H, tespitler):
        f = (W / 2) / math.tan(self.hfov / 2)
        kx, ky = tr.transform.translation.x, tr.transform.translation.y
        q = tr.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        degisti = False
        for t in tespitler:
            derinlik = f * self.boy / max(t["h"], 1)
            if derinlik > self.en_uzak:
                continue
            if self.kup:
                derinlik += self.boy / 2                     # ön yüzden küp merkezine
            yanal = -derinlik * (t["cx"] - W / 2) / f      # sola pozitif
            x = kx + derinlik * math.cos(yaw) - yanal * math.sin(yaw)
            y = ky + derinlik * math.sin(yaw) + yanal * math.cos(yaw)
            for k in self.kayitlar:
                if k["renk"] == t["renk"] and k["sekil"] == t["sekil"] and \
                        math.hypot(k["x"] - x, k["y"] - y) < 0.15:
                    k["n"] += 1
                    a = 1.0 / min(k["n"], 30)
                    k["x"] += a * (x - k["x"])
                    k["y"] += a * (y - k["y"])
                    if k["n"] == self.en_az_gorulme:
                        self.get_logger().info(
                            f"BULUNDU: {k['renk']} {k['sekil']} ({k['x']:.3f}, {k['y']:.3f})")
                        if f"{k['renk']}_{k['sekil']}" == self.hedef_nesne:
                            self.nesne_bildir(k)
                    break
            else:
                self.kayitlar.append({"renk": t["renk"], "sekil": t["sekil"], "x": x, "y": y, "n": 1})
            degisti = True
        if degisti:
            self.yayinla()

    def nesne_bildir(self, k):
        m = PointStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.point.x, m.point.y = k["x"], k["y"]
        self.nesne_pub.publish(m)
        self.get_logger().info(f"ARANAN NESNE BULUNDU: {self.hedef_nesne} ({k['x']:.3f}, {k['y']:.3f})")

    def yayinla(self):
        bulunan = [k for k in self.kayitlar if k["n"] >= self.en_az_gorulme and not any(
            d is not k and d["renk"] == k["renk"] and d["n"] > k["n"]
            and math.hypot(d["x"] - k["x"], d["y"] - k["y"]) < 0.10 for d in self.kayitlar)]
        dizi = MarkerArray()
        sil = Marker()
        sil.action = Marker.DELETEALL
        dizi.markers.append(sil)
        for i, k in enumerate(bulunan):
            r, g, b = RVIZ_RENK[k["renk"]]
            m = Marker()
            m.header.frame_id = "map"
            m.ns, m.id, m.action = "sekil", i, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = k["x"], k["y"], 0.13
            m.pose.orientation.w = 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
            if self.kup and k["sekil"] == "kare":
                m.type = Marker.CUBE
                m.pose.position.z = self.boy / 2
                m.scale.x = m.scale.y = m.scale.z = self.boy
            elif k["sekil"] == "kare":
                m.type = Marker.CUBE
                m.scale.x = m.scale.y = 0.05
                m.scale.z = 0.01
            elif k["sekil"] == "daire":
                m.type = Marker.CYLINDER
                m.scale.x = m.scale.y = 0.055
                m.scale.z = 0.01
            else:
                m.type = Marker.TRIANGLE_LIST
                m.scale.x = m.scale.y = m.scale.z = 1.0
                m.points = [Point(x=0.032, y=0.0, z=0.0), Point(x=-0.016, y=0.028, z=0.0),
                            Point(x=-0.016, y=-0.028, z=0.0)]
            dizi.markers.append(m)
            y = Marker()
            y.header.frame_id = "map"
            y.ns, y.id, y.type, y.action = "etiket", i, Marker.TEXT_VIEW_FACING, Marker.ADD
            y.pose.position.x, y.pose.position.y, y.pose.position.z = k["x"], k["y"], 0.19
            y.pose.orientation.w = 1.0
            y.scale.z = 0.035
            y.color.r = y.color.g = y.color.b = y.color.a = 1.0
            y.text = f"{k['renk']} {k['sekil']}"
            dizi.markers.append(y)
        self.sekil_pub.publish(dizi)
        with open(self.cikti, "w") as fp:
            json.dump([{"renk": k["renk"], "sekil": k["sekil"], "x": round(k["x"], 4),
                        "y": round(k["y"], 4), "gorulme": k["n"]} for k in bulunan], fp, indent=1)


def main():
    rclpy.init()
    rclpy.spin(SekilBul())


if __name__ == "__main__":
    main()
