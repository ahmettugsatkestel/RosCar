"""ROS 2 düğümü: /kamera/image/compressed karelerinde hazır nesne tanıma (NanoDet, COCO 80 tür).

Yayınlar:
  /kamera/tespitler                vision_msgs/Detection2DArray  (piksel; class_id Türkçe ad, ör. "şişe")
  /kamera/tespit_resmi/compressed  kutular çizilmiş JPEG (rqt_image_view ile bakılır)
  /kamera/bulunan/compressed       yalnız "aranan" türlerden biri görülünce, kutulu JPEG (en sık aralik_s'de bir)
Parametreler:
  model_yolu   NanoDet ONNX dosyası (depoda yok; KURULUM.md Adım 6)
  esik         0.40   en düşük güven
  duz_alan     ''     kalibrasyon/duz_alan.npz yolu (boşsa düzeltme yok)
  cevir        False  görüntüyü 180° çevir (kamera ters takılıysa)
  aranan       ''     virgüllü Türkçe tür adları, ör. "bardak" ya da "bardak,şişe" (boşsa /kamera/bulunan yayınlanmaz)
  aralik_s     2.0    /kamera/bulunan için en kısa aralık (aynı bardak için saniyede 10 resim yağmasın)
  kayit        ''     klasör: verilirse bulunan resimler oraya da JPEG olarak kaydedilir
Yetişemezse kare atlar: hep en son kareye bakar.
"""
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from roscar_kamera.nanodet import NanoDet, DuzAlan, COCO_TR

ASCII = str.maketrans("ıİşŞçÇğĞöÖüÜ", "iIsScCgGoOuU")
RENKLER = [(64, 64, 255), (64, 200, 64), (255, 128, 64), (0, 180, 255), (255, 64, 200), (200, 200, 0)]   # BGR


class NesneTani(Node):
    def __init__(self):
        super().__init__("nesne_tani")
        yol = os.path.expanduser(self.declare_parameter(
            "model_yolu", "~/roscar_modeller/nanodet_2022nov.onnx").value)
        self.esik = float(self.declare_parameter("esik", 0.40).value)
        duz = os.path.expanduser(self.declare_parameter("duz_alan", "").value)
        self.cevir = bool(self.declare_parameter("cevir", False).value)
        aranan = str(self.declare_parameter("aranan", "").value)
        self.aranan = {a.strip() for a in aranan.split(",") if a.strip()}
        bilinmeyen = self.aranan - set(COCO_TR)
        if bilinmeyen:
            raise SystemExit(f"bilinmeyen tür: {', '.join(sorted(bilinmeyen))}  (adlar nanodet.py COCO_TR listesinde)")
        self.aralik = float(self.declare_parameter("aralik_s", 2.0).value)
        self.kayit = os.path.expanduser(str(self.declare_parameter("kayit", "").value))
        if self.kayit:
            os.makedirs(self.kayit, exist_ok=True)
        self.son_bulunan = 0.0
        if not os.path.exists(yol):
            raise SystemExit(f"model yok: {yol}  (KURULUM.md Adım 6'daki wget komutu)")
        self.model = NanoDet(yol)
        self.duz = DuzAlan(duz) if duz and os.path.exists(duz) else None
        if duz and self.duz is None:
            self.get_logger().warn(f"düz alan dosyası yok, düzeltmesiz: {duz}")
        self.tespit = self.create_publisher(Detection2DArray, "kamera/tespitler", 10)
        self.resim = self.create_publisher(CompressedImage, "kamera/tespit_resmi/compressed", qos_profile_sensor_data)
        self.bulunan = self.create_publisher(CompressedImage, "kamera/bulunan/compressed", 10)
        self.create_subscription(CompressedImage, "kamera/image/compressed", self.gelen, qos_profile_sensor_data)
        self.son, self.kosul = None, threading.Condition()
        self.calis = True
        threading.Thread(target=self.isci, daemon=True).start()
        self.get_logger().info(f"model {yol}, eşik {self.esik}, düz alan {'var' if self.duz else 'yok'}, "
                               f"aranan {', '.join(sorted(self.aranan)) or 'yok'}")

    def gelen(self, m):
        with self.kosul:
            self.son = m            # eskisini at: hep en yeni kare
            self.kosul.notify()

    def isci(self):
        while self.calis and rclpy.ok():
            with self.kosul:
                while self.son is None and self.calis:
                    self.kosul.wait(0.5)
                m, self.son = self.son, None
            if m is None:
                continue
            bgr = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                continue
            rgb = bgr[:, :, ::-1]
            if self.duz is not None:
                rgb = self.duz.uygula(rgb)
            if self.cevir:
                rgb = rgb[::-1, ::-1]
            rgb = np.ascontiguousarray(rgb)
            t = time.perf_counter()
            sonuc = self.model.bul(rgb, self.esik)
            ms = (time.perf_counter() - t) * 1000
            self.yayinla(m.header, rgb, sonuc)
            self.get_logger().debug(f"{len(sonuc)} nesne, {ms:.0f} ms")

    def yayinla(self, header, rgb, sonuc):
        dz = Detection2DArray()
        dz.header = header
        for x1, y1, x2, y2, g, c in sonuc:
            d = Detection2D()
            d.header = header
            d.bbox.center.position.x = float((x1 + x2) / 2)
            d.bbox.center.position.y = float((y1 + y2) / 2)
            d.bbox.size_x = float(x2 - x1)
            d.bbox.size_y = float(y2 - y1)
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = COCO_TR[c]
            h.hypothesis.score = float(g)
            d.results.append(h)
            dz.detections.append(d)
        self.tespit.publish(dz)
        bul = [d for d in sonuc if COCO_TR[d[5]] in self.aranan]
        simdi = time.monotonic()
        bulunan_gerek = bool(bul) and simdi - self.son_bulunan >= self.aralik
        if self.resim.get_subscription_count() == 0 and not bulunan_gerek:
            return                   # izleyen yok, aranan da yok: resim çizme
        bgr = np.ascontiguousarray(rgb[:, :, ::-1])
        for x1, y1, x2, y2, g, c in sonuc:
            r = RENKLER[c % len(RENKLER)]
            cv2.rectangle(bgr, (int(x1), int(y1)), (int(x2), int(y2)), r, 2)
            # OpenCV yazı tipi Türkçe harf çizemez: adı ASCII'ye çevir (şişe -> sise)
            cv2.putText(bgr, f"{COCO_TR[c].translate(ASCII)} %{g * 100:.0f}", (int(x1) + 2, max(12, int(y1) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, r, 1, cv2.LINE_AA)
        ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok:
            return
        m = CompressedImage()
        m.header, m.format, m.data = header, "jpeg", jpg.tobytes()
        if self.resim.get_subscription_count():
            self.resim.publish(m)
        if bulunan_gerek:
            self.son_bulunan = simdi
            self.bulunan.publish(m)
            ozet = ", ".join(f"{COCO_TR[c]} %{g * 100:.0f}" for *_, g, c in bul)
            if self.kayit:
                ad = os.path.join(self.kayit, time.strftime("%Y%m%d_%H%M%S") + f"_{int(simdi * 1000) % 1000:03d}.jpg")
                with open(ad, "wb") as f:
                    f.write(m.data)
                ozet += f" -> {ad}"
            self.get_logger().info(f"BULUNDU: {ozet}")


def main():
    rclpy.init()
    n = NesneTani()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.calis = False
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
