"""NanoDet-Plus nesne bulucu (COCO, 80 tür) ve düz alan düzeltmesi. ROS'a bağlı değil.

Model: OpenCV model deposu, Apache-2.0. Depoya eklenmez; indirme adresi KURULUM.md'de (Adım 6).
Kaynak: roscar_v2/kamera/nesne_tani.py ile aynı çözüm (orada Windows'ta canlı denendi, 2026-12-16).
"""
import numpy as np
import cv2
import onnxruntime as ort

COCO_TR = ["insan", "bisiklet", "araba", "motosiklet", "uçak", "otobüs", "tren", "kamyon", "tekne", "trafik ışığı",
           "yangın musluğu", "dur levhası", "parkmetre", "bank", "kuş", "kedi", "köpek", "at", "koyun", "inek",
           "fil", "ayı", "zebra", "zürafa", "sırt çantası", "şemsiye", "el çantası", "kravat", "valiz", "frizbi",
           "kayak", "snowboard", "top", "uçurtma", "beyzbol sopası", "beyzbol eldiveni", "kaykay", "sörf tahtası",
           "tenis raketi", "şişe", "kadeh", "bardak", "çatal", "bıçak", "kaşık", "kase", "muz", "elma",
           "sandviç", "portakal", "brokoli", "havuç", "sosisli", "pizza", "çörek", "pasta", "sandalye", "kanepe",
           "saksı bitkisi", "yatak", "masa", "tuvalet", "televizyon/monitör", "dizüstü", "fare", "kumanda", "klavye",
           "cep telefonu", "mikrodalga", "fırın", "tost makinesi", "lavabo", "buzdolabı", "kitap", "saat", "vazo",
           "makas", "oyuncak ayı", "saç kurutma", "diş fırçası"]


class NanoDet:
    """NanoDet-Plus çözümü (OpenCV model deposundaki nanodet.py'nin onnxruntime ile sadeleştirilmiş hali)."""
    BOY = 416
    ADIMLAR = (8, 16, 32)
    REG = 7

    def __init__(self, yol):
        so = ort.SessionOptions(); so.log_severity_level = 3          # model dosyasındaki zararsız uyarıları gizle
        self.s = ort.InferenceSession(yol, so, providers=["CPUExecutionProvider"])
        self.giris = self.s.get_inputs()[0].name
        cikis = {o.name: o.shape for o in self.s.get_outputs()}
        # her adım için (sınıf çıkışı [N,80], kutu çıkışı [N,32]) çifti, N = (416/adım)^2
        self.ciftler = []
        for a in self.ADIMLAR:
            n = (self.BOY // a) ** 2
            c = [k for k, sh in cikis.items() if sh[1] == n and sh[2] == 80][0]
            b = [k for k, sh in cikis.items() if sh[1] == n and sh[2] == 4 * (self.REG + 1)][0]
            g = np.arange(self.BOY // a) * a + 0.5 * (a - 1)
            xv, yv = np.meshgrid(g, g)
            self.ciftler.append((a, c, b, np.column_stack([xv.ravel(), yv.ravel()])))
        self.ortalama = np.array([103.53, 116.28, 123.675], np.float32)
        self.sapma = np.array([57.375, 57.12, 58.395], np.float32)

    def bul(self, rgb, esik=0.4):
        """rgb: HxWx3 uint8. Dönüş: [(x1,y1,x2,y2,güven,sınıf)] görüntü pikselinde."""
        h, w = rgb.shape[:2]
        k = self.BOY / max(w, h)
        nw, nh = int(round(w * k)), int(round(h * k))
        tuval = np.zeros((self.BOY, self.BOY, 3), np.float32)
        tuval[:nh, :nw] = cv2.resize(rgb[:, :, ::-1], (nw, nh)).astype(np.float32)   # BGR, sol üste yasla
        x = ((tuval - self.ortalama) / self.sapma).transpose(2, 0, 1)[None]
        out = dict(zip([o.name for o in self.s.get_outputs()], self.s.run(None, {self.giris: x})))
        kutular, puanlar = [], []
        for a, c, b, merk in self.ciftler:
            p = out[c][0]
            d = out[b][0].reshape(-1, self.REG + 1)
            d = np.exp(d - d.max(1, keepdims=True)); d /= d.sum(1, keepdims=True)
            d = (d @ np.arange(self.REG + 1)).reshape(-1, 4) * a
            kutular.append(np.column_stack([merk[:, 0] - d[:, 0], merk[:, 1] - d[:, 1],
                                            merk[:, 0] + d[:, 2], merk[:, 1] + d[:, 3]]))
            puanlar.append(p)
        kutular = np.concatenate(kutular) / k
        puanlar = np.concatenate(puanlar)
        sinif = puanlar.argmax(1); guven = puanlar.max(1)
        sec = guven >= esik
        if not sec.any():
            return []
        kb, gv, sn = kutular[sec], guven[sec], sinif[sec]
        xywh = np.column_stack([kb[:, :2], kb[:, 2:] - kb[:, :2]]).tolist()
        idx = cv2.dnn.NMSBoxes(xywh, gv.tolist(), esik, 0.6)
        return [(*np.clip(kb[i], 0, [w, h, w, h]), float(gv[i]), int(sn[i])) for i in np.array(idx).ravel()]


class DuzAlan:
    """roscar_v2/kamera/kalibrasyon/duz_alan.npz: kanal başına kaba kazanç haritası (araclar/duz_alan_kalibre.py).
    Görüntü RGB, harita sensör yönünde (görüntü çevrilmeden önce uygulanır)."""
    def __init__(self, yol):
        d = np.load(yol)
        self.kaz, self.tarih, self.harita = d["kazanc"], str(d["tarih"]), {}

    def uygula(self, rgb):
        h, w = rgb.shape[:2]
        if (w, h) not in self.harita:
            self.harita[(w, h)] = cv2.resize(self.kaz, (w, h), interpolation=cv2.INTER_CUBIC)
        return np.clip(rgb.astype(np.float32) * self.harita[(w, h)], 0, 255).astype(np.uint8)
