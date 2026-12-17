# Kamera planı (ESP32-S3-CAM + OV5640)

Durum: plan. Kamera kartı için henüz firmware yok (2026-12-17).

## Donanım

- Kart: ESP32-S3-CAM (Freenove ESP32-S3-WROOM-CAM ölçüsü, PSRAM'li), kamera **OV5640** (eski belgelerde OV2640 yazıyordu).
- Ana karta J4 üzerinden bağlı: 5V, GND, UART (ana kartta GPIO41 RX / GPIO42 TX, 115200+ baud).
- Kamera kartı kapağın içinde dik duruyor, lens ön duvardaki Ø9 delikten bakıyor (TASARIM.md §4).
- Aynı araçta ana ESP32-S3 üç VL53L0X'i (ön, sol, sağ) ve motorları yönetir. Kamera, pin sayısı yüzünden ana karta takılamaz.

## Görüntü işleme: FOMO

- Model: Edge Impulse FOMO, giriş 96×96 gri ya da RGB, etiketler: `kirmizi_kare`, `mavi_daire`, `yesil_ucgen` ... (simülasyondaki şekillerle aynı adlar).
- Çıktı biçimi simülasyondaki `/kamera/tespitler` ile aynı: etiket, merkez (x, y), en, boy; görüntüye oranla 0–1. Böylece `sekil_bul.py` sonrası (uzaklık, haritaya yerleştirme) değişmeden çalışır.
- Veri seti: hazır bir veri seti/eğitilmiş model kullanılacaksa adresi buraya yazılacak. Yoksa gerçek levhaların OV5640 ile çekilmiş fotoğrafları + Gazebo kamera görüntüleri ile Edge Impulse'ta eğitilir, `Arduino library` olarak dışa aktarılır.

## Veri akışı

1. Kamera kartı JPEG yakalar (OV5640 donanım JPEG, QVGA 320×240).
2. Aynı kare 96×96'ya küçültülüp FOMO'ya verilir.
3. Tespit olursa:
   - Kısa sonuç (etiket, merkez, en, boy, güven) **UART ile ana karta** gider; ana kart bunu mevcut köprüye (`roscar_kopru`) ekler, ROS'ta `/kamera/tespitler` olur.
   - **JPEG kare** ROS 2'ye `sensor_msgs/CompressedImage` olarak (`/kamera/image/compressed`) gönderilir, Raspberry Pi haritaya koyar ve doğrular.

### JPEG'i ROS 2'ye taşıma: iki yol

| | micro-ROS (WiFi/UDP, micro-ROS agent) | Mevcut UDP köprüsü (`roscar_kopru` gibi) |
|---|---|---|
| ROS'ta görünüş | Kart doğrudan düğüm, `CompressedImage` yayınlar | Köprü düğümü JPEG'i alıp `CompressedImage` yayınlar |
| JPEG boyutu (QVGA ~10–20 KB) | Varsayılan MTU küçük; büyük mesaj için reliable stream ve büyük history tamponu ayarı gerekir, yavaş | Parçalara bölüp göndermek kolay, hızlı |
| Ana kartla tutarlılık | Ana kart şu an micro-ROS değil, UDP köprü kullanıyor | Aynı yöntem |

Karar verilecek: ana kart ileride micro-ROS'a geçecekse kamera kartı da micro-ROS ile başlar. Geçmeyecekse UDP köprü daha az sorun çıkarır. Her iki durumda ROS tarafındaki konu adları aynı kalır.

## Yapılacaklar

1. `firmware/roscar_kamera/` PlatformIO projesi: esp32-camera ile OV5640 JPEG yakalama, WiFi'ye gönderme.
2. FOMO modelini (Edge Impulse Arduino kütüphanesi) ekleme, UART'tan tespit gönderme.
3. Ana kart firmware'inde UART1 okuma ve üç VL53L0X'i açma (yan sensörler şu an XSHUT LOW ile kapalı).
4. ROS tarafında `/kamera/image/compressed` ve `/kamera/tespitler` konularını gerçek araçtan yayınlama.
