# RosCar v2 — tek VL53L0X ile dönerek harita (micro-ROS, Wi-Fi)

Robot bir yerde durur, yerinde ~370° döner. Dönerken önündeki VL53L0X'in her ölçümünü o anki yönle
(LSM6DS3 gyro) eşleyip 360°'lik bir "lazer taraması" (`/scan`) yapar. Bilgisayardaki `slam_toolbox`
bu taramaları enkoder+gyro odometrisiyle birleştirip labirentin haritasını çizer.

```
ESP32-S3 (roscar_mikroros)  ──Wi-Fi/UDP 8888──>  micro-ROS ajanı ──> ROS 2 Jazzy (Ubuntu)
  /scan  /odom  /mesafe  /pil                                      odom_tf, slam_toolbox, RViz
  <- /cmd_vel  /tara                                                teleop_twist_keyboard
```

| Klasör | Ne |
|---|---|
| `roscar_mikroros/` | ESP32-S3 yazılımı (PlatformIO). `-e test`: donanım testi ve ölçüm, `-e roscar`: micro-ROS |
| `roscar_mikroros/include/ayarlar.h` | **Tüm sabitler.** "⚠ ÖLÇ" yazanları Adım 3'te bulup buraya yazacaksın |
| `roscar_mikroros/araclar/tarama_ciz.py` | ROS'suz tarama denemesi, Windows'ta çizer |
| `ros2_ws/src/roscar_harita/` | ROS 2 paketi: launch, slam ayarları, RViz görünümü |

---

## Adım 1 — VL53L0X bağlantısı (tek sensör)

Sensör **ön** yuvaya, kartta **J1**'e (VL53L0X ön, 4'lü Dupont) takılır. LSM6DS3 ile aynı I2C hattını paylaşır.

| VL53L0X modül pini | Kart / ESP32-S3 | Not |
|---|---|---|
| **VIN** (VCC) | **3V3** | **5 V verme.** Çipin besleme mutlak sınırı 3,6 V ✔ VL53L0X_ST.pdf s.22 Tablo 6 (TASARIM §6) |
| **GND** | GND | |
| **SCL** | **GPIO48** | `Wire.begin(47, 48)` |
| **SDA** | **GPIO47** | |
| XSHUT | boş | ⚠ Modülde XSHUT'ı VIN'e çeken direnç olmalı (çoğu modülde var, seninkinde doğrulanmadı). Sensör bulunamazsa: güç açıkken XSHUT ile GND arasını ölç, ~3,3 V değilse XSHUT'ı VIN'e bağla |
| GPIO1 / INT | boş | kullanılmıyor |

Kart yerine breadboard'la deniyorsan aynı GPIO'lar. LSM6DS3: 3V3, GND, SCL→48, SDA→47, CS→3V3, SA0→GND (adres 0x6A).
Yan yuvalar (J7/J8) boş kalır; yazılım XSHUT_L/R (GPIO40/39) uçlarını LOW tutar, oraya sensör takılıysa kapalı kalır.

Sensörün yeri yazılımda: dönme merkezinin (iki teker ekseninin ortası) **5,2 cm önünde, 4,7 cm yukarıda** (`TOF_X_M`, `TOF_Z_M`).
Kapağı farklı bastıysan cetvelle ölç ve `ayarlar.h`'de düzelt.

---

## Adım 2 — PlatformIO

Windows'ta VS Code + PlatformIO eklentisi, ya da komut satırı (`pio`). Bu bilgisayarda kurulu:
`C:\Users\<sen>\.platformio\penv\Scripts\pio.exe`.

```
cd roscar_v2\yazilim\roscar_mikroros
pio run -e test -t upload
pio device monitor
```

Kart DevKitC'nin **UART** yazılı USB girişinden takılı olsun. Kamera kartı başka bir COM'da; hangisi olduğunu
`pio device list` gösterir, gerekirse `--upload-port COM5` ekle.

---

## Adım 3 — Ölç ve `ayarlar.h`'ye yaz (test yazılımı)

Motorunun etiketi (devir/dakika, dişli oranı) bilinmiyor; enkoderin teker başına kaç darbe saydığı da bilinmiyor.
Bunlar olmadan hız ve yol hesaplanamaz, bu yüzden **ROS yazılımı bu değerler 0 iken bilerek derlenmez.**
Seri monitörde (115200) sırayla:

| Sıra | Komut | Ne yap | Sonucu nereye yaz |
|---|---|---|---|
| 1 | `i` | 0x29 (VL53L0X) ve 0x6A (LSM6DS3) görünmeli | — |
| 2 | `m` | Elini 10 cm'ye tut: ~100 mm | — |
| 3 | `g` | Aracı yukarıdan bakınca **saat yönü tersine** 90° çevir: ~+90 olmalı | -90 ise `GYRO_Z_ISARET = -1.0f` |
| 4 | `s` / `d` | Sol / sağ motor 1 s döner. Teker aracı **ileri** götürecek yönde mi? | Değilse `SOL/SAG_MOTOR_TERS = true` |
| 5 | aynı | İleri dönerken enkoder sayısı **artıyor** mu? | Azalıyorsa `SOL/SAG_ENK_TERS = true` |
| 6 | `e` | Tekere bant yapıştır, elle ileri **tam 10 tur** çevir | `ENKODER_DARBE_TUR` = sayı / 10 |
| 7 | `h` | **Aracı havaya kaldır.** İki motor %100 | Yazdığı `TEKER_MAKS_HIZ` |
| 8 | `r` | Araç yerde. Tekerin kıpırdadığı PWM | `MOTOR_OLU_BOLGE` (büyük olanı) |

Her değişiklikten sonra `pio run -e test -t upload` ile yeniden yükle.

Sonra ince ayar (araç yerde):
- `v 0.1 0 3` → 30 cm ileri gider. Cetvelle ölç, `y <cm>` yaz → `TEKER_CAP_M` önerisi.
- `n 3` → gyro ile 3 tur döner. Başladığı yönden kaç derece fazla (+) / eksik (−) döndü? `x <derece>` → `GYRO_OLCEK`
  ve `TEKER_ARASI_M` önerisi. Dönüş doğru değilse harita bükülür; bu adım önemli.

Son olarak ROS'suz tarama: seri monitörü kapat,
```
python -X utf8 araclar\tarama_ciz.py COM5
```
Aracı bir kutunun / labirent hücresinin ortasına koy, **t**. Kırmızı noktalar duvarları çizmeli, ön yukarıda.
Duvar bükük ya da iki kat görünüyorsa dönüş kalibrasyonunu (n / x) tekrarla.

---

## Ara adım — Wi-Fi ile tarayıcıdan sürme (ROS gerekmez)

Ölçümler bitmeden de aracı bilgisayardan ya da telefondan sürmek için `web` yazılımı kullanılır. Bu yazılım PWM'i doğrudan verir, hız denetimi yapmaz.

```powershell
pio run -e web -t upload
```

1. Yükledikten sonra **USB'yi çıkar** ve kartı **J5'ten 5 V ile besle** (SW1 açık). USB beslemesi Wi-Fi açılırken yetmiyor: kart BROWNOUT / POWERON ile sürekli yeniden başlıyor (görüldü 2026-12-09). DevKitC kılavuzu da USB ile 5V pininden beslemeyi birbirini dışlayan seçenekler olarak sayıyor.
2. Bilgisayarın Wi-Fi listesinde **RosCar-v2** ağına bağlan. Şifre `roscar2026`; değiştirmek istersen `src/web/main.cpp` içindeki `AP_SIFRE`.
3. Tarayıcıda **http://192.168.4.1** adresini aç.
4. Sürmek için düğmeleri basılı tut ya da W A S D / ok tuşlarını kullan; boşluk tuşu durdurur. Hız ve dönüş hızı çubuklarla ayarlanır. Sayfada ön mesafe, enkoderler, gyro yönü ve pil görünür.
5. Güvenlik önlemleri:
   - 0,4 s komut gelmezse araç durur.
   - Önde 6 cm'den yakın engel varsa ileri gitmez.
   - Hız rampalıdır, ani değişmez.

İleri tuşunda araç geri gidiyorsa `ayarlar.h` içinde o tarafın `*_MOTOR_TERS` değerini `true` yap ve yeniden yükle.

---

## Adım 4 — Wi-Fi ve micro-ROS yazılımı

1. `include/wifi_bilgi_ornek.h` → aynı klasöre **`wifi_bilgi.h`** adıyla kopyala, Wi-Fi adı/şifresi ve ROS 2 bilgisayarının
   IP'sini (`hostname -I`) yaz. Bu dosya `.gitignore`'da, GitHub'a gitmez. ESP32 yalnız 2,4 GHz ağa bağlanır.
2. `pio run -e roscar -t upload`

⚠ **micro-ROS kütüphanesi bu Windows bilgisayarda henüz derlenmedi.** `micro_ros_platformio` ilk derlemede micro-ROS'u
kaynaktan kurar (git, cmake, Python; 10–20 dk) ve resmi olarak yalnız Linux/macOS'ta destekleniyor. Bu yüzden
`-e roscar`'ı **Ubuntu bilgisayarında** derleyip yüklemen önerilir (aynı klasör, `pip install platformio`, kartı
Ubuntu'ya tak). Windows'ta denemek istersen PlatformIO'nun cmake'i PATH'te olmalı:
`$env:PATH = "$env:USERPROFILE\.platformio\packages\tool-cmake\bin;" + $env:PATH`. Test yazılımı (`-e test`)
Windows'ta derlendi (2026-12-08).

Seri monitörde: `Wi-Fi bağlı, robotun IP'si ...` → ajan çalışınca `ROS 2 ajanına bağlandı`.
Bağlanınca araç durup **ilk taramayı kendiliğinden** yapar (yerinde döner).

---

## Adım 5 — Ubuntu 24.04 + ROS 2 Jazzy tarafı

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard ros-jazzy-nav2-map-server docker.io
sudo usermod -aG docker $USER      # bir kez; sonra oturumu kapat-aç

# roscar_v2/yazilim/ros2_ws klasörünü Ubuntu'ya kopyala
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Çalıştır (üç terminal, her birinde önce `source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash`):

```bash
# 1) micro-ROS ajanı (robot buna bağlanır)
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v4
# 2) harita: odom->TF, slam_toolbox, RViz
ros2 launch roscar_harita harita.launch.py
# 3) klavyeyle sür (yavaş başla)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.08 -p turn:=0.8
```

Kullanım:
- Klavyeyle bir hücre ilerle, bırak. Araç durduktan **1 s sonra**, son taramadan beri ≥ 12 cm gittiyse
  **kendiliğinden tarar** (`OTOMATIK_TARAMA`). Tarama ~13 s; bu sırada sürüş komutu gelirse tarama bırakılır.
- Elle tarama: `ros2 topic pub --once /tara std_msgs/msg/Empty "{}"`
- Önde 6 cm'den yakın duvar varsa ileri komut yok sayılır (dönebilirsin).
- Kontrol: `ros2 topic hz /odom` (~20), `ros2 topic echo /pil`, `ros2 topic echo /scan --once`.
- Haritayı kaydet: `ros2 run nav2_map_server map_saver_cli -f ~/labirent`

---

## Adım 6 — Kamera ROS'a (paket `roscar_kamera`, 2026-12-16)

Kamera kartı (Freenove ESP32-S3, OV5640) JPEG üretir; düğüm kareleri **yeniden sıkıştırmadan** yayınlar.

| Konu | Mesaj | Ne |
|---|---|---|
| `/kamera/image/compressed` | `sensor_msgs/CompressedImage` (`jpeg`) | 320×240, ~11 kare/s (USB'de ölçüldü) |
| `/kamera/tespitler` | `vision_msgs/Detection2DArray` | hazır model (NanoDet, COCO 80 tür); `class_id` Türkçe ad, kutu piksel |
| `/kamera/tespit_resmi/compressed` | `sensor_msgs/CompressedImage` | kutular çizili; yalnız izleyen varsa üretilir |

Kurulum (bir kez):

```bash
sudo apt install ros-jazzy-vision-msgs ros-jazzy-rqt-image-view python3-opencv python3-serial python3-numpy
pip install --user --break-system-packages onnxruntime      # apt'ta yok
sudo usermod -aG dialout $USER                                # seri port izni; sonra oturumu kapat-aç
# hazır model (3,8 MB, OpenCV model deposu, Apache-2.0; depoya eklenmez)
mkdir -p ~/roscar_modeller && wget -O ~/roscar_modeller/nanodet_2022nov.onnx \
  https://huggingface.co/opencv/object_detection_nanodet/resolve/main/object_detection_nanodet_2022nov.onnx
cd ~/ros2_ws && colcon build --packages-select roscar_kamera && source install/setup.bash
```

**a) USB kablosuyla (masada, önerilen ilk deneme).** Kamerada `kamera/kamera_seri` yüklü olmalı
(`CDCOnBoot=cdc` ile derlenmiş hali kartın doğal USB portundan yollar; şu an kartta bu var). Kartın **doğal USB**
girişini Ubuntu'ya tak; port `/dev/ttyACM0` olur (`ls /dev/ttyACM*`).

```bash
ros2 launch roscar_kamera kamera.launch.py                     # port:=/dev/ttyACM1 gerekirse
ros2 run rqt_image_view rqt_image_view /kamera/tespit_resmi/compressed     # ikinci terminal
ros2 topic echo /kamera/tespitler                              # üçüncü terminal
ros2 topic hz /kamera/image/compressed                         # ~11 olmalı
```

**b) Wi-Fi ile (robot gezerken).** Kameraya `kamera/CameraWebServer` yükle (`wifi_bilgi.h`'yi doldur, aynı ağ);
seri monitörde yazan IP ile:

```bash
ros2 launch roscar_kamera kamera.launch.py kaynak:=http url:=http://<kamera IP>:81/stream
```

Seçenekler: `esik:=0.3` (daha çok, daha az emin tespit) · `cevir:=true` (kamera ters) · `tani:=false` (yalnız
görüntü) · `duz_alan:=<yol>/kalibrasyon/duz_alan.npz` (mercek kenarı düzeltmesi, `kamera/araclar/duz_alan_kalibre.py`).

Bilgisayarda ROS'suz test: paket klasöründe `python3 -m pytest test` (seri çerçeve ve Wi-Fi akış okuyucu).

⚠ Bu adımda doğrulanmamış:
- Düğümler ROS'ta hiç çalıştırılmadı (Windows'ta ROS yok). ROS'suz parçalar denendi: seri okuyucu gerçek kamerayla
  (45 kare / 4 s), model 20 ms / kare, Wi-Fi okuyucu `CameraWebServer` biçiminde sahte akışla (`test/`).
- `CameraWebServer` (Wi-Fi) yazılımında 2026-12-16 beyaz dengesi ve yazılım pozlaması **yok**; yalnız
  `kamera_seri`'de var. Wi-Fi'de renk kayık ve parlaklık titrek olabilir.
- Hazır model labirent şekil kartlarını (daire/üçgen/kare/artı) tanımaz; onlar FOMO işi (`kamera/FOMO_REHBER.md`).

---

## Bilinen sınırlar ve sorunlar

- **VL53L0X 25° geniş bakar** ✔ VL53L0X_ST.pdf s.25. Gerçek bir lazer gibi ince bir ışın değil: köşeler yuvarlak,
  kapı açıklıkları dar görünür (20 cm'de ~9 cm daralma). Labirent hücresi bundan büyükse harita yine okunur.
- Varsayılan kipte güvenilir menzil **1,2 m** ✔ s.28 Tablo 13; ötesi "boş" sayılır.
- Bir tarama ~13 s sürer: harita yavaş dolar, bu yöntemin doğası.
- Harita kayıyor/zıplıyorsa: önce dönüş kalibrasyonu (Adım 3 `n`/`x`), sonra `config/slam.yaml`'da
  `use_scan_matching: false`.
- `/scan` gelmiyor ama `/odom` geliyor: seri monitörde `TARAMA ... YAYINLANAMADI` yazıyorsa mesaj micro-ROS
  tamponuna sığmamıştır; `TARAMA_DILIM`'i 120'ye indir.
- Sensör bulunamadı (`i`'de 0x29 yok): VIN 3V3 mü, SDA/SCL yer değiştirmiş mi, XSHUT (Adım 1).

## ⚠ Doğrulanmamış / ölçülecek
| Ne | Neden |
|---|---|
| `ENKODER_DARBE_TUR`, `TEKER_MAKS_HIZ`, `MOTOR_OLU_BOLGE`, motor/enkoder yönleri, `GYRO_Z_ISARET` | Motor etiketi ve kablo yönü bilinmiyor → Adım 3 |
| `TEKER_CAP_M` 34 mm, `TEKER_ARASI_M` 83 mm, `TOF_X_M` 52 mm | CAD ve satıcı ölçüsü → Adım 3 ince ayar, cetvel |
| micro-ROS derlemesi (`-e roscar`), ESP32-S3'te Wi-Fi taşıması | Bu bilgisayarda derlenemedi; micro_ros_platformio README'si wifi'yi esp32dev için listeliyor, S3 için yazmıyor |
| `nav_msgs` (Odometry) micro-ROS derlemesinde var mı | Varsayılan paket listesi README'de yazmıyor; ilk Ubuntu derlemesinde görülecek |
| XSHUT çekme direnci | Modülün şeması elde yok (`datasheets/VL53L0X_Pololu_tasiyici_sema.pdf` aslında Pololu **enkoder kiti** şeması) |
| TB6612 doğruluk tablosu (H/H = fren) | TB6612 datasheet'i kütüphanede yok; yön zaten Adım 3'te sınanıyor |
