# RosCar v2 — VL53L0X'lerle (1 ya da 3) dönerek harita (micro-ROS, Wi-Fi)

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
| `roscar_mikroros/` | ESP32-S3 yazılımı (PlatformIO). `-e test`: donanım testi ve ölçüm, `-e roscar`: micro-ROS, `-e roscar_algi`: micro-ROS yalnız kamera + 3 sensör |
| `roscar_mikroros/include/ayarlar.h` | **Tüm sabitler.** "⚠ ÖLÇ" yazanları Adım 3'te bulup buraya yazacaksın |
| `roscar_mikroros/araclar/tarama_ciz.py` | ROS'suz tarama denemesi, Windows'ta çizer |
| `ros2_ws/src/roscar_harita/` | ROS 2 paketi: launch, slam ayarları, RViz görünümü |

---

## Adım 1 — VL53L0X'ler ve kamera bağlantısı

Resimli kablo haritası: `kicad/uretim/kablo_tof_kamera.png` (pin sıraları kartın KiCad dosyasından).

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
**Yan sensörler (isteğe bağlı, 2026-12-17):** sol → **J7**, sağ → **J8** (5'li Dupont, kartta pin 1 arkada):
XSHUT, VIN(3V3), SCL, SDA, GND. Modülün XSHUT ucu bu kez **bağlanır**. Üçü de 0x29 ile açılır; yazılım
açılışta yanları XSHUT (GPIO40 / 39) ile kapatıp sırayla açar ve adres verir: **ön 0x30, sol 0x31, sağ 0x32**.
Hangisi takılıysa o kullanılır; üçü de varsa dönerek tarama 370° yerine ~200° döner. Test yazılımında `i` adresleri,
`m` üç sütun ölçümü gösterir; kabloyu sonradan taktıysan `b` yeniden açar. Yan sensör açılmıyorsa `j`: her yan
sensörün XSHUT telinin ESP'ye ulaşıp ulaşmadığını ve 0x29'da cevap verip vermediğini ayrı ayrı yazar (2026-12-18:
sağ sensörde J8 SHUT ↔ GPIO39 kopukluğunu bu buldu; düzeltilince üçü de açıldı).

**Kamera (J4, 4'lü Dupont, kartta pin 1 ÖNDE):**

| J4 pini | Kamera kartı (Freenove ESP32-S3 CAM) | Not |
|---|---|---|
| 1 · 5V | **5V** (sol sıra, en alt) | Kamera USB'den bilgisayara takılıyken bu teli **takma** (iki 5 V kaynağı) |
| 2 · GND | **GND** (sağ sıra, en alt) | |
| 3 · RX (ESP GPIO41) | **GPIO21** = kamera TX (sağ sıra, alttan 4.) | çapraz: TX → RX |
| 4 · TX (ESP GPIO42) | **GPIO14** = kamera RX (sol sıra, alttan 2.) | |

Sol/sağ: kamera kartına üstten, USB girişleri aşağıda bakınca. GPIO14 / GPIO21 boş pinler ✔ Freenove
"ESP32-S3 Pinout.pdf" (kamera, SD kart, PSRAM kullanmıyor). Kartın TX/RX yazılı pinleri (GPIO43/44) kullanılmaz:
CH343 USB-seri çipine bağlılar. Kamerada `kamera/kamera_seri` (2026-12-17 sürümü) yüklü olmalı:
ana kart açılınca Wi-Fi ağ adını/şifresini kameraya UART'tan yollar, kamera aynı ağa katılır ve görüntüyü
`http://<kamera IP>:81/stream` adresinden verir. Test yazılımında `c` kamera durumunu ve IP'sini gösterir.

Wi-Fi'siz de kare alınabilir: test yazılımında `f` tek kare, `f+` sürekli, `f-` dur. Kamera kareyi J4'ten
(921600 baud) ana karta yollar, ana kart USB'ye aynı "RCAM" biçiminde aktarır; bilgisayardaki
`roscar_kamera` paketinin kare çözücüsü (`kaynak.py`, RcamCozucu) bu biçimi okur. ⚠ ROS düğümü bunu henüz
kullanamıyor: launch dosyasında `baud` ayarı yok ve düğüm açılışta `f+` yollamıyor (eklenmedi). Ana kartın USB'si 115200 olduğu için yalnız ~2 kare/s gelir (2026-12-18 ölçüldü: 20 s'de 41 kare);
akıcı görüntü için Wi-Fi akışı kullanılır. ⚠ Kamera J4'ten beslenmek için J5'e 5 V gerekir (W1 köprüsü çıkarıldı).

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

Kart DevKitC'nin **UART** yazılı USB girişinden takılı olsun. Yalnız **USB** yazılı (doğal) girişten takılıysa
(Windows'ta "USB Seri Cihaz", 303A:1001) yükleme yine olur ama `test` çıktısı görünmez: onun yerine
`pio run -e test_usb -t upload` kullan. Kamera kartı başka bir COM'da; hangisi olduğunu `pio device list` gösterir,
gerekirse `--upload-port COM5` ekle.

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

## Ubuntu'da yalnız kamera + 3 VL53L0X (ROS 2 Jazzy, motorsuz) — 2026-12-18

Kartta denendi (2026-12-18, `test` yazılımı): üç VL53L0X açılıyor (ön 0x30, sol 0x31, sağ 0x32) ve kararlı ölçüyor;
kamera J4'ten ana kartla iki yönde konuşuyor, ana kartın verdiği Wi-Fi'ye katılıp IP alıyor; ana kart `f` ile
kameradan kare çekebiliyor. **ROS 2 tarafı Ubuntu'da hiç çalıştırılmadı** (aşağıdaki her adım ilk kez denenecek).

**Donanım düzeni**

| Parça | Bağlantı |
|---|---|
| Ön VL53L0X | J1 (adres yazılımla 0x30) |
| Sol / sağ VL53L0X (TOF200C) | J7 / J8: XSHUT→SHUT, 3V3→VIN, SCL, SDA, GND; INT boş. Modül üstündeki yazıya göre tak |
| Kamera (Freenove ESP32-S3 CAM) | J4: kamera **GPIO21 (TX) → J4-3**, kamera **GPIO14 (RX) ← J4-4**, GND; 5V aşağıya bak |
| Ana ESP | Ubuntu'ya USB (yalnız yükleme ve seri izleme için; ROS bağlantısı Wi-Fi'den) |

Kameranın beslemesi — **iki yoldan yalnız biri**:
- **Kameranın kendi USB'si** (CH343 girişi): J4'ün **5V teli çıkarılmış** olmalı. Takılı kalırsa kameranın USB'si
  karttaki 5 V hattını (motor sürücü, kondansatörler) besler.
- **Pil J5'te, SW1 kapalı**: J4'ün 5V teli takılı, kameranın USB'si çıkarılmış.

Ana ESP'nin 5V pini karttaki 5 V hattına bağlı değil (W1 köprüsü çıkarıldı, 2026-12-18): yalnız ana ESP'nin USB'si
takılıyken J4'te 5 V **yoktur**. Bu yüzden ana ESP'nin USB'si ile pil aynı anda takılabilir.

**1. Wi-Fi dosyası** (`roscar_mikroros/include/wifi_bilgi.h`; `.gitignore`'da, GitHub'a gitmez)

`wifi_bilgi_ornek.h`'yi `wifi_bilgi.h` adıyla kopyala ve doldur:
- `WIFI_ADI` / `WIFI_SIFRE`: Ubuntu bilgisayarının bağlı olduğu ağ, **2,4 GHz** (ESP32 5 GHz'e bağlanamaz;
  modemin iki bandı aynı addaysa genelde sorun olmaz, ayrı adlıysa 2,4 GHz olanı yaz).
- `AJAN_IP`: Ubuntu'nun IP'si virgülle, ör. `#define AJAN_IP 192, 168, 1, 34` (`hostname -I`).

Ana kart bu ağın adını/şifresini kameraya J4'ten yollar; kamera da aynı ağa katılır (kameraya ayrı dosya gerekmez).

**2. Yazılımlar**

```bash
pip install --user --break-system-packages platformio
cd roscar_v2/yazilim/roscar_mikroros
pio run -e roscar_algi -t upload --upload-port /dev/ttyACM0     # ana ESP (port: ls /dev/ttyACM* /dev/ttyUSB*)
pio device monitor                                              # "Wi-Fi bağlı, robotun IP'si ..." görülmeli
```

`roscar_algi` = `roscar` yazılımının motor ayarları ölçülmeden derlenen hali: kamera, üç mesafe ve `/kamera/url`
yayınlanır; `/cmd_vel` ve `/tara` yok sayılır, `/scan` gelmez. İlk derleme micro-ROS'u kaynaktan kurar (10–20 dk).

Kamera kartında 2026-12-18 `kamera_seri` yüklü (J4 921600 baud, `F` ile kare, durum satırı). Yeniden yüklemek
gerekirse Arduino IDE / arduino-cli, kart `esp32:esp32:esp32s3`, `PSRAM=opi, FlashSize=16M,
PartitionScheme=app3M_fat9M_16MB, CDCOnBoot=default` (robotta bu; `cdc` ile derlenen sürüm USB'siz ana karta satır
yollamadı ⚠ sebebi doğrulanmadı).

**3. ROS 2 paketleri** (Adım 5 ve Adım 6'daki `apt`/`pip`/model kurulumu, sonra)

```bash
cd ~/ros2_ws && colcon build && source install/setup.bash
```

**4. Çalıştır** (her terminalde önce `source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash`)

```bash
# 1) micro-ROS ajanı: ana ESP buna bağlanır (seri monitörde "ROS 2 ajanına bağlandı")
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v4

# 2) mesafeler (m; sensor_msgs/Range, 10 Hz) ve kamera adresi
ros2 topic echo /mesafe          # ön
ros2 topic echo /mesafe_sol
ros2 topic echo /mesafe_sag
ros2 topic echo --once /kamera/url     # ör. data: http://192.168.1.57:81/stream

# 3) kamera + nesne tanıma; yalnız bardak görülünce resim yayınla ve klasöre kaydet
ros2 launch roscar_kamera kamera.launch.py kaynak:=http url:=http://<kamera IP>:81/stream \
     aranan:=bardak kayit:=~/roscar_bulunan
ros2 run rqt_image_view rqt_image_view /kamera/bulunan/compressed       # yalnız bardak resimleri
ros2 run rqt_image_view rqt_image_view /kamera/tespit_resmi/compressed  # bütün tespitler, canlı
```

| Konu | Mesaj | Ne |
|---|---|---|
| `/mesafe`, `/mesafe_sol`, `/mesafe_sag` | `sensor_msgs/Range` | ön / sol / sağ VL53L0X, metre; çerçeve `tof_on_link` / `tof_sol_link` / `tof_sag_link` |
| `/kamera/url` | `std_msgs/String` | kameranın akış adresi (2 s'de bir) |
| `/kamera/image/compressed` | `sensor_msgs/CompressedImage` | kamera kareleri (JPEG, 320×240) |
| `/kamera/tespitler` | `vision_msgs/Detection2DArray` | her karedeki nesneler; `class_id` Türkçe ad (ör. `bardak`) |
| `/kamera/bulunan/compressed` | `sensor_msgs/CompressedImage` | yalnız `aranan` türü görülünce kutulu JPEG, en sık `aralik_s` (2 s) |
| `/pil` | `std_msgs/Float32` | pil gerilimi (pil takılı değilse 0) |

- `aranan:=bardak,şişe` gibi virgülle birden çok tür verilebilir; adlar `roscar_kamera/nanodet.py` içindeki `COCO_TR`
  listesinden (yanlış ad yazılırsa düğüm açılışta söyler). Her bulunuşta terminale `BULUNDU: bardak %80 -> <dosya>`.
- Tek seferlik bakış (ROS'suz): tarayıcıda `http://<kamera IP>:81` (canlı) ya da `:81/jpg` (tek kare).
- Kamerayı kendi USB'siyle Ubuntu'ya takarsan (5V teli çıkarılmış) Wi-Fi'siz de olur:
  `ros2 launch roscar_kamera kamera.launch.py port:=/dev/ttyACM1 aranan:=bardak` (CH343 girişi, 2 Mbaud;
  hangi `ttyACM` olduğu `ls /dev/serial/by-id/` ile görülür).

⚠ Doğrulanmamış (ilk Ubuntu denemesinde bakılacak):
- `roscar_algi` / `roscar` hiç derlenmedi (micro-ROS bu Windows bilgisayarda derlenemiyor).
- Kameranın ev ağına katılması: 2026-12-18'de yalnız ana kartın kendi ağına (`web` yazılımı) katıldı; dosyadaki eski
  ev ağı çevrede yoktu. Seri monitörde `Kamera: bağlı ... Wi-Fi bagli, IP ...` görülmeli. `baglaniyor(1,..)` =
  ağ bulunamadı (ad yanlış / 5 GHz), `(4,..)` = bağlanamadı (şifre?).
- Görülen hız: Wi-Fi akışında ~11 kare/s bekleniyor, ölçülmedi. Bardak tanıma güveni düşük çıktı (%45; görüntü yan
  dönük ve morumsu, beyaz ayarı kapalı): kamerayı dik tut, gerekirse `esik:=0.3`.
- Kamera J4'ten pille beslenince Wi-Fi açılışında besleme çöküyor mu (daha önce USB'den ortak beslemede çökmüştü).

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

**a) USB kablosuyla (masada, önerilen ilk deneme).** Kamerada `kamera/kamera_seri` yüklü olmalı. 2026-12-18'den
beri kartta `CDCOnBoot=default` ile derlenmiş hali var: kareleri kartın **CH343 ("UART")** USB girişinden 2 Mbaud
yollar. O girişi Ubuntu'ya tak; port `ls /dev/serial/by-id/` ile görülür (genelde `/dev/ttyACM0`). Bu sırada J4'ün
5V telini çıkar.

```bash
ros2 launch roscar_kamera kamera.launch.py                     # port:=/dev/ttyACM1 gerekirse
ros2 run rqt_image_view rqt_image_view /kamera/tespit_resmi/compressed     # ikinci terminal
ros2 topic echo /kamera/tespitler                              # üçüncü terminal
ros2 topic hz /kamera/image/compressed                         # ~11 olmalı
```

**b) Wi-Fi ile (robot gezerken).** Kamera J4'e takılı ve `kamera_seri` (2026-12-17) yüklüyse ana kart ona
kendi Wi-Fi bilgisini yollar; ayrı şifre dosyası gerekmez. Ana kartta `roscar` yazılımı çalışırken adres
`/kamera/url` konusunda yayınlanır:

```bash
ros2 topic echo --once /kamera/url        # ör. data: http://192.168.1.57:81/stream
```

```bash
ros2 launch roscar_kamera kamera.launch.py kaynak:=http url:=http://<kamera IP>:81/stream
```

Seçenekler: `esik:=0.3` (daha çok, daha az emin tespit) · `cevir:=true` (kamera ters) · `tani:=false` (yalnız
görüntü) · `duz_alan:=<yol>/kalibrasyon/duz_alan.npz` (mercek kenarı düzeltmesi, `kamera/araclar/duz_alan_kalibre.py`).

Bilgisayarda ROS'suz test: paket klasöründe `python3 -m pytest test` (seri çerçeve ve Wi-Fi akış okuyucu).

⚠ Bu adımda doğrulanmamış:
- Düğümler ROS'ta hiç çalıştırılmadı (Windows'ta ROS yok). ROS'suz parçalar denendi: seri okuyucu gerçek kamerayla
  (45 kare / 4 s), model 20 ms / kare, Wi-Fi okuyucu `CameraWebServer` biçiminde sahte akışla (`test/`).
- Ana kartla UART bağlantısı 2026-12-18'de kartta denendi (iki yön, 921600 baud, `f` ile kare); Wi-Fi akışı ana
  kartın kendi ağında IP aldı, ev ağında ve ROS'ta denenmedi.
  Eski `CameraWebServer`'da 2026-12-16 kalibrasyonu yok; artık gerekmiyor.
- `roscar` (micro-ROS) yazılımındaki yan sensör ve `/kamera/url` eklemeleri bu bilgisayarda derlenemedi
  (micro-ROS kütüphanesi Ubuntu'da derlenecek). `test` / `test_usb` / `web` derlendi.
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
