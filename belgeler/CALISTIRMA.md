# Gerçek araçta haritalama + bardak bulma (Ubuntu, ROS 2 Jazzy) — 2026-12-18

Yol: kalibre edilmiş **`firmware/roscar_wifi`** (UDP köprü) + `roscar_sim/gercek.launch.py`. Araç labirenti üç
VL53L0X ile gezip haritasını çıkarır; kameradaki görüntü bilgisayarda NanoDet ile taranır, **bardak** görülünce
haritaya işaretlenir ve araç durur.

```
ana kart (roscar_wifi) ──Wi-Fi/UDP──> roscar_kopru ──> /odom /imu /vl53l0x{,_sol,_sag}/scan ──> haritalama, kesif
   │ J4 UART: Wi-Fi adı/şifresi ──> kamera kartı ──Wi-Fi :81/stream──> kamera_yayin ──> nesne_tani ──> nesne_konum
   └ kamera IP'si ──UDP "U,..."──> roscar_kopru ──> /kamera/url ─┘                         (/nesne_bulundu → kesif durur)
```

⚠ 2026-12-18'de yazıldı, araçta **henüz denenmedi**. Firmware ESP32 derleyicisiyle sözdizimi denetiminden geçti,
köprünün yeni telemetri ayrıştırması sahte paketlerle denendi. ROS düğümleri ROS'lu makinede ilk kez çalışacak.

## 1. Donanım

| Parça | Yer |
|---|---|
| Ön VL53L0X | J1 |
| Sol / sağ VL53L0X | J7 / J8 (XSHUT bağlı) |
| Kamera (Freenove ESP32-S3 CAM, `kamera_seri` 2026-12-17+ yüklü) | J4: kamera GPIO21 → J4-3, GPIO14 ← J4-4, GND, 5V |
| Besleme | Pil J5, SW1 açık. Kameranın kendi USB'si **çıkarılmış** (J4 5V teli takılıyken) |

## 2. Ana kart firmware'i (bir kez)

```bash
cd ~/roscar_suru && git pull
cd firmware/roscar_wifi
ls src/wifi_ayar.h || cp src/wifi_ayar.ornek.h src/wifi_ayar.h   # varsa dokunma; yoksa ağ adı/şifre yaz (2,4 GHz)
~/.platformio/penv/bin/pio run -t upload
~/.platformio/penv/bin/pio device monitor
```

Seri ekranda görülmesi gerekenler:
```
[TOF] on 0x30
[TOF] sol 0x31
[TOF] sag 0x32
[KAMERA] baglandi
[WIFI] baglandi, IP ...
[KAMERA] IP 192.168.x.y -> http://192.168.x.y:81/stream
```
- `[TOF] sol bulunamadi`: J7 kablosu / XSHUT. Yine çalışır, `yan_tof:=false` ile başlat.
- `[KAMERA] baglandi` gelmiyorsa: J4 kablosu, kameranın 5 V'u. Yazılım RX/TX'i iki yönde de dener.
- Kamera IP'si gelmiyorsa: `wifi_ayar.h` boşsa kamera aracın kendi ağına (`RosCar_v2` / `roscar1234`) katılır.
  O zaman bilgisayar da `RosCar_v2` ağına bağlanmalı.
- Motor ve gyro ayarları araçta (NVS) kayıtlı. Yeniden kalibrasyon gerekmez.

## 3. ROS paketleri (bir kez)

```bash
sudo apt install ros-jazzy-vision-msgs ros-jazzy-rqt-image-view ros-jazzy-robot-localization \
     ros-jazzy-rosbridge-server python3-opencv python3-numpy
pip install --user --break-system-packages onnxruntime
mkdir -p ~/roscar_modeller && wget -O ~/roscar_modeller/nanodet_2022nov.onnx \
  https://huggingface.co/opencv/object_detection_nanodet/resolve/main/object_detection_nanodet_2022nov.onnx
cd ~/roscar_suru/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

## 4. Çalıştır

Araç labirentin **sol alt hücresine**, yüzü labirentin içine bakacak şekilde konur (labirent_1m: 4×4, 25 cm hücre).

```bash
source /opt/ros/jazzy/setup.bash && source ~/roscar_suru/ros2_ws/install/setup.bash

# Önce yalnız bağlantı denemesi (araç kıpırdamaz; RViz'de üç sensör ışını ve kamera adresi görünmeli)
ros2 launch roscar_sim gercek.launch.py kamera:=true
#   başka terminalde:
ros2 topic echo --once /kamera/url
ros2 topic echo /roscar/durum              # mm, mm_sol, mm_sag, kamera
ros2 run rqt_image_view rqt_image_view /kamera/tespit_resmi/compressed

# GÖREV: labirenti gez, haritala, bardağı görünce dur
ros2 launch roscar_sim gercek.launch.py labirent:=labirent_1m nesne:=bardak

# Farklı boyda labirent: 5×5 hücre, 20 cm
ros2 launch roscar_sim gercek.launch.py labirent:=labirent_1m adim:=0.20 n:=5 nesne:=bardak

# Labirentsiz, serbest alan: dön, en açık yöne git, bardağı görünce dur
ros2 launch roscar_sim gercek.launch.py kesif:=true nesne:=bardak
```

Bardak bulununca:
- terminalde `BARDAK BULUNDU (%..): haritada (x, y) m ...` ve `NESNE BULUNDU, DURULDU` yazar,
- RViz'de yeşil silindir (`/nesne_isaret`) çıkar, kutulu resim `~/roscar_bulunan/` klasörüne kaydedilir,
- izlemek için: `ros2 run rqt_image_view rqt_image_view /kamera/bulunan/compressed`.

Harita: labirent kipinde `~/.ros/roscar_harita.json` (hücre duvarları), serbest alanda `~/.ros/roscar_gercek_harita.json`.

Ayarlar (`gercek.launch.py`):

| Argüman | Varsayılan | Ne |
|---|---|---|
| `nesne` | boş | aranan tür, `roscar_kamera/nanodet.py` içindeki Türkçe ad (`bardak`, `şişe`, ...) |
| `esik` | 0.35 | tanıma güveni. Bardak %45 civarı çıkıyordu; kaçırırsa `esik:=0.3` |
| `yan_tof` | true | false: yalnız ön sensör, her hücrede dur-dön-bak |
| `kamera_url` | `oto` | araçtan gelen adres; elle: `kamera_url:=http://192.168.x.y:81/stream` |
| `kamera` | false | true: arama yokken de kamera + tanıma |

Durdurmak: Ctrl+C (araç 400 ms komut almayınca kendisi durur). Serbest alanda:
`ros2 topic pub --once /kesif_aktif std_msgs/Bool "data: false"`.

## Bilinen sınırlar

- Bardağın haritadaki yeri yaklaşık: öndeyse ön VL53L0X mesafesi, yandaysa kutu yüksekliğinden (bardak 10 cm
  varsayıldı, `nesne_boy_m`) ve kameranın 66° görüş açısından (`gorus_derece`) hesaplanır.
- Bir tür en az 3 karede (3 s içinde) görülmeden "bulundu" sayılmaz (`en_az`, `pencere_s`).
- Kamera Wi-Fi akışı ~11 kare/s bekleniyor, ölçülmedi. Kamera pil beslemesinde Wi-Fi açılırken çöküyor mu, bakılacak.
