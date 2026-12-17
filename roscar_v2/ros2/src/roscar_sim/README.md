# roscar_sim — RosCar v2 labirent simülasyonu (Gazebo Harmonic + RViz)

RosCar v2'nin simülasyonu: 100 × 100 mm sekizgen kasa, 34 mm tekerli iki N20 motor (diferansiyel sürüş),
önde ve arkada sarhoş teker, **üç VL53L0X** (ön + sol + sağ; `yan_tof:=false` ile yalnız ön),
ön OV2640 kamera ve karttaki LSM6DS3 IMU. Ölçüler `roscar_v2/TASARIM.md` §4'ten.
Robot 1 m × 1 m'lik bir labirentte doğar; Gazebo'da fizik ve sensör çalışır, RViz'de robot, labirent,
VL53L0X ışınları/mesafesi ve gidilen iz görünür.

## Kurulum (bir kez)
```bash
sudo apt install gz-harmonic ros-humble-ros-gzharmonic ros-humble-rosbridge-server
```
Not: `gz-harmonic` Gazebo Classic 11'i (ve `gazebo_ros` paketlerini) kaldırır.

Derleme:
```bash
cd ~/ros2_workspaces/RosCar/roscar_v2/ros2
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Çalıştırma
```bash
ros2 launch roscar_sim sim.launch.py              # Gazebo + RViz + rosbridge (9090)
ros2 launch roscar_sim sim.launch.py kesif:=true  # üç VL53L0X ile haritalarken kırmızı küpü arar, bulunca durur
ros2 launch roscar_sim sim.launch.py kesif:=true nesne:=   # nesne arama yok: hedefte (yeşil) durur
ros2 launch roscar_sim sim.launch.py kesif:=true yan_tof:=false nesne:=   # yalnız ön VL53L0X, dur-dön-bak
ros2 launch roscar_sim sim.launch.py kesif:=true tam_kesif:=true labirent:=labirent_1m_levha nesne:=  # duvarlarda 5 renkli şekil
ros2 launch roscar_sim sim.launch.py kesif:=true tam_kesif:=true  # bütün labirenti gezip haritasını çıkarır, sonra hedef bekler
ros2 launch roscar_sim sim.launch.py planla:=true  # keşif yok: kayıtlı haritayla doğrudan hedefe git
ros2 run roscar_sim tepe_goruntu ~/tepe.png       # tepe kamerasından bir kare kaydet
```
Elle sürmek için başka bir terminalde:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

| Argüman | Varsayılan | Anlamı |
|---|---|---|
| `labirent` | `labirent_1m` | `worlds/<ad>.sdf` + `config/<ad>.json` |
| `gz_arayuz` | `true` | `false`: Gazebo penceresiz (yalnız sunucu) |
| `rviz` | `true` | RViz penceresi |
| `kesif` | `false` | `true`: dur-dön-bak, sol el kuralıyla labirent keşfi |
| `tam_kesif` | `false` | `true`: hedefte durma, bütün hücreleri gezip başa dön (haritalama için) |
| `planla` | `false` | `true`: keşif yok, `~/.ros/roscar_harita.json` haritasıyla hedefe git |
| `yan_tof` | `true` | `true`: ön + sol + sağ VL53L0X; `false`: yalnız ön (dur-dön-bak) |
| `nesne` | `kirmizi_kare` | keşifte aranan nesne (`renk_sekil`); bulununca robot durur. Boş: arama yok |
| `rosbridge` | `true` | ROS 2 MCP'nin bağlandığı websocket (`ws://localhost:9090`) |

Not: bu bilgisayarda `~/.bashrc` `ROS_DOMAIN_ID=42` ayarlıyor; başka terminalden konuları görmek için aynı değer gerekir.

## Konular
| Konu | Tip | Not |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | sürüş komutu (en çok 0,25 m/s) |
| `/odom`, `/tf` | `nav_msgs/Odometry` | `odom → base_footprint` |
| `/vl53l0x/scan` | `sensor_msgs/LaserScan` | 9 ışın, ±12,5° (25° görüş), 0,03–2 m, σ 5 mm, 30 Hz |
| `/vl53l0x/range` | `sensor_msgs/Range` | en yakın ışın = VL53L0X'in vereceği tek mesafe |
| `/vl53l0x_sol/scan`, `/vl53l0x_sag/scan` | `sensor_msgs/LaserScan` | yan VL53L0X'ler (J7 sol, J8 sağ), aynı ışın modeli |
| `/vl53l0x_sol/range`, `/vl53l0x_sag/range` | `sensor_msgs/Range` | yan mesafeler |
| `/nesne_bulundu` | `geometry_msgs/PointStamped` | aranan nesnenin haritadaki yeri (bir kez); `kesif` bunu alınca durur |
| `/imu` | `sensor_msgs/Imu` | LSM6DS3, 100 Hz |
| `/joint_states` | `sensor_msgs/JointState` | teker açıları |
| `/map` | `nav_msgs/OccupancyGrid` | VL53L0X'ten çıkan doluluk haritası, 1 cm |
| `/harita_noktalar` | `visualization_msgs/MarkerArray` | aynı harita küp noktalarla (RViz'de bu görünür) |
| `/harita_hucreler` | `visualization_msgs/MarkerArray` | bulunan hücre kenarları: kırmızı duvar, yeşil açık, sarı bilinmiyor |
| `/goal_pose` | `geometry_msgs/PoseStamped` | hedef (RViz '2D Goal Pose' aracı), frame `map` |
| `/plan` | `nav_msgs/Path` | BFS ile bulunan en kısa yol (hücre merkezleri), RViz'de yeşil |
| `/kamera/image` | `sensor_msgs/Image` | araçtaki OV2640 (ESP32-S3-CAM), 320×240, 66° görüş, 10 Hz |
| `/kamera/isaretli` | `sensor_msgs/Image` | aynı görüntü, bulunan şekiller kutulu ve etiketli |
| `/kamera/tespitler` | `std_msgs/String` | o karedeki tespitler (JSON, FOMO çıktısı biçiminde) |
| `/sekiller` | `visualization_msgs/MarkerArray` | haritada bulunan şekiller (renkli küp/silindir/üçgen + etiket) |
| `/tepe_kamera` | `sensor_msgs/Image` | labirentin 1,25 m üstündeki sabit kamera, 640×640, 5 Hz |
| `/labirent` | `visualization_msgs/MarkerArray` | RViz için duvarlar (frame `map`) |
| `/iz` | `nav_msgs/Path` | robotun gittiği yol |

`map → odom`: keşif kapalıyken robotun başlangıç konumu (sabit). Keşif açıkken `kesif` düğümü yayınlar
(IMU + duvara ortalama ile düzeltilmiş konum, aşağıya bkz.).

## Haritalama
`haritalama` düğümü yalnız ön VL53L0X'in ışınlarını ve robotun konumunu kullanır; gerçek duvar listesini
görmez (yalnız ızgara boyutu: 1 m, 4 × 4 parametredir).
1. **Doluluk haritası** (`/map`, 1 cm): her ışın robotun o anki konumundan izlenir, yolu boş, ucu dolu
   sayılır (log-odds). Robot dur-dön-bak yaparken sensör döndüğü için çevre taranır.
2. **Hücre duvar haritası**: her hücre kenarı doluluk haritasından duvar / açık / bilinmiyor diye okunur,
   `~/.ros/roscar_harita.json` dosyasına yazılır (yol planlama bunu kullanacak). Örnek: `belgeler/ornek_harita_hucreler.json`.

Konum (gerçek araçta da aynı yöntem, `kesif.py`):
- **Yön IMU jiroskopundan** (z açısal hızı toplanır). İlk denemede yön teker odometrisinden alınıyordu:
  robot bir dönüşte köşesini duvara sürttü, teker kaydı, yön 39° kaydı ve robot kendini labirentin dışında sandı.
- **Yol tekerlerden** (yalnız ileri gidilen mesafe).
- **Duvara ortalama**: önde duvar varsa robot duvara 6,65 cm kalana kadar ileri/geri oynar (hücre ortası),
  o eksendeki konumu hücre merkezine eşitlenir. Açık eşiği 19,15 cm.

Sonuç (2026-12-03): robot 16 hücrenin hepsini gezip başa döndü, **40 hücre kenarının 40'ı doğru**;
son konum gerçek başlangıç merkezinden 1,1 cm uzakta. `belgeler/harita_karsilastirma.png`:
solda tepe kamerası, sağda robotun haritası.

## Yol planlama
Keşif bitince (ya da `planla:=true` ile açılınca) robot **hazır** bekler. RViz'in üst çubuğundaki
**2D Goal Pose** aracını seçip labirentte bir yere tıklayın: robot o noktanın hücresine gider.
- Hücre duvar haritasında (`~/.ros/roscar_harita.json`) **BFS** ile en kısa yol aranır; bilinmeyen kenar kapalı sayılır.
- Aynı yöndeki ardışık hücreler tek düz gidiş olur (dur-dön azalır). Her parçanın sonunda önde duvar
  varsa robot duvara ortalanır ve konumu düzeltilir.
- Terminalden hedef: `ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 0.375, y: 0.375}}}"`
  (`ROS_DOMAIN_ID=42`). Başlangıç hücresi (eve dönüş): x = −0,375, y = −0,375.
- `planla:=true` kipinde haritalama yine çalışır ama kayıtlı haritanın üstüne yazmaz (`~/.ros/roscar_harita_canli.json`).

Sonuç (2026-12-03, Gazebo'daki gerçek konumla ölçüldü):
| Rota | Hücre | Parça | Hedef merkezine uzaklık |
|---|---|---|---|
| (0,0) → (3,3), kayıtlı harita | 6 (K1 D1 K2 D2) | 4 | 1,3 cm |
| (3,3) → (3,0) | 5 (G2 B1 G1 D1) | 4 | 1,4 cm |
| keşif + harita, ardından (0,0) → (3,3) | 6 | 4 | 1,1 cm |
Üçü de bu labirentte mümkün olan en kısa yol.

RViz notu: bu bilgisayarın ekran sürücüsünde RViz'in `Map` gösterimi çizilmiyor (GLSL hatası
`indexed_8bit_image`); harita bu yüzden `Harita noktalari` (küp noktalar) olarak gösterilir, `Map` kapalı.

## Üç VL53L0X ile haritalarken nesne arama
Varsayılan labirentte (`labirent_1m`) duvar levhaları yok. Tek bir **3B nesne** var: 6 cm'lik **kırmızı küp**,
yerde, labirent merkezine en yakın çıkmaz hücrenin ortasında: hücre (2, 2), (0,125, 0,125). Çıkmaz hücre
seçildi, çünkü 23,8 cm'lik koridorun ortasındaki küp yolu kapatırdı. Robot labirenti gezerken haritayı anlık
çıkarır; kamera küpü bulunca olduğu yerde durur.

**Sensörler.** TASARIM §4'teki yerlerde üç VL53L0X var:
- ön: x 52,5 mm, yerden 47 mm;
- sol ve sağ: kapağın yan duvarlarında, x 18 mm, y ±52,5 mm, yerden 52 mm.

Gerçek araçta da aynı I2C hattındalar; adresler XSHUT ile ayrılır (TASARIM §6).

**Keşif (`kesif`).** Robot her hücrede durur ve üç sensörü birden okur. Sol, düz ve sağ açık mı
**dönmeden** görülür ve sol el kuralına göre ilk açık yöne döner. Tek sensörlü dur-dön-bak'ta bunun için
her hücrede 4'e kadar dönüş gerekiyordu.
- Yan duvar mesafesiyle robotun yana kayması da her hücrede düzeltilir.
- Düzeltmede yalnız duvara uyan okumalar kullanılır: ortadayken yan duvar 6,7 cm'dedir, en çok ±5 cm sapma
  kabul edilir. Böylece hücre ortasındaki küp konumu bozmaz.
- Bir sensör duvar ile açık eşiği (19 cm) arasında bir mesafe ölçerse orada duvar değil bir engel olabilir.
  Robot o yöne döner, 1,5 s kameraya baktırır, sonra kaldığı yerden devam eder.
- Önde duvar değil de böyle bir engel varsa robot ona yanaşmaz (duvara ortalama yapılmaz).

**Haritalama (`haritalama`).** Üç sensörün ışınlarının hepsi aynı doluluk haritasına işlenir
(`taramalar` parametresi). Yan sensörler koridor boyunca iki yanı da tarar, bu yüzden harita gezerken
dolar.

**Tespit (`sekil_bul`).**
- Küp yandan bakınca iki yüzüyle görünür. Kontur 4–6 köşeli olur ve sınırlayan dikdörtgeni neredeyse doldurur
  (doluluk > 0,85). Bu yüzden "kare" sayılır. Daire 0,79, üçgen 0,5 doldurur.
- Uzaklık görülen yüzün piksel yüksekliğinden bulunur; haritaya küpün merkezi yazılır (+3 cm).
- Aranan nesne (`nesne:=kirmizi_kare`) en az 5 kez görülünce `/nesne_bulundu` yayınlanır.

Sonuç (2026-12-03, `ros2 launch roscar_sim sim.launch.py kesif:=true`):
| | |
|---|---|
| Durduğu yer | hücre (2, 1), 12. hücre; robot (0,125, −0,126), hücre merkezinde, küpe bakıyor |
| Nasıl buldu | (2, 1)'de sağ sensör 0,16 m ölçtü (duvar 0,07, açık > 0,19) → döndü, kamera gördü |
| Bulunan yer | (0,127, 0,115); gerçek (0,125, 0,125) → **1,0 cm** (51 görüntünün ortalaması) |
| Harita | durduğu anda 38/40 kenar biliniyor, bilinenlerin hepsi doğru (eksik 2 kenar gidilmemiş (3, 0) hücresinin dış duvarları) |
| Süre | başlangıçtan durmaya ~60 s |

Kayıtlar: `belgeler/kup_kosusu_tepe.png` (tepe kamerası, robot küpün önünde), `belgeler/kup_kosusu_kamera.png`
(araç kamerası, işaretli), `kup_kosusu_nesne.json`, `kup_kosusu_harita.json`, `kup_kosusu.log`.

Denemeler:
1. İlk denemede "şüpheli okumaya bak" adımı yoktu. Robot (2, 1)'den küpe yan bakarak geçti; küpü 15. hücrede,
   (2, 0)'dan kuzeye dönünce buldu (0,1 cm).
2. Bakma adımı eklenince 12. hücrede buldu. Ama yan düzeltme küpü duvar sandı ve konum 10 cm kaydı, bulunan yer
   de 10 cm hatalı çıktı. Yan düzeltmeye "duvara uyan okuma" şartı eklendi.
3. Yukarıdaki sonuç.

Önceki 5 renkli duvar levhalı labirent `labirent_1m_levha` adıyla duruyor (`--nesne levha`).

## Kamera ile şekil bulma
(`labirent:=labirent_1m_levha nesne:=`) Labirent duvarlarına 6 cm'lik renkli şekiller asıldı (`araclar/labirent_uret.py --nesne levha`, `SEKIL_LISTESI`):
kırmızı kare, mavi daire, sarı üçgen, mor üçgen, mavi kare. Araçtaki OV2640 kamerası (`kamera_link`,
yerden 65,75 mm) bunları görür; `sekil_bul` düğümü haritadaki yerlerini çıkarır.
- **Renk:** HSV eşikleri (kırmızı, sarı, mavi, mor). Yeşil kullanılmaz: hedef plakası yeşil.
- **Şekil:** dış çizginin köşe sayısı (`approxPolyDP`) + dairesellik: 3 köşe üçgen, 4 köşe kare, çok köşe ve yuvarlak ise daire.
  Görüntü kenarına değen (yarım görülen) şekiller atlanır.
- **Uzaklık:** şeklin piksel yüksekliğinden, derinlik = f · 0,06 / h (f = 160 / tan(33°)); yön piksel sütunundan.
  Konum `map → kamera_link` dönüşümüyle haritaya taşınır (en çok 0,9 m uzaktaki tespitler).
- **Birleştirme:** aynı renk ve şekil 15 cm içinde tek kayıt (ortalama). En az 5 kez görülen kayıt
  "bulundu" sayılır; aynı renkte 10 cm içinde daha çok görülen bir kayıt varsa zayıf olan atılır
  (kırmızı karenin eğik açıdan üçgen sanılmasını önler).
- Sonuç `~/.ros/roscar_sekiller.json`'a yazılır; RViz'de `Bulunan sekiller` ve `Kamera (isaretli)`.

Gerçek araçta aynı görevi ESP32-S3 üstünde TinyML (Edge Impulse FOMO, 96×96) yapacak; `/kamera/tespitler`
bu yüzden FOMO çıktısı biçiminde (etiket, merkez, en, boy; görüntüye oranla 0–1).

Sonuç (2026-12-03, `kesif:=true tam_kesif:=true`, gerçek konuma uzaklık):
| Şekil | Gerçek (x, y) | Bulunan (x, y) | Hata | Görülme |
|---|---|---|---|---|
| kırmızı kare | (−0,375, 0,4925) | (−0,376, 0,494) | 0,2 cm | 74 |
| sarı üçgen | (−0,2425, 0,125) | (−0,239, 0,127) | 0,4 cm | 6 |
| mavi kare | (0,4925, 0,375) | (0,495, 0,378) | 0,4 cm | 149 |
| mor üçgen | (0,0075, −0,125) | (0,006, −0,123) | 0,2 cm | 35 |
| mavi daire | (0,4925, −0,375) | (0,499, −0,381) | 0,9 cm | 88 |
Beşi de bulundu, yanlış tespit yok. (İlk denemede kırmızı karenin yanında 4 kez görülen yanlış bir
"kırmızı üçgen" vardı; yukarıdaki iki süzgeç bunun için eklendi.) Sarı üçgen bir çıkmaz hücrenin
duvarında olduğu için az görüldü (6 kez); eşiğin hemen üstünde.

## Labirent
`araclar/labirent_uret.py` üretir (aynı kaynaktan hem Gazebo dünyası hem RViz duvarları):
- 1 m × 1 m, dış duvar kapalı, 4 × 4 hücre → **25 cm koridor** (12 mm duvar arası ~23,8 cm boşluk).
  Robot köşegeni 14,1 cm: koridorda yerinde döner, her yanda ~5 cm pay kalır.
- Duvar yüksekliği 10 cm (VL53L0X yerden 47 mm'de).
- Başlangıç (B) sol-alt hücre, hedef (H, yeşil kare) sağ-üst hücre. Mükemmel labirent, tohum 7:
```
+---+---+---+---+
|             H |
+   +   +---+   +
|   |   |   |   |
+---+   +   +   +
|       |       |
+   +---+   +---+
| B |           |
+---+---+---+---+
```
Başka labirent: `python3 araclar/labirent_uret.py --n 5 --tohum 3 --ad labirent_5x5`, yeniden derle,
`labirent:=labirent_5x5` ile başlat (5 × 5 → 20 cm koridor).

## ROS 2 MCP
Claude Code'a `ros-mcp` sunucusu eklendi (`~/.local/share/ros-mcp-venv`, kullanıcı ayarı).
Simülasyon açıkken rosbridge 9090'da dinler; Claude konuları okuyup `/cmd_vel` yayınlayabilir.

## Doğrulama (2026-12-03)
- Başlangıçta ön VL53L0X 0,312 m ölçtü (hesap 0,316 m).
- ROS 2 MCP ile `/cmd_vel` 0,1 m/s × 1,5 s gönderildi: odom 0,140 m ilerledi, mesafe 0,170 m'ye düştü (fark 0,142 m).
- `kesif:=true`: robot 10 hücre ilerleyip ~64 s (simülasyon zamanı) içinde hedefe ulaştı; son konum hedef merkezinden 2,6 cm uzakta.
- Gazebo'nun `gz_frame_id ... not defined in SDF` uyarısı zararsız: değer yine uygulanıyor (mesajlar `tof_on_link` / `imu_link` çerçevesiyle geliyor).

## Bilinen basitleştirmeler
- VL53L0X ışın demetiyle modellendi; gerçek sensörün yüzey/renk etkisi yok.
- Sarhoş teker bilyesi Ø10 varsayıldı (TASARIM §4 ⚠), sürtünmesiz küre.
- Küp duvar levhalarıyla aynı kırmızı; gerçek ışık, gölge ve renk sapması yok. Gerçek araçta FOMO modeli
  küp fotoğraflarıyla eğitilmeli.
- Motor modeli yok: DiffDrive istenen hızı doğrudan uygular (N20 tork/akım sınırı yok).
- Kütle ~0,35 kg tahmin.

## Gerçek araç (WiFi, tek ön VL53L0X)
Firmware: `roscar_v2/firmware/roscar_wifi` (PlatformIO). Araç UDP ile konuşur; ROS tarafında
`roscar_kopru` simülasyondaki konuları (`/odom`, `/imu`, `/vl53l0x/scan`, `/vl53l0x/range`, `/joint_states`)
üretir, böylece `haritalama` aynen çalışır.

1. WiFi: `src/wifi_ayar.ornek.h` dosyasını `src/wifi_ayar.h` olarak kopyalayıp ağ adını ve şifreyi yazın
   (git'e girmez). Bilgisayar da aynı ağda olmalı; eduroam olmaz, telefon hotspot'u olur.
   Dosya yoksa araç kendi ağını açar: `RosCar_v2` / `roscar1234`, araç 192.168.4.1.
2. Yükle: `cd roscar_v2/firmware/roscar_wifi && ~/.platformio/penv/bin/pio run -t upload`
3. Çalıştır:
   ```bash
   ros2 launch roscar_sim gercek.launch.py               # canlı harita, elle sür (teleop)
   ros2 launch roscar_sim gercek.launch.py kesif:=true   # kendi ekseninde dön → en açık yöne git
   ros2 topic pub --once /kesif_aktif std_msgs/Bool "data: false"   # keşfi durdur
   ```
   Araç LED'i: kırmızı yanıp sönen = WiFi aranıyor, mavi = PC bekleniyor, yeşil = PC bağlı, sarı = motorlar dönüyor.
   Durum: `ros2 topic echo /roscar/durum` (pil, enkoder, mesafe, paket/s).

### İlk kalibrasyon (bir kez, araç havadayken)
Ayarlar araçta saklanır, yeniden yüklemek gerekmez. Komutlar `/roscar/komut` konusuna gider:
```bash
ros2 topic pub --once /roscar/komut std_msgs/String "data: 'P 400 0'"   # yalnız SOL teker ileri dönmeli (0,4 s)
ros2 topic pub --once /roscar/komut std_msgs/String "data: 'P 0 400'"   # yalnız SAĞ teker ileri dönmeli
ros2 topic pub --once /roscar/komut std_msgs/String "data: 'C 1 0 0 0 0 0'"  # sol_A sol_ters sag_ters sol_enk_ters sag_enk_ters imu_ters
ros2 topic pub --once /roscar/komut std_msgs/String "data: '?'"         # ayarları köprünün çıktısına yaz
```
- Yanlış teker dönüyorsa `sol_A`'yı 0 yapın; teker geri dönüyorsa o tekerin `_ters`'ini 1 yapın.
- İleri dönerken `/roscar/durum` içindeki `enc` artmalı; azalıyorsa `_enk_ters` = 1.
- Araç sola (saat yönü tersi) dönerken köprü "gyro ile enkoder yönü ters" derse `imu_ters` = 1.
- Teker başına tik sayısı `tik_tur` (varsayılan 330): araçla 1 m gidip `konum`'a bakın, farklıysa düzeltin.

Bu araçta (2026-12-11 ölçüldü) motor + enkoder kabloları tekerler arasında yer değiştirmiş: firmware'in
"sol" kanalı SAĞ tekeri sürüp ölçüyor. Araç ayarı `C 1 0 1 1 0 0`, köprüde `taraf_takas:=true` (varsayılan).
Kablolar düzeltilirse: `taraf_takas` false yapılıp yönler yeniden ölçülmeli.
