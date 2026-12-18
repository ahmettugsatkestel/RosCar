# CLAUDE.md: RosCar ortak notları (Ubuntu ↔ Windows)

Bu dosya, aynı bilgisayardaki **Ubuntu** ve **Windows** Claude oturumlarının ortak hafızası. Claude'un kendi
hafızası (`~/.claude/projects/...`) iki işletim sisteminde ayrı tutuluyor, birbirini görmüyor. Ortak bilgi
yalnızca bu dosyada ve GitHub'da.

## Her oturumda kurallar (iki taraf için)

1. **Başlarken:** `git pull`, sonra bu dosyanın tamamını ve en alttaki **Son durum** bölümünü oku.
2. **Çalışırken:** kalıcı bir karar, ölçüm ya da donanım bulgusu öğrenince ilgili bölüme yaz.
3. **Bitirirken:** **Son durum** bölümüne en üste bir satır ekle (tarih, hangi sistem, ne yapıldı, ne yarım
   kaldı), **Sıradaki işler** listesini güncelle, commit et ve aynı dala push et. Push edilmemiş iş öbür
   tarafta görünmez.
4. Dal: **`claude/project-thread-ddy3bg`** (ileride main'e alınacak). Eski `claude/motor-donanim-arastirma-74b4dc`
   ve `roscar-v2-kalibrasyon` dalları bu dala birleştirildi, onlarda çalışma.
5. Kullanıcı (Ahmet) Türkçe ve kısa yazar. Cevaplar Türkçe olsun. Kart elde üretildi ve çalışıyor: eksik
   listesi verirken yapılmış şeyleri sayma.
6. Silme ya da taşıma yapmadan önce Ahmet'e sor. Silmen gerekirse kalıcı silme yerine çöp kutusuna taşı.

## Depo yerleri

| Sistem | Yol |
|---|---|
| Ubuntu 24.04 (ROS 2 Jazzy, Gazebo Harmonic) | `~/roscar_suru` |
| Windows (SolidWorks, KiCad, Arduino/PlatformIO, kamera denemeleri) | `C:\Users\user1\Desktop\Github\RosCar` (2026-12-17 itibarıyla hâlâ eski düzende, `main` dalında. Bu dala geçmesi gerekiyor: `git fetch` ve `git checkout claude/project-thread-ddy3bg`) |

## Klasör düzeni ve isim kuralı

```
belgeler/        TASARIM.md (donanım ve mekanik, ana kaynak), KALIBRASYON.md, KURULUM.md (micro-ROS + kamera), olcum/
kicad/           ana kart v2 (tek yüz, elde üretim). Tek kaynak: kicad/araclar/tasarim.py
cad/             SolidWorks (sw/), baskı STL'leri (stl/). GrabCAD dosyaları gitignore'da, yalnızca Windows'ta duruyor
firmware/        roscar_wifi (UDP köprü, Ubuntu), roscar_mikroros (micro-ROS, Windows). İkisi aynı kart için, aşağıya bak
kamera/          ESP32-S3-CAM: kamera_seri (USB JPEG), CameraWebServer (WiFi), FOMO_REHBER.md, araçlar, kalibrasyon
ros2_ws/src/     roscar_sim (Gazebo, haritalama, keşif, köprü), roscar_harita (slam_toolbox), roscar_kamera (JPEG yayını, NanoDet)
haritalar/       kaydedilen haritalar
roscar_pi/       Raspberry Pi 4'lü araç notları
arsiv/v1/        ilk araç (sadece başvuru için)
```

- Klasör ve dosya adlarında küçük harf ve alt çizgi kullanılır. Boşluk ve Türkçe karakter (ş, ğ, ı, ü) kullanılmaz.
- ROS 2 paket adları REP 144'e uyar ve `roscar_` ile başlar.
- `ros2_ws/build`, `ros2_ws/install` ve `ros2_ws/log` gite girmez. Derleme: `cd ros2_ws && colcon build --symlink-install`.
- Wi-Fi şifreleri (`wifi_ayar.h`, `wifi_bilgi.h`) gitignore'da durur. Şablonlarından (`*_ornek.h`) kopyalanır.

## Araçlar

1. **RosCar v2 (34 mm teker):** ESP32-S3-DevKitC-1 N16R8 ana kart, TB6612, 2× N20 enkoderli motor, LSM6DS3, 3× VL53L0X,
   Freenove ESP32-S3-WROOM-CAM (OV5640). Boyut 100×100×84 mm.
2. **39 mm tekerli ikinci ESP aracı:** `kasa_v2_39mm`.
3. **Pi aracı:** Raspberry Pi 4 + Kamera Modül 3 + klasik ESP32 + TB6612 + 2× N20 + XL4015 + 2× 18650. Notlar `roscar_pi/NOTLAR.md`.
Hedef: labirentte sürü. Araçlar ortak harita paylaşır, Pi merkez olarak çalışır.

## Pin özeti (ayrıntısı TASARIM.md §5'te)

| İş | ESP32-S3 GPIO | Kart konnektörü |
|---|---|---|
| I2C SDA / SCL (IMU + 3 VL53L0X) | 47 / 48 (`Wire.begin(47, 48)`) | — |
| VL53L0X ön | I2C | J1: VIN(3V3), SCL, SDA, GND |
| VL53L0X sol / sağ, XSHUT | 40 / 39 | J7 / J8: XSHUT, VIN(3V3), SCL, SDA, GND |
| Kamera kartı UART (ana kartın RX / TX) | 41 / 42 | J4: 5V, GND, RX, TX. Kameranın TX'i J4-3'e, RX'i J4-4'e |
| Motorlar PWMA, AIN2, AIN1 / BIN1, BIN2, PWMB, STBY | 7, 15, 16 / 18, 8, 9, 17 | TB6612 |
| Enkoder sol A/B, sağ A/B | 4/5, 13/12 | J2 / J3 (JST PH) |
| Pil ölçümü | 1 (100k/100k bölücü) | J6 |

VL53L0X'lere **5 V verilmez**, sadece 3V3. Üçü de 0x29 adresiyle açılır. Adres sırası: yan sensörleri kapat, öne
0x30 ver, solu aç ve 0x31 ver, sağı aç (0x29'da kalır). Bu adımlar TASARIM.md §5'te yazılı.

## Açık kararlar

- **İki ayrı ana kart firmware'i var:**
  - `firmware/roscar_wifi`: Ubuntu'da yazıldı, UDP üzerinden `roscar_kopru` düğümüyle konuşuyor, kalibrasyonu yapıldı.
  - `firmware/roscar_mikroros`: Windows'ta yazıldı, micro-ROS kullanıyor. `-e roscar` derlemesi henüz denenmedi.

  Hangisinin devam edeceğine Ahmet karar verecek. Karar verilince öbürü `arsiv/`e taşınmalı.
- **Kamera:** Hazır model olarak NanoDet (COCO) kullanılıyor (`ros2_ws/src/roscar_kamera`, `kamera/nesne_tani.py`). JPEG,
  `/kamera/image/compressed` konusuna USB seri hattından (`kamera_seri`) ya da WiFi'den (`CameraWebServer`) geliyor.
  Labirentteki şekil kartları (daire, üçgen, kare, artı) için FOMO modeli henüz eğitilmedi; adımlar `kamera/FOMO_REHBER.md` dosyasında.

## Donanım durumu (bilinen sorunlar)

- İlk DevKitC'nin kart üstü 3,3 V regülatörü bozuk: WiFi açılınca reset atıyor. Aynı tipteki ikinci DevKitC çalışıyor (2026-12-09).
- USB beslemesi WiFi'yi kaldırmıyor. Araç J5 (5 V) üzerinden beslenmeli.
- Kamera kartı Freenove S3 (OV5640) USB'de `kamera_seri` ile çalışıyor (CDCOnBoot=cdc). Portu açmak kartı sıfırlıyor (DTR/RTS).
- Ölçülmesi gerekenler: enkoder darbe/tur ve teker azami hızı (`roscar_mikroros/include/ayarlar.h` içinde "⚠ ÖLÇ" yazanlar),
  sarhoş teker bilye çapı, Pi aracı için sarhoş teker boyu ve ESP32 kart ölçüsü.

## Sıradaki işler

1. Bardakta durmayı iyileştir: araç dönerken bardak kadrajdan çıkıyor, `nesne_konum` 3 kare/3 s istiyor (kamera 3-8 kare/s).
   `en_az:=2` ya da tespitte keşfi hemen duraklatma. Kamera kalıcı düzeltmeleri: `kamera_seri` `set_vflip` (görüntü ters,
   şimdilik `cevir:=true`) ve beyaz ayarı (görüntü pembe). Pil ölçümü (J6) 0 V okuyor, bakılacak.
   Labirentte dene: `gercek.launch.py labirent:=labirent_1m nesne:=bardak cevir:=true`.
2. Ana kart için tek firmware'e karar ver. 2026-12-18 itibarıyla görev (haritalama + bardak) `roscar_wifi` üzerinde;
   `roscar_mikroros`'ta motor ayarları ölçülmedi, `roscar_algi` hiç derlenmedi.
3. FOMO için veri topla ve modeli eğit (`kamera/FOMO_REHBER.md`).
4. Windows tarafında depoyu bu dala geçir (`git fetch && git checkout claude/project-thread-ddy3bg`). 18 Aralık commit'i
   yine eski dala (`claude/motor-donanim-arastirma-74b4dc`) gitti, buraya elle taşındı.
5. Bu dalı `main`e almak için PR aç.

## Son durum (en yeni en üstte)

- 2026-12-18 akşam · Ubuntu (Humble) · Gerçek araç ilk kez otomatik gezdi: `gercek.launch.py kesif:=true nesne:=bardak cevir:=true`
  (serbest alan). Pille (J5) kamera açıldı ve REDMI ağına katıldı (kamera 10.220.120.239, araç 10.220.120.191). onnxruntime
  1.23.2 + NanoDet kuruldu; numpy 2 cv2 4.5.4'ü bozdu, kullanıcı klasöründe numpy 1.26.4'e geri alındı. Görüntü ters geliyordu
  (`cevir:=true` eklendi). Bardak %48 ve %37 ile tanındı, kareler `~/roscar_bulunan/`; araç durmadı (3 kare şartı). Gyro
  açılışta araç kıpırdarsa 0,29 rad/s kayıyor: açılışta 3 s dokunma ya da `/roscar/komut "Z"`. Pil gerilimi 0 V okunuyor.
- 2026-12-18 · Ubuntu · Bu makine Ubuntu 22.04 + ROS 2 **Humble** (`/opt/ros/humble`), Jazzy değil. Araç DevKitC'nin UART girişinden
  takılı (CH343, `/dev/ttyACM0`): `roscar_wifi` için `-e roscar_v2_uart` ortamı eklendi (seri çıktı UART'a). Yüklendi: 3 TOF
  (0x30/31/32), IMU, WiFi 'REDMI ' (10.220.120.191) çalışıyor. [KAMERA] satırı gelmedi. colcon build (Humble) hatasız.
  onnxruntime ve `~/roscar_modeller/nanodet_2022nov.onnx` henüz yok.
- 2026-12-18 · Bulut oturumu · Haritalama + bardak bulma için kod: `roscar_wifi` üç VL53L0X (0x30/0x31/0x32) açar,
  kameraya J4'ten Wi-Fi bilgisi verir, kamera IP'sini UDP ile bildirir (telemetriye 6 alan eklendi, eski köprüyle uyumlu).
  `roscar_kopru` yan sensörleri ve `/kamera/url`'yi yayınlar. Yeni `nesne_konum` düğümü NanoDet tespitini haritaya
  koyar, `/nesne_bulundu` ile keşfi durdurur. `gercek.launch.py`: `nesne:=bardak`, `yan_tof`, `kamera`, `kamera_url`.
  Adımlar `belgeler/CALISTIRMA.md`. Firmware sözdizimi denetimi geçti; araçta ve ROS'ta denenmedi.
- 2026-12-18 · Bulut oturumu · Windows'un 18 Aralık commit'i (3e4e02e, kamera + 3 VL53L0X, `roscar_algi`, kamera UART J4)
  bu dala yeni düzene uyarlanarak alındı (`roscar_v2/yazilim/roscar_mikroros` → `firmware/roscar_mikroros`, KURULUM →
  `belgeler/`). Kartta denenenler: üç sensör (0x30/0x31/0x32), kamera ↔ ana kart UART iki yönde. `roscar_kamera` testleri
  geçti. PlatformIO derlemesi yapılamadı (bulutta PlatformIO kayıt sunucusu kapalı); `roscar_algi` Ubuntu'da derlenecek.
- 2026-12-17 · Ubuntu · Klasörler temizlendi ve depo `~/roscar_suru` altında yeni düzene geçirildi. Windows'un 16 Aralık
  dalı (kamera, micro-ROS, Pi aracı, CAD) birleştirildi: dosyaların yerleri değişti, içerikleri değişmedi. Bu dosya
  oluşturuldu. `colcon build` 3 paketle hatasız tamamlandı. micro-ROS ve kamera firmware'leri Ubuntu'da derlenmedi.
- 2026-12-16 · Windows · Kamera seri görüntü, beyaz/düz alan kalibrasyonu, NanoDet ile nesne tanıma, `roscar_kamera`
  paketi, micro-ROS tarama, ölçüm notları, 39 mm araç ve Pi aracının CAD'i yapıldı.
- 2026-12-15 · Ubuntu · Encoder ve IMU kalibrasyonu, EKF, WiFi firmware (`roscar_wifi`), gerçek araçla harita kaydı yapıldı.
