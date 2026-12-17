# RosCar v2 — ana kart + kasa

Tarih: 2026-11-24. Durum: **kart ve kasa çizildi, doğrulandı (DRC 0 hata / 0 kopuk, montaj çakışması yalnız beklenen mil–teker geçmesi). Üretmeden önce §8'i oku.**

## 1. Ne yapıyor
ESP32-S3-DevKitC-1 (N16R8) ana kart: micro-ROS ile sürüş, iki N20 enkoderli motor (TB6612FNG),
LSM6DS3 IMU, VL53L0X mesafe. Önde ayrı bir ESP32-S3-CAM (Freenove, OV5640; kamera/ ve belgeler/KURULUM.md) ana karta UART ile bağlı.
Besleme: kullanıcının kendi güç devresi → **5 V giriş** (motor kalkışında 2–2,5 A tepe verebilmeli).

## 2. Kullanıcının verdikleri (2026-11-24)
- AS5600 yok, enkoderli N20; teker 34 mm (robotizmo); önde + arkada sarhoş teker (N20 mini).
- Kasa repodaki Pancake kasası gibi; kart tek yüz, THT, modüller takılıp çıkarılır; küçük, araca uygun.
- Üretim elde: laminasyonla toner aktarma + kimyasal; delikler Dremel.
- IMU konumu ve tekerlerin yere basması (araç düz, teker havada değil) özellikle önemli.
- DevKitC sıra arası 25,4 mm (kullanıcı doğruladı). LSM6DS3 ve motor kablo sırası kullanıcının resimlerinden.
- Güç devresini kullanıcı çizecek, 5 V verecek.
- Çizimde kullanıcının indirdiği GrabCAD modelleri kullanılacak.

## 3. Klasör
```
~/roscar_suru/            (git deposu, github.com/ahmettugsatkestel/RosCar)
  belgeler/              TASARIM.md, KALIBRASYON.md
  firmware/roscar_wifi/  ESP32-S3 firmware (PlatformIO)
  ros2_ws/src/roscar_sim ROS2 paketi (colcon workspace: ros2_ws; build/install/log gite girmez)
  haritalar/             kaydedilen haritalar (.pgm/.yaml/.png) ve dönüş kayıtları
  arsiv/v1/              ilk araç: mekanik STL, Gerber, view_robot_pkg, eski görseller
  kicad/                 roscar_v2.kicad_sch / .kicad_pcb / .kicad_pro, RosCar.pretty (köprü teli ayak izleri)
    araclar/             tasarim.py (TEK KAYNAK) -> uret_sema.py -> uret_pcb.py -> yonlendir.py -> kurallar.py -> cikti.py
    uretim/              toner_alt_bakir_1-1.pdf, ust_yerlesim.pdf, delik_listesi.txt, render_ust/alt.png
    raporlar/            erc.rpt, drc_son.rpt, sema.pdf, roscar_v2.net, tasarim_aynalamadan_once.py (yedek)
  datasheets/            VL53L0X_ST.pdf, VL53L0X_Pololu_tasiyici_sema.pdf, LSM6DS3_ST.pdf
  cad/sw/                RosCar_v2_MONTAJ.SLDASM, kasa_v2, ust_kapak, kamera_plakasi, ana_kart_v2, m3_aralayici_40,
                         tb6612_modul, esp32_s3_cam_kart, grabcad_n20_enkoderli, grabcad_vl53l0x
  cad/grabcad/           indirilen GrabCAD dosyaları (ESP32-S3 DevKit, N20, teker, VL53L0X, TB6612, kamera)
  cad/stl/               kasa_v2.STL, ust_kapak.STL, kamera_plakasi.STL  (yazdırmak için)
  cad/montaj_*.png       montaj görüntüleri
```
Yeniden üretmek: `python uret_sema.py ../roscar_v2.kicad_sch`, sonra KiCad'in python'u ile
`uret_pcb.py` → `YOL_HEDEF=1.2 yonlendir.py <pcb> <çıkış> 8` → `yol_genislet.py` → `dolgu_araligi.py <pcb> 0.7 0.8 1.2` → `gnd_kisa_yol.py <pcb> U2B.8 W4.2` → çıkışı `roscar_v2.kicad_pcb` yap → `kurallar.py` → `modeller_3b.py` (GrabCAD ESP32-S3 DevKit ve TB6612 modellerini 3B görünüme bağlar) → `cikti.py` → `toner_png.py <pcb> uretim/toner_alt_bakir_sade_1-1.png 1200 --sade` (laminasyonla toner transferi için 1:1 PNG).
3B görüntüler: `uretim/render_3b_moduller.png`, `uretim/render_3b_yan.png`. KiCad'de Alt+3 ile 3B görüntüleyici.

## 4. Mekanik
Eksenler: X sağa, **Y ileri (+Y = ön, kamera tarafı)**, Z yukarı; (0,0) iki teker ekseninin ortası. Kart koordinatları da aynı (KiCad'de X = 100 + x, Y = 100 − y).

| Ölçü | Değer | Neden |
|---|---|---|
| Kasa | 100 × 100 mm sekizgen, taban 2 mm, tabanın altı yerden 10 mm | eski Pancake kasası boyutu |
| Teker ekseni | X = ±41/42 mm, yerden 17 mm | 34 mm teker yarıçapı |
| Motorlar | GrabCAD N20 enkoderli, 90° yatırılmış (enkoder kartı arkaya bakar), dişli kutusu yüzü X = ±35,2'deki plakaya dayanır, mil Ø6,5 delikten çıkar | iki motorun enkoder konnektörleri çakışmasın diye |
| Motor tüneli | **11,2** (Y, her yanda 0,5 mm) × **12,2** (Z, eski) mm, `Çizim7` y0/y1 ±5,6, taban yerden 1, tavan 13,2; `Motor_Tutucu_*` 13 (2026-12-10 son hal) | kullanıcı: dik yön (yükseklik) iyiydi, yalnız yanlar 1 mm açılmalıydı. Arada denenen 10,2 × 13,2 sürümü geri alındı |
| Sarhoş teker | Y = ±39,5 mm, alttan cep; tavan yerden ~~15,5~~ ~~17,5~~ ~~16,5~~ **16,3** (2026-12-16: kullanıcı "sarhoş hâlâ hafif havada" → 0,2 mm aşağı) → modelde bilye yerden **1,5 mm** yukarıda | 4 nokta temasında asıl tekerler hep yere basar. 2026-12-10: basılan kasada asıl tekerler havada kaldı (kullanıcı) → cep ve kaide 2 mm yükseltildi (`D1@Sarhos_Cep_*` 5,5→7,5, `D1@Sarhos_Kaide_*` 6,5→8,5; cep tavanı 3 mm korundu). Aynı gün ikinci baskı: sarhoş fazla yukarıda kaldı → 1 mm geri (cep 6,5, kaide 7,5). Gerçek sarhoş teker modelden yüksek ⚠ ölçülmedi |
| Sarhoş teker modeli | `sarhos_teker_v2.SLDPRT` (kullanıcının ölçüleri, 2026-11-25): boy 15, gövde Ø16, bilye plastikten 3 mm taşar, kulak uçları arası 21,5, vida arası **17**, vida deliği Ø2 × 8 kör (1 mm ayrı kapak + 7 mm yuva). Kasada 4 × Ø2,4 vida deliği ~~X = ±8,5~~ **X = ±8,0** (vida arası **16**, 2026-12-10 kullanıcı: gerçek tekerde delikler 1 mm daha yakın; teker modeli hâlâ 17). Teknik resim `cad/sarhos_teker_v2_teknik.png` | ⚠ bilye çapı ölçülmedi (Ø10 varsayıldı) |
| Kasa baskısı | Taban tablada (+Z yukarı), **destek kapalı**. Köprüler: sarhoş cep tavanı 16,6 mm, motor tüneli tavanı 10,2 mm, mil delikleri Ø6,5. Pahlar: taban dış kenarı 0,5 (fil ayağı), üst dış kenar 0,5, teker yarığı ve sarhoş cep ağızları 0,4. Sarhoş kaide iç duvarı 0,7 → 2,0 mm (2026-11-25). En ince duvar 1,0 mm (motor dayama plakası, tünel altı) | `check_printability`: ada yok, desteksiz kenar yok |
| IMU | (0, 0) — iki teker ekseninin tam ortası, ESP'nin altında, alçak lehimli | dönme merkezinde → dönüşte yanal ivme yok |
| PCB | 96 × 96 mm sekizgen (ön köşe pahı 18, arka 30), alt yüzü yerden 36 mm, 4 direk (±40, ±23) | teker üstü 34 mm, 2 mm boşluk |
| ESP32-S3 DevKitC | soketlere takılı, kart altı yerden 48,6 mm, anten **solda** (−X), USB sağda | soket 8,5 + erkek pin plastiği 2,5 |
| TB6612 modülü | (0, −26,67), arkada; kart altı ≈ 48,7 mm | — |
| Üst kapak | 100 × 100 × 46 mm sekizgen kabuk (kasa ile aynı dış hat), duvar 2 mm, yerden 38–84 mm. 4 adet **M3 × 40 dişi-erkek aralayıcı** kart vidalarının yerine takılır. ~~Kapak üstten 4 × M3 × 10 ile vidalanır~~ **2026-12-10: vidasız** — ayaklar Ø9,5 × 8,4, altlarında Ø5,75 × 4 yuva aralayıcının üst ucuna sıkı geçer (`diameter@Çizim30..33`); M3 delikleri istenirse vida için duruyor | kullanıcı isteği: takılıp çıkarılabilir kapak. ⚠ Yuva Ø5,75 altıgeni 5,0 mm anahtar ağzı aralayıcıya göre (köşe Ø5,77); aralayıcın 5,5 mm ise yuvayı 6,3 yap |
| Pil + şarj modülü | Kapağın **üstünde**: 16340 pil kutusu (kullanıcının `16340_battery_case.stl`, 21,8 × 44,2 × 18, taban delikleri arası 21,54) 2 × M3 ile (X ±10,77, Y −9,6); FM5324 5V 2A powerbank kartı (20 × 25 mm, sayfadan 2026-12-10) arkada 0,8 mm yuvada (X ±10,3, Y −48,6…−23), Type-C arkaya bakar; 5 V kablosu Y −32…−26 / X 14…22 geçişinden içeri, J5'e | kapak çıkarılırken J5'ten sökülür; araya 2 pinli soket konması önerildi. ⚠ modülün kalınlığı ve 5 V pedlerinin yeri ölçülmedi |
| Kamera kartı | kapağın **içinde**, dik. Lens merkezi **X 2,85, yerden 65,75, Ø9 delik** (ilk tasarımdaki yer; kullanıcı: "yuva deliği tamdı"). ~~Freenove STEP'ine göre X −13,01 / Ø14~~ geri alındı (2026-12-10). Kart ve kamera plakası **1,5 mm öne** alındı (kart Y 43 → 44,5, plaka montajda +1,5); kapağın ön duvarında iç tarafta **9 × 9 × 1 mm modül yuvası** (`Kamera_Modul_Yuvasi`): OV kamera modülü (modelde 8,5 × 8,5) duvara gömülür, lens deliğe tam girer. Plaka vida delikleri Y 33 → 34,5. Kart köşeleri pahlı duvara değdiği için iki köşe boşluğu (`Kamera_Kart_Kose_Sag/Sol`, kalan duvar ≥ 0,8) | kullanıcı: kart ile kapak sıfıra sıfır olsun. ⚠ modül kutusu 8,5 mm ve kart köşe yükseklikleri modelden (ölçülmedi) |
| Kamera plakası | 56 × 34 × 3 mm dik plaka + üst flanş; kapağın tavanına üstten **2 × M3** (X −15,15 / 20,85, Y 33). Kartın iki pin sırası plakadaki 50,4 × 1,8 mm yarıklardan arkaya geçer, pin plastiği plakaya yaslanır | kartın arkasında pin plastiği ve parçalar var |
| VL53L0X | kapağın ön duvarının **dışında**, iki **M2** vida + somun (X −9,95 / 9,85, yerden 47 mm); arka yüzdeki parçalar ve pinler 15,6 × 10,2 mm pencereden içeri | kullanıcı: VL53L0X dışarıda kalabilir |
| Yan VL53L0X (sol / sağ) | kapağın yan duvarlarının **dışında**, kart dik (uzun kenarı yukarı), merkez Y 18, yerden 52 mm; her biri 2 × **M2** (yerden ~42 ve ~62 mm); arka parçalar ve pinler 10,2 × 15,6 mm pencereden içeri. Kablo ile karttaki J7 (sol) / J8 (sağ) girişlerine | kullanıcı (2026-11-24): üç yuva, tek ya da üç sensörle denenecek; duvarlar ≥ 10 cm → sensörler kapakta kalabilir |
| Kapak yarıkları | sağ duvarda ESP USB yarığı 20 × 14 mm; sağ ön köşede SW1 çentiği 10 × 4 mm (anahtar kablosu çıkışı); kasa duvarı ile kapak arasında 3,5 mm kablo boşluğu | programlama ve kablolar |

### İkinci araç: 39 mm teker (2026-12-16)
| Kalem | Karar |
|---|---|
| Kasa | `kasa_v2_39mm.SLDPRT` (kasa_v2 kopyası). Teker yarıçapı +2,5 → kasa altı yerden 12,5. Gövde 24,5→27, iç boşluk 22,5→25, direkler 24→26,5: kasa 28,5 boy, kart (z 41) teker tepesinden 2,0 mm yukarıda. Sarhoş cep 3,8 / kaide 4,8 → tavan yine yerden 16,3 |
| Teker boşluğu | Dikdörtgen yuva y ±18,5 kaldı; ek olarak eksen (z 7) çevresinde R21 dairesel kesim, x 36,2–47,3 (`Teker39_Bosluk_Sag/Sol`): tekerin çevresinde 1,5, iç yüzünde 0,5 mm. Dikdörtgeni büyütmek direk vida duvarını 0,75 mm'ye indirecekti; daire direği yalnız z < 13'te (vidasız kısım) en çok 1,5 mm çentikler |
| Kontrol | `RosCar_v2_39mm_KONTROL.SLDASM`: çakışma yalnız mil–göbek (4,17 mm³ × 2); teker–kart 2,0, teker–kasa 0,5 mm. ⚠ 39 mm teker genişliği 8,6 varsayıldı |
| Üst kapak | İki araçta aynı (`ust_kapak`), karta göre konumlu |

### Baskı sarhoş teker ve teker (2026-12-16)
| Parça | Ölçü |
|---|---|
| `sarhos_baski_govde` | 21,5 × 16 oval, 7,5 boy. Bilye yuvası Ø10,6 (Ø10 bilye + 0,3 radyal), alt ağız Ø9,0 + 30° koni, M2 pilot Ø1,8 (vida arası 16) |
| `sarhos_baski_kapak` | Aynı oval, 6,3 boy, Ø2,4 delik. Bilye yük altında kapağa dayanır; dik oynama 0,3 |
| `sarhos_baski_bilye` | Ø10, altta 0,4 mm baskı düzlüğü. Tavsiye çelik bilye. ⚠ gerçek bilye çapı ölçülmedi |
| Toplam | 2,5 + 7,5 + 6,3 = 16,3 = cep tavanı (iki kasada da). Vida M2×16 |
| `teker_baski_34mm/39mm` | 8,6 geniş, D delik Ø3,15 / düz 2,65 (mil Ø3 / 2,5 + 0,15 FDM payı), dış kenar 0,4 pah |

Not: 34 mm kasada teker iç yüzü ile yuva kenarı arası modelde 0 (x 36,7). ⚠ sürtme bildirilirse 39 mm kasadaki gibi 0,5 mm açılacak.

Montaj (`RosCar_v2_MONTAJ.SLDASM`, 2026-11-24): çakışma kontrolünde yalnız **motor mili ↔ teker göbeği** (4,5 mm³ × 2, beklenen geçme). Teker–PCB 2,0 mm, IMU üstü (42,7) – ESP altı (48,6) 5,9 mm.
Dış ölçüler: **100 × 100 mm taban, yükseklik 84 mm** (VL53L0X önden 2,5 mm, lens 0,6 mm taşar).
Eski araçla (repodaki `roscar/` STL'leri): kasa 100 × 101 × 28 mm, üst kapak 57 × 77 × 25 (AS5600'lü sürümde 76 × 62 × 25), sarhoş teker 8,6 mm (yeni 15 mm), teker aynı (Roda 34 mm).
Sarhoş teker yüksekliği satıcı resmine göre (15 mm). Cep derinliği `D1@Sarhos_Cep_On/Arka` = ölçü − 9,5 + (bilye–zemin payı − 0,5); kaide `D1@Sarhos_Kaide_*` = cep + 1. 2026-12-10 ikinci düzeltmeden beri cep 6,5 / kaide 7,5. 2026-12-16: cep 6,3 / kaide 7,3 (tavan yerden 16,3).

GrabCAD kullanımı:
- ESP32-S3 DevKit (`cad/grabcad/esp32_s3_devkit/ESP32-S3-WROOM-1.SLDPRT`), N20 motor, 34 mm teker, VL53L0X doğrudan montajda.
- TB6612 ve kamera kartının GrabCAD STEP'leri SolidWorks'te alt parçaları kaydedilmeden montaj olarak geliyor (montaja konunca boş görünüyor). Bu yüzden ölçüleri GrabCAD modelinden alınarak tek parça çizildi: `tb6612_modul` (20,4 × 20 kart, pin plastiği 2,6), `esp32_s3_cam_kart` (Freenove ESP32-S3-WROOM-CAM, 51,3 × 28,2, pin sıraları ±12,7, pinler 10,2 mm arkaya). OV2640 kamera modülü (FPC kablolu) modelde yok.
- `cad/sw/grabcad_tb6612fng.SLDASM` artık kullanılmıyor (boş montaj; SolidWorks kapatılınca silinebilir).

## 5. Elektrik
ESP pin sırası Espressif DevKitC-1 v1.1 kılavuzu "Header Block" tablosundan.

| ESP pini | GPIO | Ağ | Nereye |
|---|---|---|---|
| J1-1, J1-2 | 3V3 | +3V3 | IMU, VL53L0X, enkoderler, TB6612 VCC |
| J1-4 / J1-5 | 4 / 5 | ENC_LA / ENC_LB | sol motor |
| J1-7,8,9 | 7, 15, 16 | PWMA, AIN2, AIN1 | TB6612 |
| J1-10 | 17 | STBY (+10 k → GND: reset anında motorlar kapalı) | TB6612 |
| J1-11,12 | 18, 8 | BIN1, BIN2 | TB6612 |
| J1-15 | 9 | PWMB | TB6612 |
| J1-18 / J1-19 | 12 / 13 | ENC_RB / ENC_RA | sağ motor |
| J1-21 | 5V | +5V (köprü teli W1 ile) | — |
| J3-16 / J3-17 | **48 / 47** | **I2C_SCL / I2C_SDA** | LSM6DS3 + VL53L0X (ortak hat) → yazılımda `Wire.begin(47, 48)` |
| J3-6 / J3-7 | 42 / 41 | CAM_TXD / CAM_RXD (UART1) | kamera kartı |
| J3-4 | 1 (ADC1_CH0) | VBAT_ADC (100k/100k) | pil ölçümü |
| J3-8 / J3-9 | 40 (MTDO) / 39 (MTCK) | XSHUT_L / XSHUT_R | yan VL53L0X'ler (J7 / J8). ✔ Espressif DevKitC-1 v1.1 kılavuzu J3 tablosu (2026-11-24 okundu) |

Boş: GPIO3, GPIO46 (strapping), GPIO35–37 (N16R8 PSRAM), GPIO38 (RGB LED), GPIO19/20 (USB), GPIO43/44 (USB-UART), J1-22 GND (DevKitC içinde J3 GND'lerine bağlı).

| Konnektör | Pin 1 → | Not |
|---|---|---|
| J2 / J3 motor (JST PH 2.0) | Motor+, Enk VCC(3V3), A, B, GND, Motor− | kullanıcının kablo resmi |
| U3 LSM6DS3 | VIN(boş) 3V3 GND SCL SDA CS→3V3 SA0→GND | I2C, adres 0x6A; 5'li sıra: OCS boş, SCx/SDx → GND |
| J1 VL53L0X ön (Dupont) | VIN(**3V3**), SCL, SDA, GND | bkz. §6 |
| J7 / J8 VL53L0X sol / sağ (Dupont, 5 pin) | **XSHUT**, VIN(3V3), SCL, SDA, GND | J1'in sağında, satırları J1 ile aynı hizada (XSHUT bir sıra aşağıda). Kartta "XSH/3V3/SCL/SDA/GND" ve "ON/SOL/SAG" yazılı |
| J4 kamera (Dupont) | 5V, GND, RX(ESP), TX(ESP) | kamerada TX→J4-3, RX←J4-4 |
| J5 klemens | 5 V giriş, GND | SW1 anahtardan geçer |
| J6 | VBAT, GND | pil + ucu → bölücü |
| TB6612 güç sırası | VM, VCC, (GND), AO1, AO2, BO2, BO1, GND | orta GND pini kartta boş: modül içinde öbür GND'ye bağlı |

Üç VL53L0X aynı I2C adresiyle (0x29) açılır. Yazılımda açılış sırası:
1. XSHUT_L ve XSHUT_R LOW yap: yan sensörler kapalı.
2. Ön sensöre yeni adres ver (örn. 0x30).
3. XSHUT_L'yi HIGH yap, sola 0x31 ver.
4. XSHUT_R'yi HIGH yap; sağ 0x29'da kalır.

Adresler güç kesilene kadar kalır: ESP yalnız resetlenirse ön sensör 0x30'da olabilir, yazılım ikisini de denemeli. Tek sensörle denemek için J7/J8 boş bırakılır; kod yan sensörleri bulamazsa "dur-dön-bak" kipine geçer.

## 6. Datasheet kararları
| Kalem | Karar | Gerekçe |
|---|---|---|
| VL53L0X besleme | **VIN = 3V3** (ilk taslakta 5 V idi) | Çipin AVDD mutlak maksimumu 3,6 V ✔ VL53L0X_ST.pdf (DocID029104 Rev2) s.22 Tablo 6. Modülde regülatör olsa da olmasa da 3V3 güvenli; regülatörlü modülde 3V3 girişte çıkış ~3,0–3,3 V kalır ⚠ ölçülecek. 3V3 hattı W3 köprü teliyle gelir. |
| LSM6DS3 besleme | 3V3 | Vdd 1,71–3,6 V ✔ LSM6DS3_ST.pdf (DocID026899 Rev4) s.21 |
| LSM6DS3 arayüz | CS → 3V3 (I2C), SA0 → GND (0x6A) | CS=1 → I2C; SA0 adresin son biti ✔ s.18 Tablo 2 |
| LSM6DS3 SDx/SCx | **GND'ye bağlı** (ilk taslakta boştu) | "Connect to VDDIO or GND" (yardımcı SPI kullanılmıyorsa) ✔ s.18 Tablo 2. OCS bağlantısız bırakılabilir. |

## 7. Elde üretim
- Tek yüz, bakır yalnız alt (B.Cu). Ped Ø1,9 mm, yollar arası ≥ 0,6 mm, **GND dolgusu yollara 0,7 mm** uzak (ısıl kol 1,2 mm). Boş alan GND dolgusu.
- **Yol genişliği (kullanıcı 2026-11-30: kimyasal ile elde, ince yol çıkmıyor, en az ~1,2 mm):** yollar önce eksiksiz çizilir, sonra her ağ sökülüp kendi pinlerinin 2 mm dışında 1,2 mm yer ayrılarak yeniden çizilir (`YOL_HEDEF=1.2 yonlendir.py`), ardından `yol_genislet.py` her parçayı sığdığı kadar genişletir (sinyal en çok 1,5, güç en çok 2,0). Sonuç (toplam 712 mm): **%46 2,0 mm, %37 1,5–1,9 mm, %9 1,2–1,4 mm, %8 0,8–1,1 mm**. 1,2 altı yerler pin diplerindeki kısa geçişler (2,54 mm adımda komşu ped kenarı 1,59 mm) ve üç uzun 1,1 mm parça: ENC_RA 9,5 mm, ENC_LB 7 mm, MA2 5 mm. Sonra `dolgu_araligi.py <pcb> 0.7 0.8 1.2` ve `gnd_kisa_yol.py <pcb> U2B.8 W4.2` (0,7 mm dolguda bu ikisi kopuyordu). Eski hal: `raporlar/yedek_yol_0.8/`.
- **DRC (2026-11-30, geniş yollarla, şema eşleşmeli): 0 hata, 0 kopuk bağlantı**, 57 uyarı (boş pinlerin ağ adı, kütüphane farkı, serigrafi) — `raporlar/drc_son.rpt`. Köprü telleri yine W1–W4, delik 133.
- **Kart ESP'nin J1/J3 yönü yüzünden aynalandı** (GrabCAD DevKit modeli gösterdi): eski kart ön-arka ters çıkıyordu. IMU modülü aynalanmadı (ayna görüntüsü takılamaz), I2C pinleri buna göre değişti.
- `uretim/toner_alt_bakir_1-1.pdf`: A4, **%100 ölçekle bas, aynalama yok** (kağıdın toner yüzü bakıra kapanınca doğru yöne döner). Ped ortalarında küçük delik işareti var.
- Delikler: Ø0,8 × 14 (JST PH, köprü telleri) · Ø1,0 × 113 (2,54 başlıklar, R, C) · Ø1,3 × 2 (klemens) · Ø3,2 × 4 (M3) = 133.
- Yan ToF girişleri (J7/J8) eklendikten sonra kart baştan yollandı (2026-11-24): yeni köprü teli gerekmedi, GND dolgusu tek ada, ERC 0, DRC 0 hata / 0 kopuk.
- Köprü telleri (üstte düz tel, altta lehim): **W1** +5V 12,7 mm · **W2** GND 12,7 mm · **W3** +3V3 20,3 mm (VL53L0X beslemesi) · **W4** GND 5,1 mm.
- **Köprü tellerinin hepsi takılmalı** (2026-12-03, bakır yollardan kontrol edildi; biri eksikse şu kopar):
  W1 (+5V) yoksa ESP'nin 5V pini (U1A-21) karttaki 5 V'tan kopar, ESP yalnız USB'den çalışır ·
  W2 (GND) yoksa arka bölüm (J2-5, J3-5 enkoder GND, TB6612 U2A-8 / U2B-8, R3 STBY direnci) ana GND'den kopar ·
  W3 (+3V3) yoksa VL53L0X girişleri J1-1, J7-2, J8-2 beslemesiz kalır (yalnız ön sensör olsa da gerekli) ·
  W4 (GND) yoksa TB6612'nin güç GND'si (U2B-8) kopar, motorlar dönmez.
  Tel: tek damarlı (som) kalaylı tel, Ø0,5–0,6 mm (delik Ø0,8).
- Takma sırası: önce IMU'yu alçak lehimle (ESP'nin altında kalır, üstü ESP'den 5,9 mm aşağıda), sonra W1–W4, sonra soketler.

## 8. ⚠ Üretmeden önce doğrula
1. N20 motor soketi gerçekten JST **PH 2.0** mı (XH 2.5 ise ayak izi değişir).
2. TB6612 modülünün iki sırası arası: kartta **17,78 mm** (GrabCAD modelinde 17,46). Kumpasla ölç; farklıysa söyle, kart güncellenir. Pin sırası VM VCC GND AO1 AO2 BO2 BO1 GND / PWMA AIN2 AIN1 STBY BIN1 BIN2 PWMB GND mi.
3. LSM6DS3 modülünün iki sırası arası 10,16 mm mi (resimden ölçüldü); modül boyu ESP'nin iki soketi arasına (22,8 mm) sığıyor mu.
4. Kamera kartında UART için iki serbest pin seç (ör. GPIO14 / GPIO21) — kamera pinleriyle çakışmasın.
5. Sarhoş teker yüksekliği 15 mm mi.
6. Toner PDF'ini basınca bir cetvelle 1:1 kontrol et (kart 96 mm genişlik).
7. Kamera plakasındaki pin yarıkları Freenove ESP32-S3-WROOM-CAM ölçüsüne göre (pin sıraları 25,4 mm arayla, 20'şer pin). Kartın farklıysa yazdırmadan önce söyle.
8. OV2640'ın kartta nerede durduğu ve lens boyu (modelde FPC soketinin üstünde, lens ucu kart yüzünden 7,6 mm) tahmin. Kapağın lens deliği buna göre; kamerayı karta yerleştirip ölç.

## 9. IMU ve motor bağlantıları (2026-12-03)
Görseller:
- `kicad/uretim/baglanti_imu_motor.png`: ESP32-S3 → TB6612 → J2/J3 motorlar ve ESP32-S3 ↔ LSM6DS3, tüm hatlarıyla. Üretmek için: `cd kicad/araclar && python baglanti_semasi.py`. Ağlar `roscar_v2.kicad_pcb` pad ağlarından okundu, §5 tablosuyla aynı.
- `kicad/uretim/kablo_listesi.png`: karttaki her kablo girişi (J1–J8, J5, J6, SW1) için takılan kablo ve damar damar ne olduğu. Üretmek için: `python kablo_listesi.py`.
- `kicad/uretim/montaj_imu_motor.png`: IMU modülünün ve motor kablolarının karta takılış yönü (üstten).
- `kicad/uretim/render_ust.png`: kartın üstten görünüşü (J2 sol-arka, J3 sağ-arka, TB6612 arkada ortada, IMU ESP'nin altında).

| Hat | ESP pini | Karşı uç |
|---|---|---|
| PWMA / AIN2 / AIN1 | J1-7 GPIO7 / J1-8 GPIO15 / J1-9 GPIO16 | TB6612 1 / 2 / 3 |
| STBY | J1-10 GPIO17 (R3 10k → GND) | TB6612 4 |
| BIN1 / BIN2 / PWMB | J1-11 GPIO18 / J1-12 GPIO8 / J1-15 GPIO9 | TB6612 5 / 6 / 7 |
| MA1 / MA2 | — | TB6612 AO1 / AO2 → J2-1 (M+) / J2-6 (M−) |
| MB1 / MB2 | — | TB6612 BO1 / BO2 → J3-1 (M+) / J3-6 (M−) |
| ENC_LA / ENC_LB | J1-4 GPIO4 / J1-5 GPIO5 | J2-3 (A) / J2-4 (B) |
| ENC_RA / ENC_RB | J1-19 GPIO13 / J1-18 GPIO12 | J3-3 (A) / J3-4 (B) |
| I2C_SCL / I2C_SDA | J3-16 GPIO48 / J3-17 GPIO47 | LSM6DS3 SCL / SDA (VL53L0X'lerle ortak) |

Besleme: TB6612 VM = +5V (motorlar), VCC = +3V3; enkoderler J2-2/J3-2 = +3V3, J2-5/J3-5 = GND; IMU 3V3, CS → 3V3, SA0/SCX/SDX → GND, VIN/OCS/INT1/INT2 boş.

## 10. Simülasyon (Gazebo Harmonic + RViz, 2026-12-03)
Paket: `ros2/src/roscar_sim` (ayrıntı: o klasördeki README.md). Kullanıcı isteği: Gazebo Classic değil daha yenisi,
araçta **yalnız ön VL53L0X**, 1 m × 1 m labirent, RViz'de görmek, ROS 2 MCP ile bağlanmak.
- Gazebo Harmonic seçildi (kullanıcı onayı); kurulum Gazebo Classic 11'i kaldırır, `testing_ws`'teki `display_gazebo.launch.py` artık çalışmaz.
- Model ölçüleri §4'ten: teker Ø34 / aralık 83 mm, sarhoş tekerler x = ±39,5 mm (bilye 0,5 mm yukarıda), VL53L0X ön duvarın dışında yerden 47 mm, IMU (0,0). Kasa ve kapak görünümü `cad/stl` STL'lerinden.
- Labirent: 4 × 4 hücre, 25 cm koridor, 12 mm × 10 cm duvar (`araclar/labirent_uret.py`).
- `kesif:=true`: tek ön sensörle dur-dön-bak + sol el kuralı (§5'teki "dur-dön-bak" kipi).
- 2026-12-03'ten sonra varsayılan: üç VL53L0X (ön + sol J7 + sağ J8, yerleri §4'teki gibi). Keşif her hücrede üç sensörü birden okur (dönmeden), `yan_tof:=false` ile tek sensörlü dur-dön-bak kipine döner (gerçek araçta yan sensör bulunamazsa olacağı gibi).
- ROS 2 MCP: `ros-mcp` (pip, ayrı sanal ortam `~/.local/share/ros-mcp-venv`), rosbridge `ws://localhost:9090` launch ile açılır.

Çalıştırma: `cd ~/roscar_suru/ros2_ws && colcon build --symlink-install && source install/setup.bash && ros2 launch roscar_sim sim.launch.py`

## Çalışma günlüğü
- 2026-12-02: RosCar v2 ana kart (KiCad), kasa ve montaj (SolidWorks), elde üretim dosyaları bu dala gönderildi (`c17051a`).
- 2026-12-03: IMU + motor bağlantı şeması eklendi (`araclar/baglanti_semasi.py` → `uretim/baglanti_imu_motor.png`), §9 yazıldı. Kablo listesi eklendi (`araclar/kablo_listesi.py` → `uretim/kablo_listesi.png`).
- 2026-12-03: ROS 2 MCP (`ros-mcp`) kuruldu ve Claude Code'a eklendi. `ros2/src/roscar_sim` simülasyon paketi yazıldı (Gazebo Harmonic, ön VL53L0X, 1 m labirent, RViz), §10.
- 2026-12-03: Simülasyon Gazebo Harmonic 8.15'te çalıştırıldı. ROS 2 MCP ile sürüldü; `kesif:=true` ile robot labirentte hedefe ulaştı (hedef merkezinden 2,6 cm).
- 2026-12-03: Haritalama eklendi (`haritalama.py`): yalnız ön VL53L0X ile doluluk haritası + hücre duvar haritası. Konum IMU jiroskobu + teker yolu + duvara ortalama ile (`kesif.py`). `tam_kesif:=true` ile bütün labirent gezildi, 40/40 kenar doğru. Tepe kamerası eklendi (`/tepe_kamera`, `tepe_goruntu`).
- 2026-12-03: Yol planlama eklendi (`kesif.py`): hücre duvar haritasında BFS, RViz '2D Goal Pose' ile hedef, `/plan`. `planla:=true` kayıtlı haritayla çalışır. Üç rota denendi, hepsi en kısa yol, hedefe 1,1–1,4 cm.
- 2026-12-03: Kamera ile şekil bulma eklendi: duvarlarda 5 renkli şekil (kare/daire/üçgen), araçta OV2640 kamera modeli (`/kamera/image`), `sekil_bul.py` (OpenCV renk + şekil, piksel yüksekliğinden uzaklık, haritaya yerleştirme; gerçek araçta TinyML/FOMO). Tam keşifte beşi de bulundu, konum hatası 0,2–0,9 cm, yanlış tespit yok.
- 2026-12-03: Yapılanlar `8521f3b` ile bu dala commit edildi (yalnız yerel, push yok). Şekil koşusunun çıktıları `ros2/src/roscar_sim/belgeler/`e kaydedildi.
- 2026-12-03: Üç VL53L0X ile anlık haritalarken nesne arama. Simülasyon modeline sol/sağ VL53L0X eklendi (§4 yerleri). Labirente tek 3B nesne kondu: 6 cm kırmızı küp, merkeze en yakın çıkmaz hücrede (2, 2). Keşif üç sensörü birden okuyor; duvar ile açık arasında bir okuma olunca o yöne dönüp kameraya baktırıyor. Kamera küpü bulunca robot duruyor. Sonuç: 12. hücrede durdu, küp 1,0 cm hatayla bulundu, harita 38/40 kenar (hepsi doğru). Eski 5 levhalı labirent `labirent_1m_levha`.
