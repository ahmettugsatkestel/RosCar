// RosCar v2 — tüm sabitler tek yerde.
// İşaretler: ✔ = belgeden okundu (kaynak yazılı) · ⚠ = ölçülecek / tahmin.
// "ÖLÇ" yazan değerleri test yazılımıyla (src/test, bkz. KURULUM.md Adım 3) bul ve buraya yaz.
#pragma once
#include <stdint.h>

// ---------------- Pinler (roscar_v2/TASARIM.md §5, kart şeması) ----------------
constexpr int PIN_SDA = 47, PIN_SCL = 48;            // I2C: LSM6DS3 + VL53L0X ortak hat
constexpr uint32_t I2C_HIZ = 400000;                 // VL53L0X ve LSM6DS3 400 kHz destekler

constexpr int PIN_STBY = 17;                         // TB6612 STBY (kartta 10k ile GND: reset anında motorlar kapalı)
constexpr int PIN_PWMA = 7,  PIN_AIN1 = 16, PIN_AIN2 = 15;   // TB6612 A -> MA1/MA2 -> J2 = SOL motor
constexpr int PIN_PWMB = 9,  PIN_BIN1 = 18, PIN_BIN2 = 8;    // TB6612 B -> MB1/MB2 -> J3 = SAĞ motor
constexpr int PIN_ENC_LA = 4,  PIN_ENC_LB = 5;       // sol enkoder (J2-3 / J2-4)
constexpr int PIN_ENC_RA = 13, PIN_ENC_RB = 12;      // sağ enkoder (J3-3 / J3-4)
constexpr int PIN_VBAT = 1;                          // pil, 100k/100k bölücü
constexpr int PIN_XSHUT_L = 40, PIN_XSHUT_R = 39;    // yan VL53L0X'ler (J7/J8). Açılışta sırayla HIGH yapılıp
                                                     // her sensöre ayrı adres verilir (donanim.cpp tof_baslat).
// Kamera kartı ile UART1 (J4). ESP alır GPIO41 <- J4-3 <- kamera GPIO21 (TX); ESP verir GPIO42 -> J4-4 -> kamera GPIO14 (RX).
// ✔ TASARIM §5 pin tablosu; kamera tarafı ✔ Freenove "ESP32-S3 Pinout.pdf" (GPIO14 / GPIO21 boş, kamera ve SD kullanmıyor).
constexpr int PIN_KAM_RX = 41, PIN_KAM_TX = 42;
constexpr uint32_t KAM_BAUD = 921600;

// ---------------- Motor yönleri (ÖLÇ: test yazılımı "s" ve "d" komutları) ----------------
// Pozitif komutta teker aracı İLERİ götürmüyorsa ilgili MOTOR_TERS'i true yap.
// Teker ileri dönerken enkoder sayısı azalıyorsa ilgili ENK_TERS'i true yap.
constexpr bool SOL_MOTOR_TERS = false;   // ⚠ ÖLÇ
constexpr bool SAG_MOTOR_TERS = false;   // ⚠ ÖLÇ
constexpr bool SOL_ENK_TERS   = false;   // ⚠ ÖLÇ
constexpr bool SAG_ENK_TERS   = false;   // ⚠ ÖLÇ

// ---------------- Teker ve enkoder ----------------
// Tekerin BİR tam turunda enkoderin saydığı darbe (4x okuma: A ve B'nin her iki kenarı).
// Motorun etiketi (ör. "N20 6V 300RPM") bilinmiyor; dişli oranı bilinmeden hesaplanamaz.
// ÖLÇ: test yazılımında "e" komutu, tekeri elle 10 tur çevir, sayıyı 10'a böl.
constexpr int32_t ENKODER_DARBE_TUR = 0;           // ⚠ ÖLÇ — 0 iken ROS yazılımı derlenmez (bilerek)
constexpr float TEKER_CAP_M   = 0.034f;            // ⚠ kullanıcı: 34 mm teker (TASARIM §2). Kumpasla ölç.
constexpr float TEKER_ARASI_M = 0.083f;            // ⚠ iki tekerin yere bastığı orta çizgiler arası.
                                                   //   CAD'de teker ekseni X = ±41/42 mm (TASARIM §4). Kumpasla ölç,
                                                   //   sonra KURULUM.md "dönüş kalibrasyonu" ile ince ayar.
// Tam güçte (PWM %100, araç havada) teker çevresel hızı, m/s.  ÖLÇ: test "h" komutu.
constexpr float TEKER_MAKS_HIZ = 0.0f;             // ⚠ ÖLÇ — 0 iken ROS yazılımı derlenmez
// Tekerin dönmeye başladığı en küçük PWM (0..1).  ÖLÇ: test "r" komutu (araç yerde).
constexpr float MOTOR_OLU_BOLGE = 0.15f;           // ⚠ ÖLÇ (tahmini başlangıç değeri)

// ---------------- Hız denetimi (her teker için PI) ----------------
constexpr float DENETIM_HZ = 50.0f;                // denetim döngüsü
constexpr float HIZ_KP = 1.2f;                     // birimler PWM / (hız / TEKER_MAKS_HIZ)
constexpr float HIZ_KI = 6.0f;
constexpr float HIZ_SUZGEC = 0.3f;                 // ölçülen hız alçak geçiren (0..1, büyük = hızlı tepki)
constexpr float CMD_ZAMAN_ASIMI_S = 0.5f;          // bu süre /cmd_vel gelmezse dur
constexpr float MAKS_DOGRUSAL = 0.25f;             // m/s, /cmd_vel sınırı
constexpr float MAKS_ACISAL   = 3.0f;              // rad/s

// ---------------- LSM6DS3 (✔ LSM6DS3_ST.pdf, DocID026899 Rev4) ----------------
constexpr uint8_t IMU_ADRES = 0x6A;                // SA0 = GND ✔ s.18 Tablo 2 (TASARIM §6)
constexpr uint8_t IMU_WHO_AM_I = 0x0F, IMU_KIMLIK = 0x69;   // ✔ s.51 "fixed at 69h"
constexpr uint8_t IMU_CTRL1_XL = 0x10;             // ✔ s.51-52
constexpr uint8_t IMU_CTRL2_G  = 0x11;             // ✔ s.53
constexpr uint8_t IMU_CTRL3_C  = 0x12;             // ✔ s.54
constexpr uint8_t IMU_OUTX_L_G = 0x22;             // gyro X,Y,Z = 22h..27h, ivme 28h..2Dh ✔ s.63-64
// CTRL2_G = 0101 01 0 0: ODR 208 Hz, ±500 dps ✔ s.53 Tablo 50-51
constexpr uint8_t IMU_CTRL2_G_DEGER  = 0x54;
// CTRL1_XL = 0100 00 00: 104 Hz, ±2 g ✔ s.52 Tablo 46-47
constexpr uint8_t IMU_CTRL1_XL_DEGER = 0x40;
// CTRL3_C = BDU(bit6)=1, IF_INC(bit2)=1 ✔ s.54 Tablo 53
constexpr uint8_t IMU_CTRL3_C_DEGER  = 0x44;
constexpr float GYRO_DPS_LSB = 0.0175f;            // ±500 dps'te 17,50 mdps/LSB ✔ s.19 Tablo 3 (G_So)
// Modül ters takılıysa (Z aşağı) saat yönü tersine elle çevirince yaw azalır -> -1 yap.  ÖLÇ: test "g".
constexpr float GYRO_Z_ISARET = 1.0f;              // ⚠ ÖLÇ
// Duyarlılık hatası (tip. ±%1..3) 360° dönüşte birkaç derece kayma yapar. ÖLÇ: KURULUM.md "dönüş kalibrasyonu".
constexpr float GYRO_OLCEK = 1.0f;                 // ⚠ ÖLÇ

// ---------------- VL53L0X (✔ VL53L0X_ST.pdf, DocID029104 Rev2) ----------------
constexpr uint8_t TOF_ADRES = 0x29;                // açılış adresi (TASARIM §5)
// Üç sensör aynı adresle açılır; yazılım XSHUT sırasıyla bunları verir. Adres güç kesilene kadar kalır.
constexpr uint8_t TOF_ADRES_ON = 0x30, TOF_ADRES_SOL = 0x31, TOF_ADRES_SAG = 0x32;
constexpr uint32_t TOF_ZAMAN_BUTCESI_US = 33000;   // "typical timing budget 33ms" ✔ s.15; varsayılan kip 1,2 m ✔ s.28 Tablo 13
constexpr float TOF_GORUS_ACISI_DER = 25.0f;       // "system FOV is 25 degrees" ✔ s.25 — haritada köşeler bu kadar yayılır
constexpr float TOF_MIN_M = 0.03f;                 // ⚠ yakın sınır (ölçülecek)
constexpr float TOF_MAKS_M = 1.2f;                 // varsayılan kipte 1,2 m ✔ s.28 Tablo 13; ötesi "boş" (inf) sayılır
// Sensörün ölçüm noktası, dönme merkezine (iki teker ekseninin ortası) göre. ROS ekseni: x ileri, y sol, z yukarı.
constexpr float TOF_X_M = 0.052f;                  // ⚠ CAD: kapak ön duvarı dışı (TASARIM §4: 100 mm + 2,5 mm taşma)
constexpr float TOF_Z_M = 0.047f;                  // ✔ CAD: yerden 47 mm (TASARIM §4)
// Yan sensörler (sol +y'ye, sağ -y'ye bakar). Sağ, solun aynası.
constexpr float TOF_YAN_X_M = 0.018f;              // ✔ CAD: merkez Y 18 (TASARIM §4)
constexpr float TOF_YAN_Y_M = 0.052f;              // ⚠ kapak yan duvarı dışı (kapak 100 mm geniş + modül); cetvelle ölç
constexpr float TOF_YAN_Z_M = 0.052f;              // ✔ CAD: yerden 52 mm (TASARIM §4)

// ---------------- Dönerek tarama ----------------
constexpr int   TARAMA_DILIM = 180;                // 360° / 180 = 2° dilim. Sensör zaten 25° geniş bakar;
                                                   // 360 dilim mesajı ~1,5 kB yapar (micro-ROS sınırına yakın).
constexpr float TARAMA_ACISAL_HIZ = 0.5f;          // rad/s (~29°/s): 33 ms'de ~1° döner -> her dilime ~2 ölçüm
constexpr float TARAMA_TOPLAM_ACI = 6.2832f + 0.17f; // 360° + 10° bindirme (yalnız ön sensör varken)
// Üç sensör de açıksa (ön, sol, sağ 90° arayla) 180° dönüş her yönü görür: ön 0..180°, sol 90..270°, sağ -90..90°.
constexpr float TARAMA_TOPLAM_ACI_UC = 3.1416f + 0.35f; // 180° + 20° bindirme
constexpr bool  OTOMATIK_TARAMA = true;            // araç durduktan 1 s sonra, son taramadan beri ≥ OTO_TARAMA_YOL gittiyse tara
constexpr float OTO_TARAMA_YOL_M = 0.12f;
constexpr float OTO_TARAMA_BEKLE_S = 1.0f;
constexpr float ON_ENGEL_M = 0.06f;                // ileri giderken önde bu kadar yakında duvar varsa ileri hareketi kes

// ---------------- micro-ROS ----------------
constexpr uint16_t AJAN_PORT = 8888;
