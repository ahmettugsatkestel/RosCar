#include "donanim.h"
#include <Wire.h>
#include <math.h>
#include <esp_arduino_version.h>
#include <ESP32Encoder.h>
#include <VL53L0X.h>

namespace donanim {

// ---------------- I2C ----------------
// I2C "bus clear": ESP bir okuma ortasında resetlenirse sensörler (beslemeleri kesilmediği için) yarım kalan
// baytı göndermeye devam eder ve SDA'yı 0'da tutar. SCL'de en çok 9 saat darbesi cihazın baytı bitirip SDA'yı
// bırakmasını sağlar; ardından STOP koşulu (SCL 1 iken SDA 0 -> 1) hattı boşa çıkarır.
static void i2c_kurtar() {
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(10);
  for (int i = 0; i < 9 && digitalRead(PIN_SDA) == LOW; i++) {
    digitalWrite(PIN_SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_SCL, HIGH);
    delayMicroseconds(10);
  }
  pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN);              // STOP
  digitalWrite(PIN_SCL, LOW);
  digitalWrite(PIN_SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_SDA, HIGH);
  delayMicroseconds(10);
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, INPUT_PULLUP);
}

bool i2c_hat_kontrol(Print &out) {
  // Wire açılmadan önce: SDA/SCL boştayken çekme dirençleriyle 1 olmalı. 0 ise hat GND'ye değiyor ya da
  // bir cihaz hattı tutuyor (yanlış takılmış kablo, ters modül, resetle yarım kalmış okuma) -> I2C takılabilir.
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, INPUT_PULLUP);
  delay(2);
  int sda = digitalRead(PIN_SDA), scl = digitalRead(PIN_SCL);
  if (!sda && scl) {
    out.println("I2C: SDA bir cihaz tarafından tutuluyor (yarım kalmış okuma?) -> SCL'den 9 darbe ile kurtarılıyor");
    i2c_kurtar();
    delay(2);
    sda = digitalRead(PIN_SDA);
    scl = digitalRead(PIN_SCL);
  }
  out.printf("I2C hat: SDA(GPIO%d)=%d  SCL(GPIO%d)=%d  %s\n", PIN_SDA, sda, PIN_SCL, scl,
             sda && scl ? "(boşta 1: iyi)" : "<- 0 OLMAMALI: kablo sırası / kısa devre?");
  return sda && scl;
}

void i2c_baslat() {
  // Yan sensörler kapalı başlar (XSHUT LOW); tof_baslat() sırayla açıp adres verir.
  pinMode(PIN_XSHUT_L, OUTPUT);
  pinMode(PIN_XSHUT_R, OUTPUT);
  digitalWrite(PIN_XSHUT_L, LOW);
  digitalWrite(PIN_XSHUT_R, LOW);
  i2c_kurtar();                                     // reset sonrası hatta takılı kalmış cihaz varsa bırakılsın
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HIZ);
  Wire.setTimeOut(20);
}

void i2c_tara(Print &out) {
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      out.printf("  I2C 0x%02X", a);
      if (a == TOF_ADRES) out.print("  (VL53L0X, adres verilmemiş)");
      if (a == TOF_ADRES_ON) out.print("  (VL53L0X ön)");
      if (a == TOF_ADRES_SOL) out.print("  (VL53L0X sol)");
      if (a == TOF_ADRES_SAG) out.print("  (VL53L0X sağ)");
      if (a == IMU_ADRES) out.print("  (LSM6DS3)");
      out.println();
      n++;
    }
  }
  if (!n) out.println("  I2C'de hiçbir cihaz yok: SDA=GPIO47, SCL=GPIO48, 3V3 ve GND bağlı mı?");
}

// ---------------- Motorlar (TB6612) ----------------
// Doğruluk tablosu (Toshiba TB6612FNG): IN1/IN2 = H/L bir yön, L/H öbür yön, H/H kısa fren, L/L boşta.
// ⚠ TB6612 datasheet'i kütüphanede yok; tablo modül satıcı sayfalarındaki yaygın tablodan. Yön zaten
//   test yazılımıyla doğrulanıyor (SOL/SAG_MOTOR_TERS).
constexpr uint32_t PWM_FREKANS = 20000;   // 20 kHz: duyulmaz
constexpr uint8_t PWM_BIT = 10;
constexpr int PWM_TAM = (1 << PWM_BIT) - 1;
static const int pin_in1[2] = {PIN_AIN1, PIN_BIN1};
static const int pin_in2[2] = {PIN_AIN2, PIN_BIN2};
static const int pin_pwm[2] = {PIN_PWMA, PIN_PWMB};

static void pwm_bagla(int taraf) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin_pwm[taraf], PWM_FREKANS, PWM_BIT);
#else
  ledcSetup(taraf, PWM_FREKANS, PWM_BIT);
  ledcAttachPin(pin_pwm[taraf], taraf);
#endif
}

static void pwm_yaz(int taraf, int deger) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin_pwm[taraf], deger);
#else
  ledcWrite(taraf, deger);
#endif
}

void motorlar_baslat() {
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  for (int t = 0; t < 2; t++) {
    pinMode(pin_in1[t], OUTPUT);
    pinMode(pin_in2[t], OUTPUT);
    pwm_bagla(t);
    motor_yaz(t, 0);
  }
  digitalWrite(PIN_STBY, HIGH);
}

void motor_yaz(int taraf, float u) {
  if (taraf == SOL ? SOL_MOTOR_TERS : SAG_MOTOR_TERS) u = -u;
  if (u > 1) u = 1;
  if (u < -1) u = -1;
  if (fabsf(u) < 0.001f) {                    // kısa fren: araç durunca yerinde kalsın
    digitalWrite(pin_in1[taraf], HIGH);
    digitalWrite(pin_in2[taraf], HIGH);
    pwm_yaz(taraf, 0);
    return;
  }
  digitalWrite(pin_in1[taraf], u > 0 ? HIGH : LOW);
  digitalWrite(pin_in2[taraf], u > 0 ? LOW : HIGH);
  pwm_yaz(taraf, (int)(fabsf(u) * PWM_TAM + 0.5f));
}

void motorlar_dur() {
  motor_yaz(SOL, 0);
  motor_yaz(SAG, 0);
}

// ---------------- Enkoderler ----------------
static ESP32Encoder enk[2];

void enkoderler_baslat() {
  // N20 enkoder kartının çıkışı açık-kollektörlüyse çekme direnci gerekir; iç zayıf çekme her durumda zararsız.
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  enk[SOL].attachFullQuad(PIN_ENC_LA, PIN_ENC_LB);
  enk[SAG].attachFullQuad(PIN_ENC_RA, PIN_ENC_RB);
  enk[SOL].clearCount();
  enk[SAG].clearCount();
}

int64_t enkoder(int taraf) {
  int64_t c = enk[taraf].getCount();
  return (taraf == SOL ? SOL_ENK_TERS : SAG_ENK_TERS) ? -c : c;
}

// ---------------- LSM6DS3 ----------------
static bool imu_yaz(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(IMU_ADRES);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

static bool imu_oku(uint8_t reg, uint8_t *b, int n) {
  Wire.beginTransmission(IMU_ADRES);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)IMU_ADRES, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}

bool imu_baslat() {
  uint8_t kimlik = 0;
  if (!imu_oku(IMU_WHO_AM_I, &kimlik, 1) || kimlik != IMU_KIMLIK) return false;
  bool ok = imu_yaz(IMU_CTRL3_C, IMU_CTRL3_C_DEGER) &&
            imu_yaz(IMU_CTRL1_XL, IMU_CTRL1_XL_DEGER) &&
            imu_yaz(IMU_CTRL2_G, IMU_CTRL2_G_DEGER);
  delay(100);                                       // gyro açılış süresi; ilk örnekler atılsın
  return ok;
}

bool imu_gyro_z(float &rad_s) {
  uint8_t b[2];
  if (!imu_oku(IMU_OUTX_L_G + 4, b, 2)) return false;   // OUTZ_L_G = 26h, OUTZ_H_G = 27h ✔ s.64
  int16_t ham = (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));   // BLE=0: düşük bayt önce ✔ s.54
  rad_s = ham * GYRO_DPS_LSB * (float)DEG_TO_RAD * GYRO_Z_ISARET * GYRO_OLCEK;
  return true;
}

// ---------------- VL53L0X (üç sensör) ----------------
// Üçü de 0x29 ile açılır. Sıra (TASARIM §5):
//   1. Yan sensörlerin XSHUT'u LOW: kapalı (açılınca adresleri yine 0x29 olur).
//   2. Ön sensör (XSHUT'u ESP'ye bağlı değil, hep açık) -> 0x30. ESP yalnız resetlendiyse zaten 0x30'dadır.
//   3. Sol XSHUT HIGH -> 0x29'da uyanır -> 0x31.   4. Sağ XSHUT HIGH -> 0x32.
// Adres kaydı I2C_SLAVE_DEVICE_ADDRESS (0x8A, 7 bit) ⚠ ST datasheet'inde kayıt haritası yok; Pololu kütüphanesinden.
// Açılış süresi: XSHUT'tan sonra 10 ms beklenir (⚠ datasheet'teki açılış süresiyle karşılaştırılmadı; bol pay).
const char *const TOF_AD[TOF_SAYI] = {"ön", "sol", "sağ"};
static const uint8_t TOF_HEDEF[TOF_SAYI] = {TOF_ADRES_ON, TOF_ADRES_SOL, TOF_ADRES_SAG};
static const int TOF_XSHUT[TOF_SAYI] = {-1, PIN_XSHUT_L, PIN_XSHUT_R};
static VL53L0X tof[TOF_SAYI];
static bool tof_acik[TOF_SAYI] = {false, false, false};
static char tof_hata_metni[TOF_SAYI][160];

const char *tof_hata(int i) { return tof_hata_metni[i]; }
bool tof_var(int i) { return i >= 0 && i < TOF_SAYI && tof_acik[i]; }
int tof_sayisi() { return (int)tof_acik[0] + tof_acik[1] + tof_acik[2]; }

static bool adres_var(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

static void reg_yaz(uint8_t adres, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(adres);
  Wire.write(reg);
  Wire.write(v);
  Wire.endTransmission();
}

// Yazılımla sıfırlama. Ön sensörün XSHUT ucu ESP'ye bağlı değil (J1 4 pinli), beslemesi de ESP resetiyle
// kesilmiyor: ESP bir açılışın ortasında resetlenirse (ör. Wi-Fi açılırken BROWNOUT) sensör yarım ayarla
// kalıyor ve init() başarısız oluyor (görüldü 2026-12-09). SOFT_RESET_GO2_SOFT_RESET_N (0xBF) = 0 -> 1:
// ST API'deki VL53L0X_ResetDevice sırası; kayıt adresi Pololu kütüphanesinin listesinden (VL53L0X.h).
// ⚠ ST datasheet'inde kayıt haritası yok, adres kütüphaneden.
static void tof_yumusak_reset(VL53L0X &s) {
  s.writeReg(VL53L0X::SOFT_RESET_GO2_SOFT_RESET_N, 0x00);
  uint32_t t0 = millis();
  while (s.readReg(VL53L0X::IDENTIFICATION_REVISION_ID) != 0 && millis() - t0 < 20) delay(1);
  // Sıfırdan çık: kimlik kaydı yeniden 0 dışı okunana kadar (en çok 200 ms) 0x01 yaz.
  t0 = millis();
  do {
    s.writeReg(VL53L0X::SOFT_RESET_GO2_SOFT_RESET_N, 0x01);
    delay(5);
  } while (s.readReg(VL53L0X::IDENTIFICATION_MODEL_ID) != 0xEE && millis() - t0 < 200);
  delay(2);
}

static void hata_ekle(int i, const char *m) {
  strncat(tof_hata_metni[i], m, sizeof tof_hata_metni[i] - strlen(tof_hata_metni[i]) - 1);
}

// 0x29'daki sensörü i. sensör yapar: adresini verir, ayarlar, sürekli ölçümü başlatır.
static bool tof_ac(int i) {
  tof[i] = VL53L0X();                               // nesne adresi 0x29'a dönsün (ikinci çağrıda eski adreste kalır)
  VL53L0X &s = tof[i];
  char *h = tof_hata_metni[i];
  s.setBus(&Wire);
  s.setTimeout(100);
  s.setAddress(TOF_HEDEF[i]);                       // 0x29'a yazar, sonra yeni adresi kullanır
  if (!adres_var(TOF_HEDEF[i])) {
    snprintf(h, sizeof tof_hata_metni[i], "0x29'da vardı ama 0x%02X adresini almadı", TOF_HEDEF[i]);
    return false;
  }
  uint8_t model = s.readReg(VL53L0X::IDENTIFICATION_MODEL_ID);
  uint8_t rev = s.readReg(VL53L0X::IDENTIFICATION_REVISION_ID);
  snprintf(h, sizeof tof_hata_metni[i], "0x%02X, model 0x%02X (0xEE olmalı), revizyon 0x%02X", TOF_HEDEF[i], model, rev);
  if (model != 0xEE) {                              // yalnız sensör tuhaf durumdaysa sıfırla
    tof_yumusak_reset(s);
    model = s.readReg(VL53L0X::IDENTIFICATION_MODEL_ID);
    rev = s.readReg(VL53L0X::IDENTIFICATION_REVISION_ID);
    snprintf(h + strlen(h), sizeof tof_hata_metni[i] - strlen(h), "; sıfırlama sonrası 0x%02X / 0x%02X", model, rev);
  }
  if (model != 0xEE) { hata_ekle(i, " -> GÜCÜ KES-AÇ (USB ve J5'i birkaç saniye çıkar)"); return false; }
  if (!s.init()) { hata_ekle(i, s.timeoutOccurred() ? " -> init: ZAMAN AŞIMI" : " -> init başarısız (GÜCÜ KES-AÇ: USB'yi birkaç saniye çıkar)"); return false; }
  if (!s.setMeasurementTimingBudget(TOF_ZAMAN_BUTCESI_US)) { hata_ekle(i, " -> zaman bütçesi ayarlanamadı"); return false; }
  s.startContinuous(0);                             // arka arkaya ölçüm
  tof_acik[i] = true;
  return true;
}

int tof_baslat(Print *out) {
  for (int i = 0; i < TOF_SAYI; i++) {
    tof_acik[i] = false;
    snprintf(tof_hata_metni[i], sizeof tof_hata_metni[i], "takılı değil (I2C'de cevap yok)");
  }
  // 1. yanlar kapalı
  digitalWrite(PIN_XSHUT_L, LOW);
  digitalWrite(PIN_XSHUT_R, LOW);
  delay(10);
  // 2. ön. Önceki açılıştan 0x30'da kaldıysa (yalnız ESP resetlendi) önce 0x29'a geri al: aynı yoldan açılsın.
  if (adres_var(TOF_ADRES_ON) && !adres_var(TOF_ADRES)) {
    reg_yaz(TOF_ADRES_ON, VL53L0X::I2C_SLAVE_DEVICE_ADDRESS, TOF_ADRES);
    delay(2);
  }
  // Yanlar da ESP resetinden önce 0x31/0x32 almış olabilir; XSHUT LOW onları kapattı, I2C'de görünmemeleri gerekir.
  if (adres_var(TOF_ADRES)) tof_ac(TOF_ON);
  // 3-4. yanlar sırayla
  for (int i = TOF_SOL; i <= TOF_SAG; i++) {
    digitalWrite(TOF_XSHUT[i], HIGH);
    delay(10);
    if (adres_var(TOF_ADRES)) tof_ac(i);
    else digitalWrite(TOF_XSHUT[i], LOW);          // takılı değil: kapalı kalsın
  }
  if (out) {
    for (int i = 0; i < TOF_SAYI; i++)
      out->printf("VL53L0X %-3s: %s%s\n", TOF_AD[i], tof_acik[i] ? "açıldı " : "YOK  ", tof_hata_metni[i]);
  }
  return tof_sayisi();
}

bool tof_hazir(int i) {
  if (!tof_var(i)) return false;
  // Kütüphanenin readRangeContinuousMillimeters() işlevi veri gelene kadar bekler; döngüyü durdurmamak
  // için önce kesme durumuna bakılır (kütüphane de aynı biti bekliyor).
  return (tof[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) != 0;
}

float tof_oku(int i) {
  uint16_t mm = tof[i].readRangeContinuousMillimeters();
  if (tof[i].timeoutOccurred()) return NAN;
  float m = mm / 1000.0f;
  if (m > TOF_MAKS_M) return INFINITY;              // hedef yok ya da güvenilir menzil dışında
  return m;
}

// ---------------- Pil ----------------
float pil_volt() {
  return analogReadMilliVolts(PIN_VBAT) * 2.0f / 1000.0f;   // 100k/100k bölücü (TASARIM §5)
}

}  // namespace donanim
