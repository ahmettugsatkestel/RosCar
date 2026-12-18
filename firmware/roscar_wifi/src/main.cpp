// RosCar v2 — WiFi (UDP) firmware, ESP32-S3-DevKitC-1
//
// Görevler: iki N20 motor (TB6612FNG) için tekerlek hız denetimi (PI, enkoderden),
// LSM6DS3 ile yaw (gyro Z tümlevi), üç VL53L0X (ön J1, sol J7, sağ J8) sürekli ölçüm, pil gerilimi,
// kamera kartına (J4, UART) Wi-Fi bilgisi verme ve kameranın IP'sini PC'ye bildirme.
// Bilgisayardaki `roscar_kopru` düğümü (ROS 2) bu verileri /odom, /imu, /vl53l0x*/scan, /kamera/url'ye çevirir.
//
// Pinler TASARIM.md §5'ten. Yön/kanal düzeltmeleri "C" komutuyla verilir ve NVS'ye kaydedilir
// (yeniden yüklemeye gerek yok).
//
// UDP protokolü (araç portu 8888, ASCII, bir paket = bir satır):
//   PC -> araç  "V <sol> <sag>"      teker hedef hızı, enkoder tik/s (ileri +)
//               "P <sol> <sag>"      ham PWM -1023..1023 (test; denetim kapalı)
//               "S"                  dur
//               "K <kp> <ki> <kf> <olu>"   hız denetimi kazançları
//               "C <sol_A> <sol_ters> <sag_ters> <sol_enk_ters> <sag_enk_ters> <imu_ters> [<enk_takas>]"  (0/1, kaydedilir)
//               "Z"                  yaw'ı sıfırla, gyro sapmasını yeniden ölç (araç dururken)
//               "?"                  ayarları "A,..." satırıyla döndür
//   Araç -> PC  "T,ms,encL,encR,yaw,gz,mm,rseq,vbat_mV,pwmL,pwmR,imu_ok,tof_ok,mmSol,seqSol,mmSag,seqSag,solOk,sagOk"  50 Hz
//               (ilk 13 alan eski sürümle aynı; sol/sağ = J7/J8, fiziksel taraf)
//               "U,<kamera görüntü adresi>"  2 s'de bir, kamera IP aldıysa (http://<ip>:81/stream)
//   Yayın       "ROSCAR <ip>" -> 255.255.255.255:8889, PC bağlı değilken saniyede bir
// 400 ms komut gelmezse motorlar durur.
#include <Arduino.h>
#include <ESP32Encoder.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <VL53L0X.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <driver/gpio.h>

#if __has_include("wifi_ayar.h")
#include "wifi_ayar.h"
#else
#include "wifi_ayar.ornek.h"
#endif

// ---------- pinler (TASARIM.md §5) ----------
constexpr int PWMA = 7, AIN2 = 15, AIN1 = 16, STBY = 17, BIN1 = 18, BIN2 = 8, PWMB = 9;
constexpr int ENC_LA = 4, ENC_LB = 5, ENC_RA = 13, ENC_RB = 12;
constexpr int I2C_SDA = 47, I2C_SCL = 48;
constexpr int XSHUT_L = 40, XSHUT_R = 39;
constexpr int VBAT_ADC = 1;
constexpr int RGB_LED = 38;
constexpr int KAM_RX = 41, KAM_TX = 42;          // J4: kameranın TX'i (GPIO21) -> 41, RX'i (GPIO14) <- 42
constexpr uint32_t KAM_BAUD = 921600;

constexpr uint16_t PORT_ARAC = 8888, PORT_YAYIN = 8889;
constexpr int PWM_MAX = 1023;
constexpr uint32_t KOMUT_ZAMAN_ASIMI_MS = 400;

// ---------- ayarlar (NVS) ----------
struct Ayar {
  bool sol_A = true;          // sol motor TB6612 A kanalında mı
  bool sol_ters = false, sag_ters = false;          // motor yönü
  bool sol_enk_ters = false, sag_enk_ters = false;  // enkoder yönü
  bool imu_ters = false;      // gyro Z işareti
  bool enk_takas = false;     // enkoder kabloları tekerler arasında yer değiştirmiş
  float kp = 0.25f, ki = 2.0f, kf = 0.45f, olu = 150.0f;
} ayar;
Preferences nvs;

ESP32Encoder encL, encR;
// 0 = ön (J1), 1 = sol (J7, XSHUT 40), 2 = sağ (J8, XSHUT 39). Adresler: ön 0x30, sol 0x31, sağ 0x32.
constexpr int TOF_SAYI = 3;
constexpr uint8_t TOF_ADRES[TOF_SAYI] = {0x30, 0x31, 0x32};
constexpr int TOF_XSHUT[TOF_SAYI] = {-1, XSHUT_L, XSHUT_R};
const char *const TOF_AD[TOF_SAYI] = {"on", "sol", "sag"};
VL53L0X tofs[TOF_SAYI];
bool tof_var[TOF_SAYI] = {false, false, false};
uint16_t tofmm[TOF_SAYI] = {0, 0, 0};
uint32_t tofseq[TOF_SAYI] = {0, 0, 0};
WiFiUDP udp;

bool imu_ok = false, tof_ok = false;   // tof_ok = ön sensör
uint8_t imu_adr = 0x6A;
float gyro_sapma = 0.0f, yaw = 0.0f, gz = 0.0f;  // rad, rad/s
uint32_t son_gyro_us = 0;


enum Kip { DUR, HIZ, HAM } kip = DUR;
float hedefL = 0, hedefR = 0;     // tik/s
float hamL = 0, hamR = 0;         // PWM
float olcL = 0, olcR = 0;         // tik/s (süzülmüş)
float integL = 0, integR = 0;
int pwmL = 0, pwmR = 0;
int64_t onceL = 0, onceR = 0;
uint32_t son_denetim_us = 0, son_komut_ms = 0, son_telemetri_ms = 0, son_yayin_ms = 0;

IPAddress pc_ip;
uint16_t pc_port = 0;

// ---------- yardımcılar ----------
void led(uint8_t r, uint8_t g, uint8_t b) { neopixelWrite(RGB_LED, r, g, b); }

void ayarYukle() {
  nvs.begin("roscar", true);
  ayar.sol_A = nvs.getBool("solA", ayar.sol_A);
  ayar.sol_ters = nvs.getBool("solT", ayar.sol_ters);
  ayar.sag_ters = nvs.getBool("sagT", ayar.sag_ters);
  ayar.sol_enk_ters = nvs.getBool("solE", ayar.sol_enk_ters);
  ayar.sag_enk_ters = nvs.getBool("sagE", ayar.sag_enk_ters);
  ayar.imu_ters = nvs.getBool("imuT", ayar.imu_ters);
  ayar.enk_takas = nvs.getBool("enkX", ayar.enk_takas);
  ayar.kp = nvs.getFloat("kp", ayar.kp);
  ayar.ki = nvs.getFloat("ki", ayar.ki);
  ayar.kf = nvs.getFloat("kf", ayar.kf);
  ayar.olu = nvs.getFloat("olu", ayar.olu);
  nvs.end();
}

void ayarKaydet() {
  nvs.begin("roscar", false);
  nvs.putBool("solA", ayar.sol_A);
  nvs.putBool("solT", ayar.sol_ters);
  nvs.putBool("sagT", ayar.sag_ters);
  nvs.putBool("solE", ayar.sol_enk_ters);
  nvs.putBool("sagE", ayar.sag_enk_ters);
  nvs.putBool("imuT", ayar.imu_ters);
  nvs.putBool("enkX", ayar.enk_takas);
  nvs.putFloat("kp", ayar.kp);
  nvs.putFloat("ki", ayar.ki);
  nvs.putFloat("kf", ayar.kf);
  nvs.putFloat("olu", ayar.olu);
  nvs.end();
}

int64_t tikL() {
  int64_t c = ayar.enk_takas ? encR.getCount() : encL.getCount();
  return ayar.sol_enk_ters ? -c : c;
}
int64_t tikR() {
  int64_t c = ayar.enk_takas ? encL.getCount() : encR.getCount();
  return ayar.sag_enk_ters ? -c : c;
}

// ---------- motorlar ----------
// kanal 0 = A (PWMA, AIN1, AIN2), 1 = B (PWMB, BIN1, BIN2); ledc kanalı = kanal
void kanalSur(int kanal, int pwm) {
  int in1 = kanal == 0 ? AIN1 : BIN1, in2 = kanal == 0 ? AIN2 : BIN2;
  if (pwm > 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (pwm < 0) { digitalWrite(in1, LOW); digitalWrite(in2, HIGH); }
  else { digitalWrite(in1, LOW); digitalWrite(in2, LOW); }   // serbest bırak
  ledcWrite(kanal, min(abs(pwm), PWM_MAX));
}

void motorlar(int sol, int sag) {
  pwmL = constrain(sol, -PWM_MAX, PWM_MAX);
  pwmR = constrain(sag, -PWM_MAX, PWM_MAX);
  int s = ayar.sol_ters ? -pwmL : pwmL, g = ayar.sag_ters ? -pwmR : pwmR;
  kanalSur(ayar.sol_A ? 0 : 1, s);
  kanalSur(ayar.sol_A ? 1 : 0, g);
  digitalWrite(STBY, (pwmL || pwmR) ? HIGH : LOW);
}

float pi(float hedef, float olc, float &integ, float dt) {
  if (hedef == 0.0f) { integ = 0; return 0; }
  float e = hedef - olc;
  integ = constrain(integ + e * dt, -400.0f / max(ayar.ki, 0.01f), 400.0f / max(ayar.ki, 0.01f));
  float u = ayar.kf * hedef + ayar.kp * e + ayar.ki * integ;
  u += (hedef > 0 ? 1 : -1) * ayar.olu;
  // ters yönde sürme yok: yavaşlarken motoru sıfıra bırak
  if ((hedef > 0 && u < 0) || (hedef < 0 && u > 0)) u = 0;
  return u;
}

void denetim() {   // 100 Hz
  uint32_t simdi = micros();
  float dt = (simdi - son_denetim_us) * 1e-6f;
  if (dt < 0.01f) return;
  son_denetim_us = simdi;
  int64_t l = tikL(), r = tikR();
  olcL = 0.6f * olcL + 0.4f * (l - onceL) / dt;
  olcR = 0.6f * olcR + 0.4f * (r - onceR) / dt;
  onceL = l; onceR = r;

  if (kip != DUR && millis() - son_komut_ms > KOMUT_ZAMAN_ASIMI_MS) kip = DUR;
  if (kip == HIZ) motorlar((int)pi(hedefL, olcL, integL, dt), (int)pi(hedefR, olcR, integR, dt));
  else if (kip == HAM) motorlar((int)hamL, (int)hamR);
  else { integL = integR = 0; motorlar(0, 0); }
}

// ---------- LSM6DS3 ----------
bool imuYaz(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(imu_adr); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool imuOku(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(imu_adr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imu_adr, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool imuBaslat() {
  for (uint8_t a : {0x6A, 0x6B}) {
    imu_adr = a;
    uint8_t kim = 0;
    if (imuOku(0x0F, &kim, 1) && (kim == 0x69 || kim == 0x6A)) {
      imuYaz(0x12, 0x44);   // CTRL3_C: BDU, IF_INC
      imuYaz(0x10, 0x40);   // CTRL1_XL: 104 Hz, ±2 g
      imuYaz(0x11, 0x54);   // CTRL2_G: 208 Hz, 500 dps
      Serial.printf("[IMU] LSM6DS3 0x%02X (WHO_AM_I 0x%02X)\n", a, kim);
      return true;
    }
  }
  Serial.println("[IMU] bulunamadi");
  return false;
}

bool gyroZ(float &rad_s) {    // yeni örnek varsa true
  uint8_t durum;
  if (!imuOku(0x1E, &durum, 1) || !(durum & 0x02)) return false;
  uint8_t b[2];
  if (!imuOku(0x26, b, 2)) return false;
  int16_t ham = (int16_t)(b[1] << 8 | b[0]);
  rad_s = ham * 0.0175f * DEG_TO_RAD * (ayar.imu_ters ? -1 : 1);   // 17,5 mdps/LSB
  return true;
}

void gyroKalibre() {
  if (!imu_ok) return;
  float top = 0; int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 1200) {
    float g;
    if (gyroZ(g)) { top += g; n++; }
    delay(2);
  }
  gyro_sapma = n ? top / n : 0;
  yaw = 0;
  son_gyro_us = micros();
  Serial.printf("[IMU] gyro sapmasi %.4f rad/s (%d ornek)\n", gyro_sapma, n);
}

void imuGuncelle() {
  if (!imu_ok) return;
  float g;
  if (!gyroZ(g)) return;
  uint32_t simdi = micros();
  float dt = (simdi - son_gyro_us) * 1e-6f;
  son_gyro_us = simdi;
  // araç kıpırdamıyorsa sapmayı yavaşça izle
  if (kip == DUR && fabsf(olcL) < 1 && fabsf(olcR) < 1 && fabsf(g - gyro_sapma) < 0.05f)
    gyro_sapma = 0.998f * gyro_sapma + 0.002f * g;
  gz = g - gyro_sapma;
  if (dt > 0 && dt < 0.1f) yaw += gz * dt;
  if (yaw > PI) yaw -= 2 * PI;
  if (yaw < -PI) yaw += 2 * PI;
}

// ---------- VL53L0X (üç sensör) ----------
bool adresVar(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

bool tofAc(int i, uint8_t bulunan) {   // sensör 'bulunan' adreste: başlat, kendi adresine taşı
  VL53L0X &t = tofs[i];
  if (bulunan != 0x29) t.setAddress(bulunan);   // nesne o adresi kullansın (0x29 boş: bu yazma boşa gider)
  t.setTimeout(100);
  if (!t.init()) return false;
  if (bulunan != TOF_ADRES[i]) t.setAddress(TOF_ADRES[i]);
  t.setMeasurementTimingBudget(33000);
  t.startContinuous();
  Serial.printf("[TOF] %s 0x%02X\n", TOF_AD[i], TOF_ADRES[i]);
  return true;
}

void tofBaslat() {
  // 1. yanlar kapalı (XSHUT LOW: sensör sıfırlanır, 0x29'a döner)
  pinMode(XSHUT_L, OUTPUT); digitalWrite(XSHUT_L, LOW);
  pinMode(XSHUT_R, OUTPUT); digitalWrite(XSHUT_R, LOW);
  delay(10);
  // 2. ön: yeni açıldıysa 0x29'da, yalnız ESP resetlendiyse 0x30'da kalmıştır
  if (adresVar(0x29)) tof_var[0] = tofAc(0, 0x29);
  else if (adresVar(TOF_ADRES[0])) tof_var[0] = tofAc(0, TOF_ADRES[0]);
  // 3-4. yanlar sırayla: XSHUT HIGH -> 0x29'da açılır -> kendi adresine
  for (int i = 1; i < TOF_SAYI; i++) {
    digitalWrite(TOF_XSHUT[i], HIGH);
    delay(10);
    if (adresVar(0x29)) tof_var[i] = tofAc(i, 0x29);
    if (!tof_var[i]) digitalWrite(TOF_XSHUT[i], LOW);   // takılı değil: kapalı kalsın
  }
  for (int i = 0; i < TOF_SAYI; i++)
    if (!tof_var[i]) Serial.printf("[TOF] %s bulunamadi\n", TOF_AD[i]);
  tof_ok = tof_var[0];
}

void tofGuncelle() {   // bloklamadan: sonuç hazırsa oku
  for (int i = 0; i < TOF_SAYI; i++) {
    if (!tof_var[i]) continue;
    VL53L0X &t = tofs[i];
    uint8_t kesme = t.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
    if (t.last_status != 0 || (kesme & 0x07) == 0) continue;
    uint16_t mm = t.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
    bool okundu = t.last_status == 0;          // I2C hatasında yanlış (0) mesafe yayınlama
    t.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
    if (!okundu) continue;
    tofmm[i] = mm;
    tofseq[i]++;
  }
}

// ---------- kamera kartı (J4, UART1) ----------
// Ana kart -> kamera: "W <ağ>\t<şifre>" (Wi-Fi'ye bağlan), "?" (durum)
// Kamera -> ana kart: "KAMERA DURUM hiz=.. ip=<ip|yok> izleyici=.. wifi=.." 2 s'de bir, "KAMERA HAZIR ..." açılışta
HardwareSerial &kam = Serial1;
char kam_satir[160];
uint8_t kam_sl = 0;
char kam_ip[16] = "";
uint32_t kam_son_ms = 0, kam_wifi_ms = 0, kam_deneme_ms = 0, kam_url_ms = 0;
bool kam_ters = false;

void kamAc() {
  int rx = kam_ters ? KAM_TX : KAM_RX, tx = kam_ters ? KAM_RX : KAM_TX;
  kam.end();
  kam.begin(KAM_BAUD, SERIAL_8N1, rx, tx);
  gpio_pullup_en((gpio_num_t)rx);             // kamera takılı değilken RX boşta kalmasın (pinMode UART'ı koparır)
  kam.print("\n?\n");
  kam_deneme_ms = millis();
}

void kamWifiYolla() {
  // Bilgisayarın da bağlı olduğu ağ: hotspot tanımlıysa o, değilse aracın kendi ağı
  if (strlen(WIFI_SSID) > 0) kam.printf("W %s\t%s\n", WIFI_SSID, WIFI_SIFRE);
  else kam.print("W RosCar_v2\troscar1234\n");
  kam_wifi_ms = millis();
}

void kamSatir(const char *s) {
  if (strncmp(s, "KAMERA", 6) != 0) return;
  bool ilk = kam_son_ms == 0;
  kam_son_ms = millis();
  if (ilk) Serial.printf("[KAMERA] baglandi%s\n", kam_ters ? " (J4 RX/TX ters takili, yazilim degistirdi)" : "");
  if (strncmp(s, "KAMERA DURUM", 12) == 0) {
    const char *p = strstr(s, "ip=");
    if (!p) return;
    p += 3;
    char ip[16]; size_t i = 0;
    while (*p && *p != ' ' && i + 1 < sizeof ip) ip[i++] = *p++;
    ip[i] = 0;
    if (strcmp(ip, "yok") == 0) ip[0] = 0;
    if (strcmp(ip, kam_ip) != 0) {
      strlcpy(kam_ip, ip, sizeof kam_ip);
      if (kam_ip[0]) Serial.printf("[KAMERA] IP %s -> http://%s:81/stream\n", kam_ip, kam_ip);
    }
    return;
  }
  Serial.printf("[KAMERA] %s\n", s);
  if (strncmp(s, "KAMERA HAZIR", 12) == 0) { kam_ip[0] = 0; kamWifiYolla(); }
}

void kamGuncelle() {
  while (kam.available()) {
    char c = kam.read();
    if (c == '\n' || c == '\r') {
      if (kam_sl) { kam_satir[kam_sl] = 0; kamSatir(kam_satir); kam_sl = 0; }
    } else if (kam_sl < sizeof kam_satir - 1) {
      kam_satir[kam_sl++] = c;
    } else {
      kam_sl = 0;
    }
  }
  // hiç satır gelmediyse 5 s'de bir RX/TX'i değiştirip dene (kablo düz takılmış olabilir)
  if (!kam_son_ms && millis() - kam_deneme_ms > 5000) { kam_ters = !kam_ters; kamAc(); }
  // kamera bağlı ama IP yok: Wi-Fi bilgisini 3 s'de bir yeniden yolla
  if (kam_son_ms && !kam_ip[0] && millis() - kam_wifi_ms > 3000) kamWifiYolla();
  if (kam_son_ms && millis() - kam_son_ms > 8000) kam_ip[0] = 0;   // kamera sustu
}

// ---------- WiFi / UDP ----------
void wifiBaslat() {
  // Kendi ağı (RosCar_v2) hep açık; hotspot tanımlıysa ona da bağlanmayı arka planda dener.
  // Hotspot sonradan açılsa ya da bir an kopsa da araç kendiliğinden bağlanır.
  WiFi.setSleep(false);
  WiFi.mode(strlen(WIFI_SSID) > 0 ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP("RosCar_v2", "roscar1234");
  Serial.printf("[WIFI] AP RosCar_v2 / roscar1234, IP %s\n", WiFi.softAPIP().toString().c_str());
  if (strlen(WIFI_SSID) > 0) {
    WiFi.setHostname("roscar");
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_SIFRE);
    Serial.printf("[WIFI] '%s' agina baglaniyor", WIFI_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
      led(20, 0, 0); delay(250); led(0, 0, 0); delay(250);
      Serial.print(".");
    }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED)
      Serial.printf("[WIFI] baglandi, IP %s\n", WiFi.localIP().toString().c_str());
    else
      Serial.println("[WIFI] simdilik baglanamadi, arka planda denemeye devam");
  }
}

void wifiIzle() {   // hotspot bağlantısı gelip gidince seri ekrana yaz, kopunca yeniden dene
  static bool bagliydi = false;
  static uint32_t son_deneme = 0;
  if (strlen(WIFI_SSID) == 0) return;
  bool bagli = WiFi.status() == WL_CONNECTED;
  if (bagli && !bagliydi)
    Serial.printf("[WIFI] '%s' baglandi, IP %s\n", WIFI_SSID, WiFi.localIP().toString().c_str());
  if (!bagli && bagliydi) Serial.println("[WIFI] hotspot koptu");
  if (!bagli && millis() - son_deneme > 15000) {
    son_deneme = millis();
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_SIFRE);
  }
  bagliydi = bagli;
}

void ayarlariGonder() {
  if (!pc_port) return;
  char s[160];
  snprintf(s, sizeof s, "A,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.1f,%d,%d,%.4f,%d",
           ayar.sol_A, ayar.sol_ters, ayar.sag_ters, ayar.sol_enk_ters, ayar.sag_enk_ters,
           ayar.imu_ters, ayar.kp, ayar.ki, ayar.kf, ayar.olu, imu_ok, tof_ok, gyro_sapma, ayar.enk_takas);
  udp.beginPacket(pc_ip, pc_port); udp.print(s); udp.endPacket();
}

void komutIsle(char *s) {
  float a, b, c, d;
  int i[7];
  switch (s[0]) {
    case 'V':
      if (sscanf(s + 1, "%f %f", &a, &b) == 2) { hedefL = a; hedefR = b; kip = HIZ; son_komut_ms = millis(); }
      break;
    case 'P':
      if (sscanf(s + 1, "%f %f", &a, &b) == 2) { hamL = a; hamR = b; kip = HAM; son_komut_ms = millis(); }
      break;
    case 'S': kip = DUR; break;
    case 'K':
      if (sscanf(s + 1, "%f %f %f %f", &a, &b, &c, &d) == 4) {
        ayar.kp = a; ayar.ki = b; ayar.kf = c; ayar.olu = d; ayarKaydet();
      }
      ayarlariGonder();
      break;
    case 'C':
      i[6] = ayar.enk_takas;
      if (sscanf(s + 1, "%d %d %d %d %d %d %d", &i[0], &i[1], &i[2], &i[3], &i[4], &i[5], &i[6]) >= 6) {
        ayar.sol_A = i[0]; ayar.sol_ters = i[1]; ayar.sag_ters = i[2];
        ayar.sol_enk_ters = i[3]; ayar.sag_enk_ters = i[4]; ayar.imu_ters = i[5];
        ayar.enk_takas = i[6];
        ayarKaydet();
        onceL = tikL(); onceR = tikR(); olcL = olcR = 0;
      }
      ayarlariGonder();
      break;
    case 'Z': kip = DUR; motorlar(0, 0); delay(200); gyroKalibre(); ayarlariGonder(); break;
    case '?': ayarlariGonder(); break;
  }
}

void udpOku() {
  int n;
  while ((n = udp.parsePacket()) > 0) {
    char buf[128];
    int k = udp.read(buf, sizeof buf - 1);
    if (k <= 0) continue;
    buf[k] = 0;
    if (pc_ip != udp.remoteIP() || pc_port != udp.remotePort())
      Serial.printf("[UDP] PC %s:%u\n", udp.remoteIP().toString().c_str(), udp.remotePort());
    pc_ip = udp.remoteIP();
    pc_port = udp.remotePort();
    son_yayin_ms = millis();   // PC konuşuyor: yayına gerek yok
    komutIsle(buf);
  }
}

void telemetri() {
  if (!pc_port || millis() - son_telemetri_ms < 20) return;
  son_telemetri_ms = millis();
  int vbat = analogReadMilliVolts(VBAT_ADC) * 2;   // 100k/100k bölücü
  char s[224];
  snprintf(s, sizeof s, "T,%lu,%lld,%lld,%.5f,%.5f,%u,%lu,%d,%d,%d,%d,%d",
           (unsigned long)millis(), (long long)tikL(), (long long)tikR(), yaw, gz,
           tofmm[0], (unsigned long)tofseq[0], vbat, pwmL, pwmR, imu_ok, tof_ok);
  size_t n = strlen(s);
  snprintf(s + n, sizeof s - n, ",%u,%lu,%u,%lu,%d,%d", tofmm[1], (unsigned long)tofseq[1], tofmm[2],
           (unsigned long)tofseq[2], tof_var[1], tof_var[2]);
  udp.beginPacket(pc_ip, pc_port); udp.print(s); udp.endPacket();
  if (kam_ip[0] && millis() - kam_url_ms > 2000) {
    kam_url_ms = millis();
    udp.beginPacket(pc_ip, pc_port); udp.printf("U,http://%s:81/stream", kam_ip); udp.endPacket();
  }
}

void yayin() {   // PC'nin aracı bulması için: hem hotspot'a hem kendi ağına
  if (millis() - son_yayin_ms < 1000) return;
  son_yayin_ms = millis();
  if (WiFi.status() == WL_CONNECTED) {
    udp.beginPacket(WiFi.broadcastIP(), PORT_YAYIN);
    udp.printf("ROSCAR %s", WiFi.localIP().toString().c_str());
    udp.endPacket();
  }
  if (WiFi.softAPgetStationNum() > 0) {
    udp.beginPacket(IPAddress(192, 168, 4, 255), PORT_YAYIN);
    udp.printf("ROSCAR %s", WiFi.softAPIP().toString().c_str());
    udp.endPacket();
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== RosCar v2 WiFi ===");
  led(20, 0, 0);

  // motorlar kapalı başla (STBY'nin 10k aşağı çekmesi de var)
  for (int p : {AIN1, AIN2, BIN1, BIN2, STBY}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  ledcSetup(0, 20000, 10); ledcAttachPin(PWMA, 0);
  ledcSetup(1, 20000, 10); ledcAttachPin(PWMB, 1);
  ayarYukle();

  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  encL.attachHalfQuad(ENC_LA, ENC_LB);
  encR.attachHalfQuad(ENC_RA, ENC_RB);
  encL.clearCount(); encR.clearCount();

  analogSetPinAttenuation(VBAT_ADC, ADC_11db);

  Wire.begin(I2C_SDA, I2C_SCL, 200000);
  Wire.setTimeOut(20);
  imu_ok = imuBaslat();
  tofBaslat();
  gyroKalibre();

  kamAc();

  wifiBaslat();
  kamWifiYolla();
  MDNS.begin("roscar");
  udp.begin(PORT_ARAC);
  son_denetim_us = micros();
  Serial.println("[HAZIR] UDP 8888");
}

void loop() {
  udpOku();
  static uint32_t son_imu_us = 0, son_tof_ms = 0;
  if (micros() - son_imu_us >= 4000) { son_imu_us = micros(); imuGuncelle(); }    // gyro 208 Hz
  if (millis() - son_tof_ms >= 5) { son_tof_ms = millis(); tofGuncelle(); }      // VL53L0X ~30 Hz
  denetim();
  kamGuncelle();
  telemetri();
  if (millis() - son_komut_ms > 2000) yayin();
  wifiIzle();

  // LED: mavi = PC bekleniyor, yeşil = PC bağlı, sarı = sürüyor
  static uint32_t son_led = 0;
  if (millis() - son_led > 200) {
    son_led = millis();
    bool pc = millis() - son_komut_ms < 1000;
    if (pwmL || pwmR) led(20, 15, 0);
    else if (pc) led(0, 20, 0);
    else led(0, 0, 20);
  }
  delay(1);
}
