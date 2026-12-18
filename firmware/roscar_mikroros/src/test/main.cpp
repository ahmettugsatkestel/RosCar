// RosCar v2 — donanım testi ve ölçüm yazılımı (micro-ROS YOK, yalnız USB seri 115200).
// Amaç: ayarlar.h'deki "ÖLÇ" değerlerini bulmak ve dönerek taramayı ROS'tan önce denemek.
// Yükle: pio run -e test -t upload   Aç: pio device monitor   (ya da Arduino IDE seri monitörü, 115200, "Newline")
// Komut listesi için "?" yaz. Sıra KURULUM.md Adım 3'te.
#include <Arduino.h>
#include <math.h>
#include "ayarlar.h"
#include "donanim.h"
#include "surus.h"
#include "tarama.h"
#include "kamera.h"
#include <Wire.h>
#if __has_include("wifi_bilgi.h")
#include "wifi_bilgi.h"                              // varsa kamera aynı ağa bağlanır (yalnız görüntü için)
#endif
using namespace donanim;

static const float METRE_DARBE = ENKODER_DARBE_TUR > 0 ? 3.14159265f * TEKER_CAP_M / ENKODER_DARBE_TUR : 0;

// Son dönüş ve düz gidiş denemesinin ölçümleri (x / y komutları bunlarla düzeltme önerir).
static bool hat_bozuk = false;
static float son_donus_gyro = 0, son_donus_enk = 0, son_gidis_odo = 0;

static void yardim() {
  Serial.println(R"(
--- RosCar test komutları ---
 i            I2C tara (0x30/0x31/0x32 VL53L0X ön/sol/sağ, 0x6A LSM6DS3 görünmeli)
 k            I2C hattını 15 s izle (SDA/SCL boşta 1 olmalı)
 m            VL53L0X'ler: 20 satır ölçüm (ön / sol / sağ)
 b            VL53L0X'leri yeniden aç (kablo sonradan takıldıysa)
 j            yan sensör teşhisi: XSHUT teli ve 0x29 cevabı (sol/sağ ayrı)
 c            kamera bağlantısı (J4): durum, IP, kare hızı
 c <komut>    kameraya ayar komutu yolla (ör. c k parlak 50)
 f / f+ / f-  kameradan J4 ile kare al: tek / sürekli / dur (USB'ye RCAM olarak)
 g            gyro: 15 s yön göster. Aracı elle SOLA (saat yönü tersine) 90° çevir -> +90 olmalı
 e            enkoder: 20 s sayıları göster. Tekeri elle İLERİ 10 tur çevir -> sayı/10 = ENKODER_DARBE_TUR
 s [yüzde]    sol motor 1 s (vars. 30). Teker İLERİ dönmeli, sayı ARTMALI
 d [yüzde]    sağ motor 1 s
 h            azami hız: iki motor %100, 2 s.  ARACI HAVAYA KALDIR
 r            ölü bölge: PWM yavaşça artar, teker kıpırdayınca yazar (araç yerde)
 p            pil gerilimi
 v <v> <w> <s>  hız denetimiyle sür: v m/s, w rad/s, s saniye (ör. v 0.1 0 3 = 30 cm ileri)
 y <cm>       son "v" denemesinde cetvelle ölçtüğün yol -> TEKER_CAP_M önerisi
 n [tur]      gyro ile yerinde N tur dön (vars. 3); sonra başlangıç yönünden farkı "x" ile yaz
 x <derece>   son "n" dönüşünde araç fazla döndüyse +, eksik döndüyse - -> GYRO_OLCEK ve TEKER_ARASI_M önerisi
 t            dönerek tarama (araç yerde, etrafı açık); sonuç "T" satırları (araclar/tarama_ciz.py çizer)
 o            odometri
)");
}

static String satir_oku() {
  static String s;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (s.length()) { String r = s; s = ""; return r; }
    } else s += c;
  }
  return "";
}

static void bekle_guncelle(uint32_t ms) {
  uint32_t t = millis();
  while (millis() - t < ms) { surus::guncelle(); tarama::guncelle(); delay(1); }
}

static void mesafe_yaz(float r) {
  if (isinf(r)) Serial.print("     >1200");
  else if (isnan(r)) Serial.print("      HATA");
  else Serial.printf("%10.0f", r * 1000);
}

static void test_mesafe() {
  if (!tof_sayisi()) { Serial.println("VL53L0X açılmadı: 'i' ile bak, 'b' ile yeniden aç, KURULUM.md 'sensör bulunamadı'"); return; }
  Serial.println("         ön       sol       sağ   (mm; elini 10 cm'ye koy: ~100)");
  float son[TOF_SAYI] = {NAN, NAN, NAN};
  for (int satir = 0; satir < 20;) {
    bool yeni = false;
    for (int i = 0; i < TOF_SAYI; i++)
      if (tof_hazir(i)) { son[i] = tof_oku(i); yeni = true; }
    static uint32_t t = 0;
    if (yeni && millis() - t >= 100) {
      t = millis();
      Serial.printf("  %2d", ++satir);
      for (int i = 0; i < TOF_SAYI; i++) {
        if (tof_var(i)) mesafe_yaz(son[i]);
        else Serial.print("       yok");
      }
      Serial.println();
    }
    delay(2);
  }
}

static void test_gyro() {
  float g, top = 0;
  int n = 0;
  if (!imu_gyro_z(g)) { Serial.println("LSM6DS3 okunamadı ('i' ile bak)"); return; }
  Serial.println("Kıpırdatma, 1 s sapma ölçülüyor...");
  for (int i = 0; i < 200; i++) { if (imu_gyro_z(g)) { top += g; n++; } delay(5); }
  float sapma = top / n, yon = 0;
  Serial.println("Şimdi aracı elle SOLA (yukarıdan bakınca saat yönü tersine) 90° çevir:");
  uint32_t t = micros(), t_yaz = millis();
  while (millis() - t_yaz < 15000) {
    if (imu_gyro_z(g)) { uint32_t s = micros(); yon += (g - sapma) * (s - t) * 1e-6f; t = s; }
    static uint32_t son = 0;
    if (millis() - son > 250) { son = millis(); Serial.printf("  yön %+7.1f°\n", yon * RAD_TO_DEG); }
    delay(4);
  }
  Serial.println("Sola 90° çevirince ~+90 olmalı. -90 çıkıyorsa ayarlar.h: GYRO_Z_ISARET = -1.0f");
}

static void test_enkoder() {
  int64_t s0 = enkoder(SOL), r0 = enkoder(SAG);
  Serial.println("20 s: tekeri elle İLERİ yönde tam 10 tur çevir (tekere bant/işaret koy).");
  for (int i = 0; i < 40; i++) {
    Serial.printf("  sol %8lld   sağ %8lld\n", enkoder(SOL) - s0, enkoder(SAG) - r0);
    delay(500);
  }
  Serial.println("ENKODER_DARBE_TUR = (sayı / 10). İleri çevirince sayı eksi ise o tarafın ENK_TERS = true.");
}

static void test_motor(int taraf, float yuzde) {
  int64_t c0 = enkoder(taraf);
  motor_yaz(taraf, yuzde / 100);
  delay(1000);
  motorlar_dur();
  delay(200);
  int64_t d = enkoder(taraf) - c0;
  Serial.printf("%s motor %%%.0f, 1 s: enkoder %+lld\n", taraf == SOL ? "SOL" : "SAĞ", yuzde, d);
  Serial.println("  Teker aracı İLERİ götürecek yönde döndü mü? Hayır -> o tarafın MOTOR_TERS = true.");
  Serial.println("  İleri döndüğü hâlde sayı eksi -> o tarafın ENK_TERS = true. (Değiştirince yeniden yükle, tekrar dene.)");
}

static void test_azami_hiz() {
  Serial.println("ARAÇ HAVADA MI? 3 s sonra iki motor %100...");
  delay(3000);
  motor_yaz(SOL, 1);
  motor_yaz(SAG, 1);
  delay(1000);                                  // hızlansın
  int64_t s0 = enkoder(SOL), r0 = enkoder(SAG);
  delay(1000);
  float ds = enkoder(SOL) - s0, dr = enkoder(SAG) - r0;
  motorlar_dur();
  Serial.printf("  sol %.0f darbe/s, sağ %.0f darbe/s, pil %.2f V\n", ds, dr, pil_volt());
  if (ENKODER_DARBE_TUR > 0) {
    float vs = ds * METRE_DARBE, vr = dr * METRE_DARBE;
    Serial.printf("  sol %.3f m/s (%.0f dev/dk), sağ %.3f m/s (%.0f dev/dk)\n", vs, ds / ENKODER_DARBE_TUR * 60, vr, dr / ENKODER_DARBE_TUR * 60);
    Serial.printf("  -> ayarlar.h: TEKER_MAKS_HIZ = %.3ff  (yavaş olan teker)\n", fminf(fabsf(vs), fabsf(vr)));
  } else {
    Serial.println("  Önce ENKODER_DARBE_TUR'u ölç ('e'), yaz, yükle, sonra 'h'yi tekrarla.");
  }
}

static void test_olu_bolge() {
  for (int t = 0; t < 2; t++) {
    int64_t c0 = enkoder(t);
    float bulunan = -1;
    for (int p = 2; p <= 60; p++) {
      motor_yaz(t, p / 100.0f);
      delay(150);
      if (llabs(enkoder(t) - c0) > 5) { bulunan = p / 100.0f; break; }
    }
    motorlar_dur();
    delay(300);
    Serial.printf("  %s: %s\n", t == SOL ? "sol" : "sağ", bulunan < 0 ? "%60'a kadar dönmedi (kablo / sürücü?)" : String(bulunan, 2).c_str());
  }
  Serial.println("  -> MOTOR_OLU_BOLGE = ikisinin büyüğü (yerde ölç; havada daha düşük çıkar).");
}

static void test_sur(float v, float w, float sn) {
  if (!surus::ayarlar_tamam()) { Serial.println("Önce ENKODER_DARBE_TUR ve TEKER_MAKS_HIZ ölçülüp yazılmalı."); return; }
  surus::Konum k0 = surus::konum();
  surus::hedef(v, w);
  bekle_guncelle(sn * 1000);
  surus::dur();
  bekle_guncelle(800);
  surus::Konum k = surus::konum();
  son_gidis_odo = hypot(k.x - k0.x, k.y - k0.y);
  Serial.printf("  odometri: %.1f cm yol, %+.1f° dönüş\n", son_gidis_odo * 100, (k.teta - k0.teta) * RAD_TO_DEG);
  Serial.println("  Düz gidişte cetvelle ölç ve 'y <cm>' yaz.");
}

static void test_donus(int tur) {
  if (!surus::ayarlar_tamam()) { Serial.println("Önce ENKODER_DARBE_TUR ve TEKER_MAKS_HIZ ölçülüp yazılmalı."); return; }
  if (!surus::imu_var()) { Serial.println("IMU yok: dönüş kalibrasyonu gyro ister."); return; }
  Serial.println("Aracın yönünü işaretle (kenarına bir cetvel / çizgi). Dönüyor...");
  bekle_guncelle(500);
  double t0 = surus::konum().teta;
  int64_t s0 = enkoder(SOL), r0 = enkoder(SAG);
  surus::hedef(0, TARAMA_ACISAL_HIZ * 1.5f);
  uint32_t t_bas = millis(), sinir = 3000 + 3000.0f * tur * 2 * PI / (TARAMA_ACISAL_HIZ * 1.5f);
  while (surus::konum().teta - t0 < tur * 2 * PI && millis() - t_bas < sinir) { surus::guncelle(); delay(1); }
  surus::dur();
  if (millis() - t_bas >= sinir) Serial.println("  ⚠ süre aşıldı: araç dönemiyor (teker kayıyor / sürtüyor mu?)");
  bekle_guncelle(800);
  son_donus_gyro = surus::konum().teta - t0;
  float ds = (enkoder(SOL) - s0) * METRE_DARBE, dr = (enkoder(SAG) - r0) * METRE_DARBE;
  son_donus_enk = (dr - ds) / TEKER_ARASI_M;
  Serial.printf("  gyro %.1f°, enkoder %.1f°. Başlangıç yönüne göre fark kaç derece? 'x <derece>' yaz\n",
                son_donus_gyro * RAD_TO_DEG, son_donus_enk * RAD_TO_DEG);
  Serial.println("  (fazla döndüyse +, eksik döndüyse -; ör. x 8)");
}

static void tarama_yap() {
  if (!surus::ayarlar_tamam()) { Serial.println("Önce ENKODER_DARBE_TUR ve TEKER_MAKS_HIZ ölçülüp yazılmalı."); return; }
  bekle_guncelle(500);
  if (!tarama::baslat()) { Serial.println("Tarama başlamadı (VL53L0X yok ya da araç duruyor değil)."); return; }
  Serial.println("Tarama: araç yerinde ~370° dönüyor...");
  while (tarama::aktif()) { surus::guncelle(); tarama::guncelle(); delay(1); }
  if (tarama::durum() != tarama::Durum::HAZIR) {
    Serial.printf("TARAMA HATA: %.0f s'de yalnız %.0f° dönebildi (teker kayıyor / sürtüyor mu?)\n", tarama::sure_s(), tarama::donulen_aci() * RAD_TO_DEG);
    tarama::sonucu_al();
    return;
  }
  const float *r = tarama::sonuc();
  Serial.printf("TARAMA_BASLA %d %lu %.1f %.1f\n", TARAMA_DILIM, (unsigned long)tarama::olcum_sayisi(), tarama::sure_s(), tarama::donulen_aci() * RAD_TO_DEG);
  for (int j = 0; j < TARAMA_DILIM; j++)
    Serial.printf("T %d %.1f %.3f\n", j, -180.0f + j * 360.0f / TARAMA_DILIM, r[j]);   // inf / nan da yazılır
  Serial.println("TARAMA_BITTI");
  tarama::sonucu_al();
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== RosCar v2 TEST ===");
  if (!i2c_hat_kontrol(Serial)) {
    // Hat 0'dayken I2C işlemleri takılıyor (2026-12-08 ilk denemede tarama durdu): I2C'ye hiç dokunma.
    hat_bozuk = true;
    Serial.println("I2C hattı 0'da: tarama, VL53L0X ve IMU ATLANDI.");
    Serial.println("'k' yaz: 15 s boyunca SDA/SCL'yi canlı gösterir; bu sırada VL53L0X kablosunu sök/tak.");
    Serial.println("Hat 1 olunca kartı yeniden başlat (EN/RST düğmesi).");
    return;
  }
  i2c_baslat();
  Serial.println("I2C taranıyor...");
  Serial.flush();
  i2c_tara(Serial);
  Serial.println("VL53L0X'ler açılıyor...");
  Serial.flush();
  tof_baslat(&Serial);
  i2c_tara(Serial);
  Serial.println("Motor / enkoder / IMU açılıyor...");
  Serial.flush();
  surus::baslat(Serial);
  Serial.printf("Pil: %.2f V\n", pil_volt());
  kamera::baslat();
#ifdef WIFI_ADI
  kamera::wifi_ver(WIFI_ADI, WIFI_SIFRE);           // kamera ev ağına bağlanır; 'c' IP'sini gösterir
#endif
  yardim();
}

static void hat_izle() {
  Serial.println("15 s SDA/SCL izleniyor (1 = iyi). Kabloyu sök / tak, hangisinde 0'a düştüğüne bak:");
  for (int i = 0; i < 30; i++) {
    i2c_hat_kontrol(Serial);
    delay(500);
  }
  Serial.println("Bitti. Hat 1 ise EN/RST'ye bas (kart yeniden başlasın).");
}

// Yan sensör teşhisi: XSHUT hattı modüle ulaşıyor mu, modül 0x29'da cevap veriyor mu (sol = kontrol).
static bool adres_cevap(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }
static void test_xshut() {
  const int pin[2] = {PIN_XSHUT_L, PIN_XSHUT_R};
  const char *ad[2] = {"sol (J7, GPIO40)", "sağ (J8, GPIO39)"};
  for (int i = 0; i < 2; i++) {
    pinMode(pin[i], INPUT_PULLDOWN); delay(20); int asagi = digitalRead(pin[i]);
    pinMode(pin[i], INPUT_PULLUP);   delay(20); int yukari = digitalRead(pin[i]);
    Serial.printf("XSHUT %s: iç pull-down ile %d, pull-up ile %d  -> %s\n", ad[i], asagi, yukari,
                  asagi ? "modülün kendi pull-up'ı görülüyor: XSHUT teli ve modül beslemesi bağlı"
                        : "modül pull-up'ı görülmüyor: XSHUT teli kopuk / modülde pull-up yok / modül beslenmiyor");
  }
  for (int i = 0; i < 2; i++) { pinMode(pin[i], OUTPUT); digitalWrite(pin[i], LOW); }
  delay(20);
  Serial.printf("İkisi de LOW: 0x29 %s\n", adres_cevap(0x29) ? "CEVAP VAR (bir yan sensör kapanmıyor!)" : "sessiz (doğru)");
  for (int i = 0; i < 2; i++) {
    digitalWrite(pin[i], HIGH); delay(20);
    Serial.printf("Yalnız %s HIGH: 0x29 %s\n", ad[i], adres_cevap(0x29) ? "CEVAP VAR (sensör canlı)" : "sessiz");
    digitalWrite(pin[i], LOW); delay(10);
  }
}

void loop() {
  String s;
  if (hat_bozuk) {                                   // yalnız hat izleme
    s = satir_oku();
    if (s.length() && s[0] == 'k') hat_izle();
    else if (s.length()) Serial.println("I2C hattı bozuk: yalnız 'k' çalışır.");
    return;
  }
  surus::guncelle();
  tarama::guncelle();
  kamera::guncelle();
  {                                                  // kameranın yeni (DURUM dışı) satırlarını göster
    static char onceki[160] = "";
    if (strcmp(onceki, kamera::son_satir())) { strlcpy(onceki, kamera::son_satir(), sizeof onceki); Serial.printf("[kamera] %s\n", onceki); }
  }
  // Kare aktarımı: kameradan J4 ile gelen JPEG'i USB'ye aynen ("RCAM" + uzunluk + JPEG) yolla.
  static int kare_kip = 0;                           // 0 kapalı, 1 tek kare, 2 sürekli
  static uint32_t kare_t = 0;
  if (kare_kip && kamera::kare_hazir()) {
    uint32_t n = kamera::kare_boy();
    const uint8_t bas[8] = {'R', 'C', 'A', 'M', (uint8_t)n, (uint8_t)(n >> 8), (uint8_t)(n >> 16), (uint8_t)(n >> 24)};
    Serial.write(bas, 8);
    Serial.write(kamera::kare(), n);
    Serial.printf("\n[kare] %u bayt yollandı\n", (unsigned)n);
    kamera::kare_birak();
    if (kare_kip == 1) kare_kip = 0; else { kamera::kare_iste(); kare_t = millis(); }
  } else if (kare_kip && millis() - kare_t > 2000) {  // cevap yok: yeniden iste
    Serial.printf("[kare] kameradan kare gelmedi (bozuk %u)\n", (unsigned)kamera::kare_bozuk());
    kamera::kare_iste(); kare_t = millis();
  }
  s = satir_oku();
  if (!s.length()) return;
  s.trim();
  char k = s[0];
  float a = NAN, b = NAN, c = NAN;
  sscanf(s.c_str() + 1, "%f %f %f", &a, &b, &c);
  Serial.printf("> %s\n", s.c_str());
  switch (k) {
    case 'i': i2c_tara(Serial); break;
    case 'k': Wire.end(); hat_izle(); i2c_baslat(); break;
    case 'm': test_mesafe(); break;
    case 'b': tof_baslat(&Serial); break;
    case 'f':                                       // f = tek kare, f+ = sürekli, f- = dur
      kare_kip = s[1] == '+' ? 2 : s[1] == '-' ? 0 : 1;
      if (kare_kip) { kamera::kare_iste(); kare_t = millis(); }
      Serial.println(kare_kip ? "  kameradan kare isteniyor (J4)" : "  kare aktarımı durdu");
      break;
    case 'j': test_xshut(); tof_baslat(&Serial); break;
    case 'c':
      if (s.length() > 2) { kamera::gonder(s.c_str() + 2); Serial.println("  kameraya yollandı; yanıt [kamera] satırında"); }
      else kamera::durum_yaz(Serial);
      break;
    case 'g': test_gyro(); break;
    case 'e': test_enkoder(); break;
    case 's': test_motor(SOL, isnan(a) ? 30 : a); break;
    case 'd': test_motor(SAG, isnan(a) ? 30 : a); break;
    case 'h': test_azami_hiz(); break;
    case 'r': test_olu_bolge(); break;
    case 'p': Serial.printf("Pil: %.2f V\n", pil_volt()); break;
    case 'v':
      if (isnan(c)) Serial.println("kullanım: v <m/s> <rad/s> <saniye>");
      else test_sur(a, b, c);
      break;
    case 'y':
      if (isnan(a) || son_gidis_odo <= 0) Serial.println("önce 'v 0.1 0 3' ile sür, sonra 'y <cm>'");
      else Serial.printf("  -> TEKER_CAP_M = %.4ff  (şimdiki %.4f; odometri %.1f cm, ölçülen %.1f cm)\n",
                         TEKER_CAP_M * (a / 100) / son_gidis_odo, TEKER_CAP_M, son_gidis_odo * 100, a);
      break;
    case 'n': test_donus(isnan(a) ? 3 : (int)a); break;
    case 'x':
      if (isnan(a) || son_donus_gyro <= 0) Serial.println("önce 'n' ile döndür, sonra 'x <derece>'");
      else {
        float gercek = son_donus_gyro + a * DEG_TO_RAD;
        Serial.printf("  -> GYRO_OLCEK = %.4ff  (şimdiki %.4f)\n", GYRO_OLCEK * gercek / son_donus_gyro, GYRO_OLCEK);
        Serial.printf("  -> TEKER_ARASI_M = %.4ff  (şimdiki %.4f)\n", TEKER_ARASI_M * son_donus_enk / gercek, TEKER_ARASI_M);
      }
      break;
    case 't': tarama_yap(); break;
    case 'o': {
      surus::Konum q = surus::konum();
      Serial.printf("x %.3f  y %.3f  yön %.1f°  v %.3f  w %.3f  yol %.2f m  ön %.3f sol %.3f sağ %.3f m\n", q.x, q.y,
                    q.teta * RAD_TO_DEG, q.v, q.w, surus::toplam_yol(), tarama::son_mesafe(TOF_ON),
                    tarama::son_mesafe(TOF_SOL), tarama::son_mesafe(TOF_SAG));
      break;
    }
    default: yardim();
  }
}
