// RosCar v2 kamera kartı (Freenove ESP32-S3 WROOM CAM, N16R8) — görüntüyü USB kablosundan bilgisayara yollar.
//
// Wi-Fi yok, şifre yok: her kare UART0 (CH343 USB-seri, COM portu) üzerinden 2 000 000 baud ile gider
// (ya da CDCOnBoot=cdc ile derlenince kartın doğal USB portundan; aşağıdaki FQBN notu).
// Çerçeve biçimi:  'R' 'C' 'A' 'M'  +  uint32 (little-endian) JPEG boyu  +  JPEG baytları
// Arada düz metin satırları da gelebilir ("KAMERA ..." ile başlar); bilgisayar tarafı bunları ayıklar.
// Bilgisayar tarafı: ../goruntule.py  (ekranda gösterir, eğitim için kare kaydeder)
//
// Ayar komutları (bilgisayardan satır olarak, '\n' ile biter) — sensörü yeniden yüklemeden denemek için:
//   k parlak 8..128 parlaklık hedefi (varsayılan 40; büyük = açık)   <- en çok bu lazım
//   k oto 0|1       yazılım pozlaması (varsayılan 1)   k emax <satır>  en uzun pozlama (kısa = az bulanık)
//   --- sensörün kendi pozlaması (kararsız, yalnız deneme için; "k aec 1" yazılım pozlamasını kapatır) ---
//   k aec 0|1       sensör oto pozlama        k aecv 0..1200  elle pozlama süresi (aec 0 iken)
//   k ael -2..2     sensör pozlama hedefi     k aec2 0|1      DSP pozlama
//   k genis 0       sensör pozlama kararlı aralığını yeniden kur (ael'den sonra ver)
//   k agc 0|1       otomatik kazanç           k gain 0..30    elle kazanç (agc 0 iken)
//   k gc 0..6       kazanç tavanı (2x..128x)  k awb 0|1       otomatik beyaz dengesi
//   k wbm 0..4      0 oto 1 güneş 2 bulut 3 ofis 4 ev
//   k bri|con|sat -2..2   parlaklık / kontrast / doygunluk
//   k q 4..63       JPEG kalitesi (küçük = iyi)      k xclk <MHz>   sensör saati (kare hızını etkiler)
//   k r <reg> <maske> <değer>   ham sensör yazmacı yaz (onaltılı olabilir: 0x3a00)
//   k g <reg>                   ham sensör yazmacı oku
//   k durum                     tüm ayarları yaz
// Yanıt: "KAMERA AYAR ..." satırı. Her 5 s'de bir: "KAMERA HIZ <kare/s>".
//
// Kart ayarı (arduino-cli FQBN):
//   esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,CDCOnBoot=default
//   CDCOnBoot=default -> kartın CH343 (UART) USB portu;  CDCOnBoot=cdc -> kartın doğal USB portu (2026-12-16: COM20)
// Kamera pinleri: Freenove ESP32-S3 WROOM CAM = Espressif ESP32-S3-EYE pin düzeni.

#include "esp_camera.h"

#define BAUD 2000000

// ESP32-S3-EYE / Freenove ESP32-S3 WROOM CAM
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5
#define Y2_GPIO_NUM 11
#define Y3_GPIO_NUM 9
#define Y4_GPIO_NUM 8
#define Y5_GPIO_NUM 10
#define Y6_GPIO_NUM 12
#define Y7_GPIO_NUM 18
#define Y8_GPIO_NUM 17
#define Y9_GPIO_NUM 16
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

static bool kamera_ok = false;
static sensor_t *sn = nullptr;
static char satir[64];
static uint8_t sl = 0;
static uint32_t kare = 0, t_hiz = 0;

static int hedef_y = 0x28;                // otomatik pozlama hedefi (0x10 koyu .. 0x60 açık)

// Otomatik pozlamanın hedef parlaklığı ve kararlı aralığı. Hedef ± 0x0c: dar aralıkta (varsayılan ±4)
// pozlama her karede bir aşağı bir yukarı atlıyordu (yanıp sönme). ae_level komutu bunları yeniden yazar.
static void aec_araligi() {
  int c = hedef_y;
  sn->set_reg(sn, 0x3a0f, 0xff, c + 0x0c);                // kararlı aralık üst
  sn->set_reg(sn, 0x3a10, 0xff, c - 0x0c);                // kararlı aralık alt
  sn->set_reg(sn, 0x3a1b, 0xff, c + 0x0c);                // tekrar giriş üst
  sn->set_reg(sn, 0x3a1e, 0xff, c - 0x0c);                // tekrar giriş alt
  sn->set_reg(sn, 0x3a11, 0xff, (2 * c > 0xff) ? 0xff : 2 * c);  // hızlı bölge üst
  sn->set_reg(sn, 0x3a1f, 0xff, c / 3);                   // hızlı bölge alt
}

// ---- yazılım pozlaması (2026-12-05) ----
// Sensörün kendi otomatik pozlaması bu modülde kararsız: hangi ayarla olursa olsun kart her açılışta ya da
// sahne değişince iki pozlama arasında her karede gidip gelebiliyordu (ölçüm: 76 <-> 170, 115 <-> 209).
// Burada pozlama ve kazanç elle (0x3503 = elle) yazılır; parlaklığı sensörün ölçtüğü ortalama (0x56A1) verir.
// Kararsız olamaması için: üç karede bir bakılır (yazılan değer sonraki karelerde görünür), hedefin -%20/+%25'i
// içinde hiç dokunulmaz, bir adımda en çok x1,1 / x0,9 değişir. (İlk denemede x1,4 adım + ±%15 bant ile
// açılışta 95 <-> 141 salındı: kazanç yazmacının etkisi doğrusal değil.)
static bool yz_ae = true;
static int pe = 600;                      // pozlama, satır (1 .. emax)
static int pg = 32;                       // kazanç, 1/16 birim (16 = 1x)
static int emax = 980;                    // açılışta VTS - 4 (bir kare boyu); "k emax" ile kısılır (hareket bulanıklığı)
static int gmax = 0x3f;                   // kazanç yazmacı 0x10..0x3F arasında tek yönlü artıyor; 0x3F -> 0x40
                                          // geçişinde parlaklık DÜŞÜYOR (ölçüm 0x56A1: 108 -> 80). Üstü kullanılmaz.
static int ae_sayac = 0, son_b = 0, son_yon = 0;

static void pozlama_yaz() {
  sn->set_reg(sn, 0x3500, 0xff, (pe >> 12) & 0x0f);
  sn->set_reg(sn, 0x3501, 0xff, (pe >> 4) & 0xff);
  sn->set_reg(sn, 0x3502, 0xff, (pe << 4) & 0xf0);
  sn->set_reg(sn, 0x350a, 0xff, (pg >> 8) & 0x03);
  sn->set_reg(sn, 0x350b, 0xff, pg & 0xff);
}

static void yz_ae_baslat() {
  sn->set_reg(sn, 0x3503, 0x03, 0x03);    // pozlama ve kazanç elle
  int vts = (sn->get_reg(sn, 0x380e, 0xff) << 8) | sn->get_reg(sn, 0x380f, 0xff);
  if (vts > 100 && vts < 4000 && emax > vts - 4) emax = vts - 4;
  if (pe > emax) pe = emax;
  pozlama_yaz();
}

static void yz_ae_adim() {
  if (!yz_ae) return;
  if (++ae_sayac < 3) return;
  ae_sayac = 0;
  int b = sn->get_reg(sn, 0x56a1, 0xff);
  son_b = b;
  float oran = (float)hedef_y / (b < 1 ? 1 : b);
  if (oran > 0.8f && oran < 1.25f) return;            // hedefe yakın: dokunma
  float adim = sqrtf(oran);
  if (adim > 1.1f) adim = 1.1f;                        // kazanç yazmacı doğrusal değil: küçük adım
  if (adim < 0.9f) adim = 0.9f;                        // (x1,4 adımda parlaklık %40 sıçrayıp salındı)
  int yon = adim > 1.0f ? 1 : -1;
  if (son_yon && yon != son_yon) adim = 1.0f + (adim - 1.0f) / 3.0f;   // yön döndü: salınma, küçük adım at
  son_yon = yon;
  float p = (float)pe * pg * adim;                     // pozlama x kazanç
  int e = (int)(p / 16);                               // önce pozlamayı kullan (kumlanma az) ...
  if (e > emax) e = emax;
  if (e < 1) e = 1;
  int g = (int)(p / e + 0.5f);                         // ... yetmezse kazancı
  if (g < 16) g = 16;
  if (g > gmax) g = gmax;
  if (e == pe && g == pg) return;
  pe = e; pg = g;
  pozlama_yaz();
}

static void durum() {
  camera_status_t &d = sn->status;
  Serial.printf("\nKAMERA AYAR oto=%d hedef=%d olcum=%d pozlama=%d/%d kazanc=%.1fx awb=%d q=%d\n",
                yz_ae, hedef_y, son_b, pe, emax, pg / 16.0f, d.awb, d.quality);
}

static void komut(char *s) {
  // "k <ad> <a> [b] [c]"
  if (s[0] != 'k' || s[1] != ' ') return;
  char ad[8] = {0};
  long a = 0, b = 0, c = 0;
  char sa[16] = {0}, sb[16] = {0}, sc[16] = {0};
  int n = sscanf(s + 2, "%7s %15s %15s %15s", ad, sa, sb, sc);
  a = strtol(sa, nullptr, 0); b = strtol(sb, nullptr, 0); c = strtol(sc, nullptr, 0);
  int r = 0;
  String A(ad);
  if (A == "oto") { yz_ae = a; if (yz_ae) yz_ae_baslat(); r = 0; }
  else if (A == "emax") { if (a >= 1 && a <= 4000) { emax = a; yz_ae_baslat(); r = 0; } else r = -1; }
  else if (A == "aec") { yz_ae = false; r = sn->set_exposure_ctrl(sn, a); }
  else if (A == "aecv") r = sn->set_aec_value(sn, a);
  else if (A == "ael") r = sn->set_ae_level(sn, a);
  else if (A == "genis") { aec_araligi(); r = 0; }
  else if (A == "parlak") { if (a >= 0x08 && a <= 0x80) { hedef_y = a; aec_araligi(); r = 0; } else r = -1; }
  else if (A == "aec2") r = sn->set_aec2(sn, a);
  else if (A == "agc") r = sn->set_gain_ctrl(sn, a);
  else if (A == "gain") r = sn->set_agc_gain(sn, a);
  else if (A == "gc") r = sn->set_gainceiling(sn, (gainceiling_t)a);
  else if (A == "awb") r = sn->set_whitebal(sn, a);
  else if (A == "wbm") r = sn->set_wb_mode(sn, a);
  else if (A == "bri") r = sn->set_brightness(sn, a);
  else if (A == "con") r = sn->set_contrast(sn, a);
  else if (A == "sat") r = sn->set_saturation(sn, a);
  else if (A == "q") r = sn->set_quality(sn, a);
  else if (A == "xclk") r = sn->set_xclk(sn, LEDC_TIMER_0, a);
  else if (A == "r" && n >= 4) r = sn->set_reg(sn, a, b, c);
  else if (A == "g") { Serial.printf("\nKAMERA AYAR reg 0x%04lx = 0x%02x\n", a, sn->get_reg(sn, a, 0xff)); return; }
  else if (A == "durum") { durum(); return; }
  else { Serial.printf("\nKAMERA AYAR bilinmeyen: %s\n", ad); return; }
  Serial.printf("\nKAMERA AYAR %s %s -> %s\n", ad, sa, r == 0 ? "tamam" : "HATA");
}

static void komut_oku() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (sl) { satir[sl] = 0; komut(satir); sl = 0; }
    } else if (sl < sizeof(satir) - 1) {
      satir[sl++] = ch;
    }
  }
}

void setup() {
  Serial.setTxBufferSize(16384);
  Serial.begin(BAUD);
  delay(200);

  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM; c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_QVGA;          // 320x240: eğitim için yeterli
  c.jpeg_quality = 12;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("\nKAMERA HATASI 0x%x (kablo / FPC soketi / pin düzeni)\n", err);
    return;
  }
  sn = esp_camera_sensor_get();
  sn->set_vflip(sn, 1);                   // ESP32-S3-EYE düzeninde görüntü ters gelir
  // ---- pozlama kararlılığı (2026-12-05 ölçümü) ----
  // Varsayılan AEC kararlı aralığı dar (0x3A0F/10 = 0x30/0x28, 0x3A1B/1E = 0x30/0x26): pozlama her karede
  // bir aşağı bir yukarı atlıyor, parlaklık kare kare 83 <-> 213 gidip geliyordu (görüntü yanıp sönüyor).
  // Aralık genişletilince ardışık kare farkı ~115 -> ~0,3 oldu. Hedef 0x30 -> 0x28: kullanıcı "aşırı parlak" dedi
  // (Y ~127 -> ~105). ae_level komutu bu yazmaçları yeniden yazar; ael'den sonra "k genis 0" ver.
  aec_araligi();
  // 50 Hz bant süzgeci (0x3A00 bit5) açıkken pozlama 10 ms adımlarına kilitleniyor; hedef iki adımın arasına
  // düşünce her karede iki adım arasında gidip geliyordu (ölçüm: 76 <-> 170, 115 <-> 209). Kapalıyken her
  // denemede ardışık fark ~0,3. Lamba titremesi şerit yaparsa "k r 0x3a00 0x20 0x20" ile yeniden açılır.
  sn->set_reg(sn, 0x3a00, 0x20, 0x00);
  // ---- beyaz dengesi (2026-12-05 ölçümü) ----
  // 0x5183 bit7 = 0 (sürücünün varsayılanı) iken oto beyaz dengesi R ve B kazancını ~1,4x yapıyor, her şey mor
  // görünüyordu (R/G/B ~ 149/114/162). bit7 = 1 ile aynı sahne 124/130/122 (nötr). Ölçümle seçildi.
  sn->set_reg(sn, 0x5183, 0x80, 0x80);
  // Oto beyaz dengesi (basit modda bile) kazançları saniyeler içinde yavaşça artırıyor; pozlama sabitken
  // parlaklık ~1 birim/kare kayıyor ve pozlama denetimiyle çekişip testere dişi yapıyordu. Kapalıyken
  // kayma ~0,05/kare, ardışık fark 0,1. Görüntü hafif yeşilimsi (R/G/B ~118/141/121); FOMO gri tonlu
  // eğitileceği için önemli değil. Renk istenirse: "k awb 1" (0x5183 bit7 = 1 olduğundan mor olmaz).
  sn->set_whitebal(sn, 0);
  // ---- beyaz kâğıt kalibrasyonu (araclar/beyaz_kalibre.py, kâğıt sabit düzenekte, oda ışığı) ----
  // 2026-12-05: kazanç katı kapalıyken kâğıt R/G/B = 96/156/93 (yeşil). Elle R 1,468x, B 1,384x -> 139/140/142.
  // 2026-12-16 (kamera robota takıldıktan sonra, COM20): 1x'te 72/145/65; R 1,618x, B 1,510x -> 128/131/130.
  // Başka ışıkta (güneş, farklı lamba) renk biraz kayar; FOMO gri tonlu olduğu için önemsiz. Yeniden ölçmek
  // için: kâğıdı sabitle, "python araclar/beyaz_kalibre.py COM9", çıkan değerleri buraya yaz.
  sn->set_reg(sn, 0x3406, 0x01, 0x01);    // beyaz dengesi elle
  sn->set_reg(sn, 0x3400, 0xff, 0x06); sn->set_reg(sn, 0x3401, 0xff, 0x78);   // R 0x678 (2026-12-05: 0x5df)
  sn->set_reg(sn, 0x3402, 0xff, 0x04); sn->set_reg(sn, 0x3403, 0xff, 0x00);   // G 0x400
  sn->set_reg(sn, 0x3404, 0xff, 0x06); sn->set_reg(sn, 0x3405, 0xff, 0x0a);   // B 0x60a (2026-12-05: 0x589)
  sn->set_reg(sn, 0x5001, 0x01, 0x01);    // kazanç katını aç
  yz_ae_baslat();                         // pozlamayı yazılım yönetir (yukarıdaki açıklama)
  Serial.printf("\nKAMERA HAZIR PID=0x%02x\n", sn->id.PID);
  durum();
  kamera_ok = true;
  t_hiz = millis();
}

void loop() {
  if (!kamera_ok) { delay(1000); return; }
  komut_oku();
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;
  uint32_t n = fb->len;
  const uint8_t bas[8] = {'R', 'C', 'A', 'M', (uint8_t)n, (uint8_t)(n >> 8), (uint8_t)(n >> 16), (uint8_t)(n >> 24)};
  Serial.write(bas, 8);
  Serial.write(fb->buf, n);
  esp_camera_fb_return(fb);
  yz_ae_adim();
  kare++;
  if (millis() - t_hiz >= 5000) {
    Serial.printf("\nKAMERA HIZ %.1f kare/s\n", kare * 1000.0f / (millis() - t_hiz));
    kare = 0; t_hiz = millis();
  }
}
