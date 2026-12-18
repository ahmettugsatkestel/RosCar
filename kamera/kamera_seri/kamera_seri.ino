// RosCar v2 kamera kartı (Freenove ESP32-S3 WROOM CAM, N16R8) — görüntüyü USB kablosundan ve Wi-Fi'den yollar,
// ana kartla (ESP32-S3 DevKitC) J4 üzerinden UART ile konuşur.
//
// 1) USB: her kare USB'den 2 000 000 baud ile gider (CDCOnBoot=cdc: kartın doğal USB portu; aşağıdaki FQBN notu).
//    USB'ye bilgisayar bağlı değilse kare yollanmaz (robotta kamera USB'siz çalışır).
// 2) Ana kart (UART1, 115200): kamera GPIO21 (TX) -> J4-3 -> ana ESP GPIO41;  ana ESP GPIO42 -> J4-4 -> kamera GPIO14 (RX).
//    ✔ Freenove "ESP32-S3 Pinout.pdf": GPIO14 / GPIO21 kamera, SD kart, PSRAM ve USB'ye bağlı değil.
//    (Kartın TX/RX yazılı pinleri GPIO43/44 kullanılmaz: CH343 USB-seri çipine de bağlılar.)
//    Ana kart "W <ağ>\t<şifre>" yollar -> kamera o Wi-Fi'ye bağlanır. "?" -> durum. "k ..." -> aşağıdaki ayar komutları.
//    Kamera 2 s'de bir "KAMERA DURUM hiz=.. ip=.. izleyici=.. wifi=.." yollar (yazilim/roscar_mikroros/include/kamera.h).
// 3) Wi-Fi bağlıyken:  http://<ip>:81/stream  MJPEG akışı (ROS: roscar_kamera kaynak:=http), /jpg tek kare, / sayfa.
//    Aynı anda en çok 3 izleyici. Wi-Fi şifresi bu kartta saklanmaz; her açılışta ana karttan gelir.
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
// Yanıt: "KAMERA AYAR ..." satırı (komut hangi yoldan geldiyse oraya). Her 5 s'de bir USB'ye: "KAMERA HIZ <kare/s>".
//
// Kart ayarı (arduino-cli FQBN):
//   esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,CDCOnBoot=default
//   CDCOnBoot=default -> kartın CH343 (UART) USB portu;  CDCOnBoot=cdc -> kartın doğal USB portu (2026-12-16: COM20)
//   ROBOTTA CDCOnBoot=default kullan (2026-12-18 karttaki sürüm): cdc ile derlenen sürüm USB'siz (J4'ten beslenince)
//   ana karta hiç satır yollamadı (⚠ sebebi doğrulanmadı; o sırada 5V/GND de ters takılıydı).
// Kamera pinleri: Freenove ESP32-S3 WROOM CAM = Espressif ESP32-S3-EYE pin düzeni.

#include "esp_camera.h"
#include <WiFi.h>
#include <driver/gpio.h>
#include "hat.h"

#define BAUD 2000000
#define ANA_BAUD 921600
#define ANA_RX 14                         // ana karttan gelen (ana ESP GPIO42)
#define ANA_TX 21                         // ana karta giden  (ana ESP GPIO41)
#define AKIS_PORT 81
#define SINIR "123456789000000000000987654321"   // CameraWebServer ile aynı (roscar_kamera okur)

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

static Print *cevap = &Serial;            // komut yanıtı nereye (USB ya da ana kart)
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
  cevap->printf("\nKAMERA AYAR oto=%d hedef=%d olcum=%d pozlama=%d/%d kazanc=%.1fx awb=%d q=%d\n",
                yz_ae, hedef_y, son_b, pe, emax, pg / 16.0f, d.awb, d.quality);
}

static void komut(char *s) {
  // "k <ad> <a> [b] [c]"
  if (s[0] != 'k' || s[1] != ' ') return;
  if (!sn) { cevap->printf("\nKAMERA AYAR kamera açılmadı\n"); return; }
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
  else if (A == "g") { cevap->printf("\nKAMERA AYAR reg 0x%04lx = 0x%02x\n", a, sn->get_reg(sn, a, 0xff)); return; }
  else if (A == "durum") { durum(); return; }
  else { cevap->printf("\nKAMERA AYAR bilinmeyen: %s\n", ad); return; }
  cevap->printf("\nKAMERA AYAR %s %s -> %s\n", ad, sa, r == 0 ? "tamam" : "HATA");
}

// ---------------- Wi-Fi ve MJPEG akışı ----------------
static char wifi_ad[33] = "", wifi_sifre[65] = "";
static WiFiServer sunucu(AKIS_PORT);
static bool sunucu_acik = false;
static SemaphoreHandle_t kilit;
static uint8_t *paylasim = nullptr;       // son kare (PSRAM), izleyici görevleri buradan kopyalar
static const uint32_t PAYLASIM_MAKS = 96 * 1024;
static volatile uint32_t paylasim_boy = 0, kare_no = 0;
static volatile int izleyici = 0;

// wl_status_t: 1 = ağ bulunamadı (ad yanlış / 5 GHz / uzak), 4 = bağlanamadı (şifre?), 6 = kopuk, 0 = deniyor
static const char *wifi_durumu() {
  static char b[24];
  if (!wifi_ad[0]) return "yok";
  int d = WiFi.status();
  if (d == WL_CONNECTED) return "bagli";
  snprintf(b, sizeof b, "baglaniyor(%d,%ddBm)", d, (int)WiFi.RSSI());
  return b;
}

static void wifi_baglan(const char *ad, const char *sifre) {
  if (!strcmp(ad, wifi_ad) && !strcmp(sifre, wifi_sifre) && WiFi.status() == WL_CONNECTED) return;
  bool ayni = !strcmp(ad, wifi_ad) && !strcmp(sifre, wifi_sifre);
  strlcpy(wifi_ad, ad, sizeof wifi_ad);
  strlcpy(wifi_sifre, sifre, sizeof wifi_sifre);
  if (ayni && WiFi.status() != WL_CONNECTED && WiFi.getMode() == WIFI_STA) return;   // zaten deniyor
  // Başka ağı ararken yeni ağ gelirse önce bırak: yoksa eski ağı aramaya devam ediyordu (2026-12-18: 1 dk "ağ yok").
  WiFi.disconnect(false, true);
  delay(100);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                   // güç tasarrufu akışı kesik kesik yapıyor
  WiFi.setAutoReconnect(true);
  WiFi.begin(wifi_ad, wifi_sifre);
}

// Bir izleyiciye kareleri yollar (her izleyici kendi görevinde: yavaş biri ötekileri bekletmesin).
static void izleyici_gorevi(void *p) {
  WiFiClient *c = (WiFiClient *)p;
  uint8_t *kopya = (uint8_t *)ps_malloc(PAYLASIM_MAKS);
  izleyici++;
  c->print("HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace;boundary=" SINIR "\r\n"
           "Access-Control-Allow-Origin: *\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n");
  uint32_t son = kare_no, t_son = millis();
  while (kopya && c->connected()) {
    if (kare_no == son) {
      if (millis() - t_son > 5000) break;  // kare gelmiyor
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    xSemaphoreTake(kilit, portMAX_DELAY);
    uint32_t n = paylasim_boy;
    memcpy(kopya, paylasim, n);
    son = kare_no;
    xSemaphoreGive(kilit);
    t_son = millis();
    char bas[128];
    int bl = snprintf(bas, sizeof bas, "\r\n--" SINIR "\r\nContent-Type: image/jpeg\r\nContent-Length: %lu\r\n\r\n",
                      (unsigned long)n);
    if (c->write((const uint8_t *)bas, bl) != (size_t)bl) break;
    if (c->write(kopya, n) != n) break;
  }
  c->stop();
  delete c;
  free(kopya);
  izleyici--;
  vTaskDelete(nullptr);
}

static const char SAYFA[] = "<!DOCTYPE html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width'>"
                            "<title>RosCar kamera</title></head><body style='background:#222;margin:0'>"
                            "<img src='/stream' style='width:100%;max-width:640px'></body></html>";

static void istemci_kabul() {
  if (!sunucu_acik) return;
  WiFiClient c = sunucu.accept();
  if (!c) return;
  c.setTimeout(1);                        // saniye
  String ilk = c.readStringUntil('\n');
  while (c.connected()) {                 // başlıkları boş satıra kadar at
    String h = c.readStringUntil('\n');
    if (h.length() <= 1) break;
  }
  if (ilk.startsWith("GET /stream")) {
    if (izleyici >= 3) { c.print("HTTP/1.1 503 Service Unavailable\r\nConnection: close\r\n\r\ncok izleyici\n"); c.stop(); return; }
    WiFiClient *k = new WiFiClient(c);
    if (xTaskCreatePinnedToCore(izleyici_gorevi, "izleyici", 4096, k, 1, nullptr, 0) != pdPASS) { k->stop(); delete k; }
  } else if (ilk.startsWith("GET /jpg")) {
    xSemaphoreTake(kilit, portMAX_DELAY);
    uint32_t n = paylasim_boy;
    c.printf("HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: %lu\r\nConnection: close\r\n\r\n", (unsigned long)n);
    c.write(paylasim, n);
    xSemaphoreGive(kilit);
    c.stop();
  } else if (ilk.startsWith("GET / ")) {
    c.printf("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nContent-Length: %u\r\nConnection: close\r\n\r\n", strlen(SAYFA));
    c.print(SAYFA);
    c.stop();
  } else {
    c.print("HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n");
    c.stop();
  }
}

static void kare_paylas(const uint8_t *b, uint32_t n) {
  if (!paylasim || n > PAYLASIM_MAKS) return;
  xSemaphoreTake(kilit, portMAX_DELAY);
  memcpy(paylasim, b, n);
  paylasim_boy = n;
  kare_no++;
  xSemaphoreGive(kilit);
}

// ---------------- Komut satırları (USB ve ana kart) ----------------
static Hat usb_hat = {&Serial, {0}, 0}, ana_hat = {&Serial1, {0}, 0};
static uint32_t ana_kare = 0, t_ana = 0;
static float ana_hiz = 0;

static uint32_t ana_rx = 0;              // ana karttan (J4) gelen bayt sayısı: kablo/hız teşhisi

static void ana_durum() {
  Serial1.printf("KAMERA DURUM hiz=%.1f ip=%s izleyici=%d wifi=%s rx=%u\n", ana_hiz,
                 WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "yok", (int)izleyici, wifi_durumu(),
                 (unsigned)ana_rx);
}

static volatile bool ana_kare_istek = false;   // "F" geldi: sonraki kare Serial1'e

static void satir_isle(Hat &h) {
  char *s = h.b;
  cevap = h.s;
  if (s[0] == 'W' && s[1] == ' ') {       // "W <ağ>\t<şifre>"
    char *tab = strchr(s + 2, '\t');
    if (!tab) { cevap->printf("\nKAMERA AYAR W: sekme yok\n"); return; }
    *tab = 0;
    wifi_baglan(s + 2, tab + 1);
    cevap->printf("\nKAMERA WIFI %s agina baglaniyor\n", wifi_ad);   // şifre yazılmaz
  } else if (s[0] == 'F' && s[1] == 0) {   // ana kart bir kare istiyor: sonraki kare J4'ten RCAM olarak gider
    ana_kare_istek = true;
  } else if (s[0] == 'S' && (s[1] == 0 || s[1] == ' ')) {   // Wi-Fi taraması (ad yazmadan: sayı, aranan ağ var mı)
    int n = WiFi.scanNetworks();
    int en_iyi = -200, kanal = 0;
    bool var = false;
    for (int i = 0; i < n; i++) {
      if (WiFi.RSSI(i) > en_iyi) en_iyi = WiFi.RSSI(i);
      if (wifi_ad[0] && WiFi.SSID(i) == wifi_ad) { var = true; kanal = WiFi.channel(i); }
    }
    cevap->printf("\nKAMERA TARAMA %d ag, en guclu %d dBm, aranan ag %s (kanal %d)\n", n, n > 0 ? en_iyi : 0,
                  var ? "VAR" : "YOK", kanal);
    WiFi.scanDelete();
    if (wifi_ad[0]) WiFi.begin(wifi_ad, wifi_sifre);
  } else if (s[0] == '?') {
    if (h.s == &Serial1) ana_durum();
    else Serial.printf("\nKAMERA DURUM hiz=%.1f ip=%s izleyici=%d wifi=%s\n", ana_hiz,
                       WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "yok", (int)izleyici, wifi_durumu());
  } else {
    komut(s);
  }
  cevap = &Serial;
}

static void komut_oku(Hat &h) {
  while (h.s->available()) {
    char ch = h.s->read();
    if (h.s == &Serial1) ana_rx++;
    if (ch == '\n' || ch == '\r') {
      if (h.n) { h.b[h.n] = 0; satir_isle(h); h.n = 0; }
    } else if (h.n < sizeof(h.b) - 1) {
      h.b[h.n++] = ch;
    } else {
      h.n = 0;                            // çok uzun satır: at
    }
  }
}

static void ortak_isler() {
  komut_oku(usb_hat);
  komut_oku(ana_hat);
  if (WiFi.status() == WL_CONNECTED && !sunucu_acik) {
    sunucu.begin();
    sunucu_acik = true;
    Serial.printf("\nKAMERA IP %s  (http://%s:%d/stream)\n", WiFi.localIP().toString().c_str(),
                  WiFi.localIP().toString().c_str(), AKIS_PORT);
    ana_durum();
  }
  istemci_kabul();
  if (millis() - t_ana >= 2000) {
    ana_hiz = ana_kare * 1000.0f / (millis() - t_ana);
    ana_kare = 0;
    t_ana = millis();
    ana_durum();
  }
}

void setup() {
  Serial.setTxBufferSize(16384);
  Serial.begin(BAUD);
  Serial1.begin(ANA_BAUD, SERIAL_8N1, ANA_RX, ANA_TX);
  gpio_pullup_en((gpio_num_t)ANA_RX);    // ana kart takılı değilken RX boşta kalmasın
  kilit = xSemaphoreCreateMutex();
  paylasim = (uint8_t *)ps_malloc(PAYLASIM_MAKS);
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
    Serial1.printf("KAMERA HATASI 0x%x (kamera modülü / FPC soketi)\n", err);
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
  Serial1.printf("KAMERA HAZIR PID=0x%02x\n", sn->id.PID);   // ana kart bunu görünce Wi-Fi bilgisini yollar
  durum();
  kamera_ok = true;
  t_hiz = millis();
}

void loop() {
  ortak_isler();
  if (!kamera_ok) {
    static uint32_t t = 0;
    if (millis() - t > 2000) { t = millis(); Serial1.println("KAMERA HATASI kamera açılmadı"); }
    delay(10);
    return;
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;
  uint32_t n = fb->len;
  if (Serial) {                           // doğal USB: bilgisayar bağlıysa (yoksa yazmak bekletir)
    const uint8_t bas[8] = {'R', 'C', 'A', 'M', (uint8_t)n, (uint8_t)(n >> 8), (uint8_t)(n >> 16), (uint8_t)(n >> 24)};
    Serial.write(bas, 8);
    Serial.write(fb->buf, n);
  }
  if (ana_kare_istek) {                   // ana karta (J4) bir kare: 921600'de ~6 KB = ~70 ms
    ana_kare_istek = false;
    const uint8_t bas[8] = {'R', 'C', 'A', 'M', (uint8_t)n, (uint8_t)(n >> 8), (uint8_t)(n >> 16), (uint8_t)(n >> 24)};
    Serial1.write(bas, 8);
    Serial1.write(fb->buf, n);
    Serial1.flush();
  }
  if (sunucu_acik) kare_paylas(fb->buf, n);
  esp_camera_fb_return(fb);
  yz_ae_adim();
  ana_kare++;
  kare++;
  if (millis() - t_hiz >= 5000) {
    Serial.printf("\nKAMERA HIZ %.1f kare/s\n", kare * 1000.0f / (millis() - t_hiz));
    kare = 0; t_hiz = millis();
  }
}
