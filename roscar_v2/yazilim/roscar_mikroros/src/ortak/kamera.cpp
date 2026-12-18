#include "kamera.h"
#include <driver/gpio.h>
#include "ayarlar.h"

namespace kamera {

static HardwareSerial &uart = Serial1;
static char ag[33] = "", sifre[65] = "";
static char satir[160];
static uint8_t sl = 0;
static char son[160] = "", kam_ip[16] = "", wifi_durum[24] = "";
static float kam_hiz = 0;
static int kam_izleyici = 0;
static uint32_t son_ms = 0, son_wifi_ms = 0, t_deneme = 0;
static bool ters = false;
// Kare alma: "RCAM" görülünce ikili kip; uzunluk + JPEG tampona.
static uint8_t kare_tampon[65536];
static uint32_t k_boy = 0, k_alinan = 0, k_son_ms = 0, k_bozuk = 0;
static uint8_t k_bas[4], k_bas_n = 0;
static enum { METIN, UZUNLUK, VERI, HAZIR } k_kip = METIN;                           // RX/TX yer değiştirdi mi (kablo çapraz takılmamışsa)

static void uart_ac() {
  int rx = ters ? PIN_KAM_TX : PIN_KAM_RX, tx = ters ? PIN_KAM_RX : PIN_KAM_TX;
  uart.end();
  uart.setRxBufferSize(16384);                      // kare gelirken loop gecikirse taşmasın
  uart.begin(KAM_BAUD, SERIAL_8N1, rx, tx);
  gpio_pullup_en((gpio_num_t)rx);                   // kamera takılı değilken RX boşta kalmasın (çöp satır)
  uart.print("\n?\n");
  t_deneme = millis();
}

void baslat() { uart_ac(); }

void gonder(const char *s) {
  uart.print(s);
  uart.print('\n');
}

static void wifi_yolla() {
  if (!ag[0]) return;
  uart.printf("W %s\t%s\n", ag, sifre);
  son_wifi_ms = millis();
}

void wifi_ver(const char *a, const char *s) {
  strlcpy(ag, a ? a : "", sizeof ag);
  strlcpy(sifre, s ? s : "", sizeof sifre);
  wifi_yolla();
}

// "anahtar=değer" bul
static bool deger(const char *s, const char *anahtar, char *out, size_t n) {
  const char *p = strstr(s, anahtar);
  if (!p) return false;
  p += strlen(anahtar);
  size_t i = 0;
  while (*p && *p != ' ' && i + 1 < n) out[i++] = *p++;
  out[i] = 0;
  return true;
}

static void satir_isle(const char *s) {
  if (strncmp(s, "KAMERA", 6) != 0) return;         // gürültü / yarım satır
  son_ms = millis();
  if (strncmp(s, "KAMERA DURUM", 12) == 0) {
    char b[24];
    if (deger(s, "hiz=", b, sizeof b)) kam_hiz = atof(b);
    if (deger(s, "ip=", b, sizeof b)) strlcpy(kam_ip, strcmp(b, "yok") ? b : "", sizeof kam_ip);
    if (deger(s, "izleyici=", b, sizeof b)) kam_izleyici = atoi(b);
    deger(s, "wifi=", wifi_durum, sizeof wifi_durum);
    return;
  }
  strlcpy(son, s, sizeof son);
  if (strncmp(s, "KAMERA HAZIR", 12) == 0) {        // kamera (yeniden) açıldı: Wi-Fi bilgisini yolla
    kam_ip[0] = 0;
    wifi_yolla();
  }
}

void guncelle() {
  if ((k_kip == UZUNLUK || k_kip == VERI) && millis() - k_son_ms > 500) { k_kip = METIN; k_bozuk++; }  // yarım kaldı
  while (uart.available()) {
    if (k_kip == VERI) {                            // JPEG baytları
      size_t n = min((size_t)uart.available(), (size_t)(k_boy - k_alinan));
      uart.readBytes(kare_tampon + k_alinan, n);
      k_alinan += n; k_son_ms = millis();
      if (k_alinan == k_boy) { k_kip = HAZIR; son_ms = millis(); }
      continue;
    }
    if (k_kip == HAZIR) break;                      // önceki kare alınmadı: yeni baytlar beklesin
    char c = uart.read();
    if (k_kip == UZUNLUK) {
      k_bas[k_bas_n++] = c; k_son_ms = millis();
      if (k_bas_n == 4) {
        k_boy = k_bas[0] | k_bas[1] << 8 | k_bas[2] << 16 | (uint32_t)k_bas[3] << 24;
        k_alinan = 0;
        if (k_boy == 0 || k_boy > sizeof kare_tampon) { k_kip = METIN; k_bozuk++; }
        else k_kip = VERI;
      }
      continue;
    }
    if (sl == 3 && c == 'M' && !memcmp(satir, "RCA", 3)) {   // kare başlığı
      sl = 0; k_bas_n = 0; k_kip = UZUNLUK; k_son_ms = millis();
      continue;
    }
    if (c == '\n' || c == '\r') {
      if (sl) { satir[sl] = 0; satir_isle(satir); sl = 0; }
    } else if (sl < sizeof satir - 1) {
      satir[sl++] = c;
    } else {
      sl = 0;                                       // çok uzun: at
    }
  }
  // 5 s hiç satır gelmezse RX/TX'i değiştirip dene: J4-3/J4-4 kamerada düz (TX-TX) takılmış olabilir.
  if (!son_ms && millis() - t_deneme > 5000) { ters = !ters; uart_ac(); }
  // Kamera bağlı ama IP yok: Wi-Fi bilgisini 3 s'de bir yeniden yolla (kamera ana karttan sonra açılmış olabilir).
  if (ag[0] && !kam_ip[0] && millis() - son_wifi_ms > 3000) wifi_yolla();
}

void kare_iste() { if (k_kip == METIN) gonder("F"); }
bool kare_hazir() { return k_kip == HAZIR; }
const uint8_t *kare() { return kare_tampon; }
size_t kare_boy() { return k_kip == HAZIR ? k_boy : 0; }
void kare_birak() { if (k_kip == HAZIR) k_kip = METIN; }
uint32_t kare_bozuk() { return k_bozuk; }

bool bagli() { return son_ms && millis() - son_ms < 6000; }
const char *ip() { return bagli() ? kam_ip : ""; }
float hiz() { return bagli() ? kam_hiz : 0; }
int izleyici() { return kam_izleyici; }
const char *son_satir() { return son; }

void durum_yaz(Print &out) {
  if (!bagli()) {
    out.printf("Kamera: SATIR GELMİYOR, RX/TX iki yönde de denendi (J4 kablosu? kamera TX GPIO21 -> J4-3, RX GPIO14 <- J4-4, 5V, GND)%s\n",
               son_ms ? "" : " — açılıştan beri hiç gelmedi");
    return;
  }
  if (ters) out.println("  NOT: J4 RX/TX kamerada ters takılı (düz bağlanmış); yazılım uçları değiştirerek çalışıyor");
  out.printf("Kamera: bağlı, %.1f kare/s, Wi-Fi %s, IP %s, izleyici %d\n", kam_hiz, wifi_durum[0] ? wifi_durum : "?",
             kam_ip[0] ? kam_ip : "yok", kam_izleyici);
  if (kam_ip[0]) out.printf("  görüntü: http://%s:81/stream   (tarayıcıda http://%s:81)\n", kam_ip, kam_ip);
  if (son[0]) out.printf("  son satır: %s\n", son);
}

}  // namespace kamera
