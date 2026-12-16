// Tanı: yalnız Wi-Fi AP, brownout dedektörü KAPALI, adım adım.
// Motor sürücü başlatılmaz (STBY kartta 10k ile GND -> kapalı), sensörler başlatılmaz.
// POWERON reseti hâlâ geliyorsa besleme gerçekten çöküyor demektir (yazılımla düzelmez).
#include <Arduino.h>
#include <WiFi.h>
#include "soc/rtc_cntl_reg.h"
#include "esp_system.h"
void adim(const char *s) { Serial.printf("[%lu ms] %s\n", (unsigned long)millis(), s); Serial.flush(); delay(1500); }
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(300);
  Serial.printf("\n=== WIFI TANI 2 === reset nedeni %d\n", (int)esp_reset_reason());
  adim("1 boşta");
  WiFi.mode(WIFI_AP);
  adim("2 WiFi.mode(AP) tamam (radyo açıldı)");
  WiFi.setTxPower(WIFI_POWER_2dBm);
  bool ok = WiFi.softAP("RosCar-tani", "roscar2026");
  WiFi.setTxPower(WIFI_POWER_2dBm);
  Serial.printf("3 softAP %s IP %s\n", ok ? "açıldı" : "HATA", WiFi.softAPIP().toString().c_str());
}
void loop() {
  static uint32_t n = 0;
  Serial.printf("çalışıyor %lu s, bağlı: %d\n", (unsigned long)n++, WiFi.softAPgetStationNum());
  delay(1000);
}
