// Ana kart <-> kamera kartı (Freenove ESP32-S3 CAM) bağlantısı: UART1, J4, 921600 (KAM_BAUD), düz metin satırları + "F" ile istenen JPEG kareleri.
//
// Ana kart -> kamera:  "W <ağ adı>\t<şifre>"  Wi-Fi'ye bağlan (görüntü http://<ip>:81/stream)
//                      "?"                    durum sor
//                      "k ..."                kamera ayar komutu (kamera_seri.ino başındaki liste)
// Kamera -> ana kart:  "KAMERA DURUM hiz=<kare/s> ip=<ip|yok> izleyici=<n> wifi=<durum>"  (2 s'de bir)
//                      "KAMERA HAZIR ..." (açıldı), "KAMERA AYAR ..." (komut yanıtı), "KAMERA HATASI ..."
// Ana kart -> kamera:  "F"  bir kare iste; kamera J4'ten "RCAM" + 4 bayt uzunluk (little-endian) + JPEG yollar.
//   Bilgisayardaki roscar_kamera (kaynak.py RcamCozucu) aynı biçimi okur: ana kart kareyi USB'ye aynen aktarır.
// Kamera açılınca Wi-Fi bilgisini bilmez; ana kart IP gelene kadar 3 s'de bir yeniden yollar.
#pragma once
#include <Arduino.h>

namespace kamera {

void baslat();
void wifi_ver(const char *ad, const char *sifre);   // ad boşsa Wi-Fi istenmez
void guncelle();                                    // her loop()'ta
void gonder(const char *satir);                     // ham satır (ör. "k parlak 50")
bool bagli();                                       // son 6 s içinde kameradan satır geldi
const char *ip();                                   // "" = yok
float hiz();                                        // kare/s
int izleyici();
const char *son_satir();                            // kameradan gelen son satır (DURUM dışı)
void durum_yaz(Print &out);

// Kare aktarımı (Wi-Fi'siz, J4 kablosundan): iste -> hazır olunca al -> bırak (sonraki istenebilir)
void kare_iste();
bool kare_hazir();
const uint8_t *kare();
size_t kare_boy();
void kare_birak();
uint32_t kare_bozuk();                              // yarım/bozuk gelen kare sayısı

}  // namespace kamera
