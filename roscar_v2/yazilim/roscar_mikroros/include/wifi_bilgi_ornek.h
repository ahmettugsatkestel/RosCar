// Bu dosyayı AYNI klasöre "wifi_bilgi.h" adıyla kopyala ve doldur.
// wifi_bilgi.h .gitignore'da: şifren depoya (GitHub'a) gitmez. Bu örnek dosyaya şifre YAZMA.
//
// ESP32-S3 yalnız 2,4 GHz ağa bağlanır. ROS 2 bilgisayarı da aynı ağda olmalı.
// Kamera için doldurduğun kamera/CameraWebServer/wifi_bilgi.h'deki iki satırı buraya kopyalayabilirsin.
#pragma once

#define WIFI_ADI   "ag_adi"
#define WIFI_SIFRE "sifre"

// micro-ROS ajanının çalıştığı bilgisayarın (Ubuntu) IP adresi, virgülle.
// Ubuntu'da öğrenmek için:  hostname -I   (ilk sayı, ör. 192.168.1.34)
#define AJAN_IP    192, 168, 1, 100
