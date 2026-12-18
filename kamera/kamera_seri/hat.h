// Komut satırı okuyucu (USB ve ana kart UART'ı için ayrı tampon). Arduino'nun otomatik işlev bildirimleri
// .ino'nun başına konduğu için yapı burada tanımlı.
#pragma once
#include <Arduino.h>
struct Hat { Stream *s; char b[160]; uint8_t n; };
