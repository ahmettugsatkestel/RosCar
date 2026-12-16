// Dönerek tarama: araç yerinde ~370° döner, tek VL53L0X'in her ölçümü o anki yönle (gyro) eşlenir,
// sonuç dönme merkezine göre TARAMA_DILIM dilimlik 360° bir "lazer taraması" olur (sensor_msgs/LaserScan gibi).
//
// Dilim i'nin açısı: -π + i·(2π/TARAMA_DILIM), taramanın BİTTİĞİ andaki araç yönüne göre (x ileri, y sol).
// Değer: metre (dönme merkezinden; sensörün TOF_X_M öndeliği eklenmiş), +INFINITY = o yönde 1,2 m içinde duvar yok,
// NAN = o dilime ölçüm düşmedi.
#pragma once
#include <Arduino.h>
#include "ayarlar.h"

namespace tarama {

enum class Durum { BOS, DONUYOR, DURUYOR, HAZIR, HATA };

bool baslat();               // araç duruyorsa başlatır
void iptal();
void guncelle();             // her loop()'ta (surus::guncelle()'den sonra)
Durum durum();
bool aktif();                // DONUYOR ya da DURUYOR

// Durum HAZIR iken: sonuç dizisi ve bilgiler. sonucu_al() durumu BOS'a döndürür.
const float *sonuc();
void sonucu_al();
uint32_t olcum_sayisi();
float sure_s();
float donulen_aci();         // rad, son taramada gyro ile ölçülen toplam dönüş

// Sürüş sırasında son ön mesafe (tarama dışında da VL53L0X okunur), m; yoksa NAN.
float son_mesafe();
uint32_t son_mesafe_ms();

}  // namespace tarama
