// Dönerek tarama: araç yerinde döner (yalnız ön sensör: ~370°, üç sensör: ~200°), her VL53L0X ölçümü o anki
// yönle (gyro) ve sensörün yeri/yönüyle eşlenir,
// sonuç dönme merkezine göre TARAMA_DILIM dilimlik 360° bir "lazer taraması" olur (sensor_msgs/LaserScan gibi).
//
// Dilim i'nin açısı: -π + i·(2π/TARAMA_DILIM), taramanın BİTTİĞİ andaki araç yönüne göre (x ileri, y sol).
// Değer: metre (dönme merkezinden; sensörün yeri hesaba katılmış), +INFINITY = o yönde 1,2 m içinde duvar yok,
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

// Sürüş sırasında son mesafe (tarama dışında da okunur), m; yoksa NAN. i: donanim::TOF_ON / TOF_SOL / TOF_SAG
float son_mesafe(int i = 0);
uint32_t son_mesafe_ms(int i = 0);

}  // namespace tarama
