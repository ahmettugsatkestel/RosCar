// Sürüş: iki teker hız denetimi (PI), gyro ile yön, odometri.
// guncelle() her loop()'ta çağrılır; içeride gyro 200 Hz, hız denetimi DENETIM_HZ ile çalışır.
#pragma once
#include <Arduino.h>

namespace surus {

struct Konum {
  double x, y;      // m, odom çerçevesi (açılışta 0,0)
  double teta;      // rad, sarılmamış (360°'yi geçince 2π'den büyük olur)
  float v, w;       // ölçülen doğrusal (m/s) ve açısal (rad/s) hız
};

bool baslat(Print &log);             // motor + enkoder + IMU; IMU yoksa yön enkoderden (false döner)
void gyro_kalibre(Print &log);       // araç kıpırdamadan ~1,5 s
void hedef(float v, float w);        // m/s, rad/s (sınırlanır)
void dur();
void guncelle();

Konum konum();
bool imu_var();
bool duruyor();                      // hedef 0 ve tekerler durmuş
double toplam_yol();                 // gidilen toplam yol, m (dönüş sayılmaz)
float teker_hizi(int taraf);         // ölçülen, m/s
bool ayarlar_tamam();                // ENKODER_DARBE_TUR ve TEKER_MAKS_HIZ ölçülüp yazılmış mı

}  // namespace surus
