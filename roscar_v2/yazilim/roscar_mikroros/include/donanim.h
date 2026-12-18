// Donanım katmanı: TB6612 motorlar, enkoderler (PCNT), LSM6DS3 gyro, VL53L0X, pil.
// Hem ROS yazılımı (src/ros) hem test yazılımı (src/test) bunu kullanır.
#pragma once
#include <Arduino.h>
#include "ayarlar.h"

namespace donanim {

constexpr int SOL = 0, SAG = 1;

bool i2c_hat_kontrol(Print &out);  // SDA/SCL boşta 1 mi (Wire açılmadan önce çağır)
void i2c_baslat();
void i2c_tara(Print &out);          // bağlı adresleri yazar (VL53L0X 0x30/0x31/0x32 ya da 0x29, LSM6DS3 0x6A)

// Motorlar. u: -1..1 (işaret = ileri/geri, MOTOR_TERS uygulanmış). |u| < 0,001 -> fren.
void motorlar_baslat();
void motor_yaz(int taraf, float u);
void motorlar_dur();

// Enkoderler (4x okuma). ENK_TERS uygulanmış: teker ileri dönünce artar.
void enkoderler_baslat();
int64_t enkoder(int taraf);

// LSM6DS3. Gyro Z, rad/s (ROS: saat yönü tersine pozitif), sapma çıkarılmamış.
bool imu_baslat();
bool imu_gyro_z(float &rad_s);

// VL53L0X'ler (ön J1, sol J7, sağ J8), sürekli kip. tof_baslat() takılı olanları açar, kaç tane açıldığını döner.
// hazir() beklemeden bakar; oku() hazırsa çağrılmalı. Taraf verilmezse ön sensör.
constexpr int TOF_ON = 0, TOF_SOL = 1, TOF_SAG = 2, TOF_SAYI = 3;
extern const char *const TOF_AD[TOF_SAYI];  // "ön", "sol", "sağ"
int tof_baslat(Print *out = nullptr);
bool tof_var(int i = TOF_ON);       // o sensör açıldı mı
int tof_sayisi();                   // açık sensör sayısı
const char *tof_hata(int i = TOF_ON);  // son tof_baslat() ayrıntısı (kimlik kayıtları, hangi adımda kaldı)
bool tof_hazir(int i = TOF_ON);
float tof_oku(int i = TOF_ON);      // metre; menzil dışı = +INFINITY, hata/zaman aşımı = NAN

float pil_volt();

}  // namespace donanim
