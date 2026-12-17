#include "surus.h"
#include "donanim.h"
#include <math.h>

namespace surus {
using namespace donanim;

// Bir enkoder darbesinin teker çevresinde aldığı yol (m).
static constexpr float METRE_DARBE =
    ENKODER_DARBE_TUR > 0 ? (float)(3.14159265358979 * TEKER_CAP_M / ENKODER_DARBE_TUR) : 0.0f;
static constexpr float IVME = 0.6f;          // m/s², teker hedef hızının en hızlı değişimi (N20 kaymasın)

static bool imu_ok = false;
static float gyro_sapma = 0, gyro_w = 0;
static uint32_t t_gyro = 0, t_denetim = 0, son_hareket_ms = 0;
static int64_t son_enk[2];
static float hiz[2], rampali[2], istenen[2], integ[2];
static double x = 0, y = 0, teta = 0, yol = 0;
static float v_olc = 0, w_olc = 0;
// ROS yazılımında guncelle() ayrı bir görevde, konum() ana döngüde çağrılır: double'lar yarım okunmasın.
static portMUX_TYPE kilit = portMUX_INITIALIZER_UNLOCKED;

bool ayarlar_tamam() { return ENKODER_DARBE_TUR > 0 && TEKER_MAKS_HIZ > 0; }
bool imu_var() { return imu_ok; }
double toplam_yol() {
  portENTER_CRITICAL(&kilit);
  double r = yol;
  portEXIT_CRITICAL(&kilit);
  return r;
}
float teker_hizi(int t) { return hiz[t]; }
Konum konum() {
  portENTER_CRITICAL(&kilit);
  Konum k{x, y, teta, v_olc, w_olc};
  portEXIT_CRITICAL(&kilit);
  return k;
}

static bool hedef_sifir() {
  return istenen[0] == 0 && istenen[1] == 0 && rampali[0] == 0 && rampali[1] == 0;
}

bool duruyor() {
  return hedef_sifir() && fabsf(hiz[0]) < 0.005f && fabsf(hiz[1]) < 0.005f && millis() - son_hareket_ms > 300;
}

void gyro_kalibre(Print &log) {
  if (!imu_ok) return;
  const int N = 300;
  double top = 0, top2 = 0;
  int n = 0;
  for (int i = 0; i < N; i++) {
    float g;
    if (imu_gyro_z(g)) { top += g; top2 += (double)g * g; n++; }
    delay(5);
  }
  if (n < N / 2) { log.println("GYRO: okunamadı, yön enkoderden hesaplanacak"); imu_ok = false; return; }
  double ort = top / n, std = sqrt(fmax(0.0, top2 / n - ort * ort));
  gyro_sapma = ort;
  log.printf("GYRO: sapma %.3f °/s, gürültü %.3f °/s%s\n", ort * RAD_TO_DEG, std * RAD_TO_DEG,
             std * RAD_TO_DEG > 0.5 ? "  ⚠ araç kıpırdadı mı? yeniden başlat" : "");
}

bool baslat(Print &log) {
  motorlar_baslat();
  enkoderler_baslat();
  imu_ok = imu_baslat();
  log.println(imu_ok ? "IMU: LSM6DS3 bulundu (0x6A)" : "IMU: LSM6DS3 YOK -> yön yalnız enkoderden");
  if (imu_ok) gyro_kalibre(log);
  son_enk[0] = enkoder(SOL);
  son_enk[1] = enkoder(SAG);
  t_gyro = t_denetim = micros();
  if (!ayarlar_tamam()) log.println("UYARI: ENKODER_DARBE_TUR / TEKER_MAKS_HIZ ölçülmemiş (ayarlar.h): motorlar çalışmaz");
  return imu_ok;
}

void hedef(float v, float w) {
  v = constrain(v, -MAKS_DOGRUSAL, MAKS_DOGRUSAL);
  w = constrain(w, -MAKS_ACISAL, MAKS_ACISAL);
  float vl = v - w * TEKER_ARASI_M / 2, vr = v + w * TEKER_ARASI_M / 2;
  float tavan = 0.9f * TEKER_MAKS_HIZ, enb = fmaxf(fabsf(vl), fabsf(vr));
  if (enb > tavan && enb > 0) { vl *= tavan / enb; vr *= tavan / enb; }   // oranı koru: dönüş yarıçapı değişmesin
  istenen[0] = vl;
  istenen[1] = vr;
}

void dur() { istenen[0] = istenen[1] = 0; }

static void gyro_adim(uint32_t simdi) {
  float dt = (simdi - t_gyro) * 1e-6f;
  t_gyro = simdi;
  if (dt > 0.05f) dt = 0.05f;
  float g;
  if (!imu_ok || !imu_gyro_z(g)) return;
  g -= gyro_sapma;
  // Araç kesin duruyorsa (komut yok, enkoder kıpırdamıyor) dönüş yok sayılır ve sapma yavaşça güncellenir:
  // sıcaklıkla kayan sapma beklerken yönü bozmasın.
  if (hedef_sifir() && millis() - son_hareket_ms > 500) {
    gyro_sapma += 0.002f * g;
    g = 0;
  }
  portENTER_CRITICAL(&kilit);
  gyro_w = g;
  teta += g * dt;
  portEXIT_CRITICAL(&kilit);
}

static void denetim_adim(uint32_t simdi) {
  float dt = (simdi - t_denetim) * 1e-6f;
  t_denetim = simdi;
  if (dt > 0.1f) dt = 0.1f;
  float ds[2];
  for (int t = 0; t < 2; t++) {
    int64_t c = enkoder(t);
    int64_t d = c - son_enk[t];
    son_enk[t] = c;
    if (d != 0) son_hareket_ms = millis();
    ds[t] = d * METRE_DARBE;
    hiz[t] += HIZ_SUZGEC * (ds[t] / dt - hiz[t]);
  }
  // Odometri: konum enkoderden, yön gyrodan (IMU yoksa enkoderden).
  float dsm = (ds[0] + ds[1]) / 2;
  portENTER_CRITICAL(&kilit);
  if (!imu_ok) teta += (ds[1] - ds[0]) / TEKER_ARASI_M;
  x += dsm * cos(teta);
  y += dsm * sin(teta);
  yol += fabsf(dsm);
  v_olc = (hiz[0] + hiz[1]) / 2;
  w_olc = imu_ok ? gyro_w : (hiz[1] - hiz[0]) / TEKER_ARASI_M;
  portEXIT_CRITICAL(&kilit);

  if (!ayarlar_tamam()) { motorlar_dur(); return; }
  float adim = IVME * dt;
  for (int t = 0; t < 2; t++) {
    rampali[t] += constrain(istenen[t] - rampali[t], -adim, adim);
    if (rampali[t] == 0 && istenen[t] == 0) { motor_yaz(t, 0); integ[t] = 0; continue; }
    float e = (rampali[t] - hiz[t]) / TEKER_MAKS_HIZ;
    integ[t] = constrain(integ[t] + e * dt, -0.6f / HIZ_KI, 0.6f / HIZ_KI);
    float u = rampali[t] / TEKER_MAKS_HIZ + HIZ_KP * e + HIZ_KI * integ[t];
    u = constrain(u, -1.0f, 1.0f);
    float a = fabsf(u);
    // Ölü bölge: N20 küçük PWM'de dönmez; çıkışı ölü bölgenin üstüne taşı.
    u = a < 0.005f ? 0.0f : copysignf(MOTOR_OLU_BOLGE + (1 - MOTOR_OLU_BOLGE) * a, u);
    motor_yaz(t, u);
  }
}

void guncelle() {
  uint32_t simdi = micros();
  if (simdi - t_gyro >= 5000) gyro_adim(simdi);
  if (simdi - t_denetim >= (uint32_t)(1e6f / DENETIM_HZ)) denetim_adim(simdi);
}

}  // namespace surus
