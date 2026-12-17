#include "tarama.h"
#include "surus.h"
#include "donanim.h"
#include <math.h>
#include <string.h>

namespace tarama {

static constexpr float IKI_PI = 6.28318530718f;
static constexpr int MAKS_OLCUM = 1200;        // 370° / 0,5 rad/s ≈ 13 s, 33 ms'de bir ölçüm ≈ 400; pay bol
struct Olcum { float yon; float r; };          // yon: tarama başına göre (rad)
static Olcum olcumler[MAKS_OLCUM];
static uint32_t n_olcum = 0;
static float dilim[TARAMA_DILIM];
static Durum d = Durum::BOS;
static double yon0 = 0;
static uint32_t t0 = 0, t_bitis = 0;
static float donus = 0;
static float mesafe = NAN;
static uint32_t mesafe_ms = 0;

Durum durum() { return d; }
bool aktif() { return d == Durum::DONUYOR || d == Durum::DURUYOR; }
const float *sonuc() { return dilim; }
void sonucu_al() { if (d == Durum::HAZIR || d == Durum::HATA) d = Durum::BOS; }
uint32_t olcum_sayisi() { return n_olcum; }
float sure_s() { return (t_bitis - t0) / 1000.0f; }
float donulen_aci() { return donus; }
float son_mesafe() { return mesafe; }
uint32_t son_mesafe_ms() { return mesafe_ms; }

bool baslat() {
  if (aktif() || !surus::ayarlar_tamam() || !donanim::tof_var() || !surus::duruyor()) return false;
  n_olcum = 0;
  yon0 = surus::konum().teta;
  t0 = millis();
  d = Durum::DONUYOR;
  surus::hedef(0, TARAMA_ACISAL_HIZ);
  return true;
}

void iptal() {
  if (aktif()) surus::dur();
  if (d != Durum::BOS) d = Durum::BOS;
}

// Her ölçümü taramanın bittiği andaki yöne göre dilimlere dağıtır.
static void hesapla() {
  float son = (float)(surus::konum().teta - yon0);
  donus = son;
  static float top[TARAMA_DILIM];
  static uint16_t n[TARAMA_DILIM], n_bos[TARAMA_DILIM];
  memset(top, 0, sizeof top);
  memset(n, 0, sizeof n);
  memset(n_bos, 0, sizeof n_bos);
  const float aralik = IKI_PI / TARAMA_DILIM;
  for (uint32_t i = 0; i < n_olcum; i++) {
    float a = remainderf(olcumler[i].yon - son, IKI_PI);          // [-π, π]
    int j = (int)lroundf((a + IKI_PI / 2) / aralik) % TARAMA_DILIM;
    if (j < 0) j += TARAMA_DILIM;
    if (isinf(olcumler[i].r)) n_bos[j]++;
    else { top[j] += olcumler[i].r + TOF_X_M; n[j]++; }            // sensör dönme merkezinin TOF_X_M önünde
  }
  // Dilimde duvar ölçümü "boş" ölçümlerden azsa o yön açık sayılır.
  for (int j = 0; j < TARAMA_DILIM; j++)
    dilim[j] = (n[j] && n[j] >= n_bos[j]) ? top[j] / n[j] : (n_bos[j] ? INFINITY : NAN);
}

void guncelle() {
  // VL53L0X her zaman okunur: tarama dışında ön engel ve /mesafe için.
  if (donanim::tof_hazir()) {
    float r = donanim::tof_oku();
    mesafe = r;
    mesafe_ms = millis();
    if (aktif() && !isnan(r) && n_olcum < MAKS_OLCUM) {
      surus::Konum k = surus::konum();
      // Ölçüm son ~33 ms'nin ortalamasıdır: yönü yarım bütçe kadar geri al.
      float yon = (float)(k.teta - yon0) - k.w * (TOF_ZAMAN_BUTCESI_US * 0.5e-6f);
      olcumler[n_olcum++] = {yon, r};
    }
  }
  if (d == Durum::DONUYOR) {
    float don = (float)(surus::konum().teta - yon0);
    float beklenen_s = TARAMA_TOPLAM_ACI / TARAMA_ACISAL_HIZ;
    if (fabsf(don) >= TARAMA_TOPLAM_ACI) {
      surus::dur();
      d = Durum::DURUYOR;
    } else if (millis() - t0 > 3000 + 3 * 1000 * beklenen_s) {   // takıldı (teker kaydı, duvara sürtme)
      surus::dur();
      t_bitis = millis();
      donus = don;
      d = Durum::HATA;
    }
  } else if (d == Durum::DURUYOR && surus::duruyor()) {
    t_bitis = millis();
    hesapla();
    d = Durum::HAZIR;
  }
}

}  // namespace tarama
