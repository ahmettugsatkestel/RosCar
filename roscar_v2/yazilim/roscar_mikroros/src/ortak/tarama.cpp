#include "tarama.h"
#include "surus.h"
#include "donanim.h"
#include <math.h>
#include <string.h>

namespace tarama {

static constexpr float IKI_PI = 6.28318530718f;
static constexpr int MAKS_OLCUM = 1200;        // 370° / 0,5 rad/s ≈ 13 s, 33 ms'de bir ölçüm ≈ 400; pay bol
struct Olcum { float yon; float r; };          // yon: tarama başına göre (rad); r: dönme merkezinden (m)
static Olcum olcumler[MAKS_OLCUM];
static uint32_t n_olcum = 0;
static float dilim[TARAMA_DILIM];
static Durum d = Durum::BOS;
static double yon0 = 0;
static uint32_t t0 = 0, t_bitis = 0;
static float donus = 0;
static float mesafe[donanim::TOF_SAYI] = {NAN, NAN, NAN};
static uint32_t mesafe_ms[donanim::TOF_SAYI] = {0, 0, 0};
static float hedef_aci = TARAMA_TOPLAM_ACI;

// Sensörlerin yeri ve baktığı yön, dönme merkezine göre (x ileri, y sol). ayarlar.h
struct Yer { float x, y, yon; };
static const Yer YER[donanim::TOF_SAYI] = {
    {TOF_X_M, 0, 0},                                   // ön
    {TOF_YAN_X_M, TOF_YAN_Y_M, IKI_PI / 4},            // sol: +y
    {TOF_YAN_X_M, -TOF_YAN_Y_M, -IKI_PI / 4},          // sağ: -y
};

Durum durum() { return d; }
bool aktif() { return d == Durum::DONUYOR || d == Durum::DURUYOR; }
const float *sonuc() { return dilim; }
void sonucu_al() { if (d == Durum::HAZIR || d == Durum::HATA) d = Durum::BOS; }
uint32_t olcum_sayisi() { return n_olcum; }
float sure_s() { return (t_bitis - t0) / 1000.0f; }
float donulen_aci() { return donus; }
float son_mesafe(int i) { return mesafe[i]; }
uint32_t son_mesafe_ms(int i) { return mesafe_ms[i]; }

bool baslat() {
  if (aktif() || !surus::ayarlar_tamam() || donanim::tof_sayisi() == 0 || !surus::duruyor()) return false;
  n_olcum = 0;
  hedef_aci = donanim::tof_sayisi() == donanim::TOF_SAYI ? TARAMA_TOPLAM_ACI_UC : TARAMA_TOPLAM_ACI;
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
    else { top[j] += olcumler[i].r; n[j]++; }
  }
  // Dilimde duvar ölçümü "boş" ölçümlerden azsa o yön açık sayılır.
  for (int j = 0; j < TARAMA_DILIM; j++)
    dilim[j] = (n[j] && n[j] >= n_bos[j]) ? top[j] / n[j] : (n_bos[j] ? INFINITY : NAN);
}

void guncelle() {
  // VL53L0X'ler her zaman okunur: tarama dışında ön engel ve /mesafe için.
  for (int i = 0; i < donanim::TOF_SAYI; i++) {
    if (!donanim::tof_hazir(i)) continue;
    float r = donanim::tof_oku(i);
    mesafe[i] = r;
    mesafe_ms[i] = millis();
    if (!aktif() || isnan(r) || n_olcum >= MAKS_OLCUM) continue;
    surus::Konum k = surus::konum();
    // Ölçüm son ~33 ms'nin ortalamasıdır: yönü yarım bütçe kadar geri al.
    float yon = (float)(k.teta - yon0) - k.w * (TOF_ZAMAN_BUTCESI_US * 0.5e-6f);
    const Yer &y = YER[i];
    if (isinf(r)) { olcumler[n_olcum++] = {yon + y.yon, INFINITY}; continue; }
    // Duvardaki nokta, dönme merkezine göre: açı ve uzaklık
    float px = y.x + r * cosf(y.yon), py = y.y + r * sinf(y.yon);
    olcumler[n_olcum++] = {yon + atan2f(py, px), sqrtf(px * px + py * py)};
  }
  if (d == Durum::DONUYOR) {
    float don = (float)(surus::konum().teta - yon0);
    float beklenen_s = hedef_aci / TARAMA_ACISAL_HIZ;
    if (fabsf(don) >= hedef_aci) {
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
