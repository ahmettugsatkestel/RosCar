// RosCar v2 — Wi-Fi ile tarayıcıdan sürme (ROS gerekmez).
// Kart kendi Wi-Fi ağını açar (AP). Bilgisayar ya da telefon bu ağa bağlanır, tarayıcıda http://192.168.4.1
// Sayfa: ileri/geri/sol/sağ düğmeleri (basılı tut), WASD / ok tuşları, hız çubuğu, canlı VL53L0X mesafeleri
// (ön / sol / sağ), kamera görüntüsü, enkoder sayıları, gyro yönü, pil.
// Kamera: J4'teki kamera kartına bu ağın adı/şifresi UART'tan yollanır; kamera ağa katılınca sayfada görüntüsü çıkar.
//
// Güvenlik: 0,4 s komut gelmezse motorlar durur (sayfa kapanır / Wi-Fi koparsa araç kaçmaz). İleri giderken
// önde ON_ENGEL_M'den yakın engel varsa ileri hareket kesilir. Hız değişimi rampalıdır (akım sıçraması ve
// ESP'nin resetlenmesi olmasın).
//
// Bu yazılım hız denetimi (enkoder geri beslemesi) KULLANMAZ: PWM doğrudan verilir, bu yüzden ENKODER_DARBE_TUR
// ve TEKER_MAKS_HIZ ölçülmeden de çalışır. Motor yönleri ayarlar.h'deki *_MOTOR_TERS ile düzeltilir.
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include "donanim.h"
#include "kamera.h"

using namespace donanim;

constexpr const char *AP_ADI = "RosCar-v2";
constexpr const char *AP_SIFRE = "roscar2026";     // en az 8 karakter (WPA2). İstersen değiştir.
constexpr uint32_t KOMUT_ZAMAN_ASIMI_MS = 400;
constexpr float RAMPA_SN = 2.5f;                    // PWM değişim hızı: 1 / s başına (tam hıza 0,4 s)

static WebServer sunucu(80);
static float hedef[2] = {0, 0}, simdiki[2] = {0, 0};
static uint32_t son_komut_ms = 0;
static float mesafe_m[TOF_SAYI] = {NAN, NAN, NAN};
static bool imu_ok = false;
static float gyro_sapma = 0, yon_rad = 0;
static bool engel_kesti = false;

static const char SAYFA[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="tr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RosCar v2</title>
<style>
body{font-family:system-ui,Arial,sans-serif;background:#1e1f24;color:#eee;margin:0;padding:16px;user-select:none}
h1{font-size:20px;margin:0 0 10px}
.izgara{display:grid;grid-template-columns:repeat(3,90px);grid-template-rows:repeat(3,90px);gap:8px;margin:12px 0}
button{font-size:26px;border:0;border-radius:12px;background:#3a3d46;color:#fff;touch-action:none}
button:active,button.basili{background:#2f7df6}
#dur{background:#c0392b;font-size:18px}
.kutu{background:#2a2c33;border-radius:10px;padding:10px 14px;margin:8px 0;max-width:420px}
.buyuk{font-size:34px;font-weight:700}
.uyari{color:#ff8c69}
label{display:block;margin-top:6px}
</style></head><body>
<h1>RosCar v2 · Wi-Fi sürüş</h1>
<div class="kutu"><img id="kam" alt="" style="width:100%;max-width:420px;display:none;border-radius:8px">
 <div id="kamy">kamera bekleniyor…</div></div>
<div class="kutu">Ön mesafe: <span class="buyuk" id="mes">–</span> <span id="engel" class="uyari"></span><br>
 Sol: <b id="mes_sol">–</b> · Sağ: <b id="mes_sag">–</b></div>
<div class="izgara">
 <span></span><button data-y="ileri">▲</button><span></span>
 <button data-y="sol">◀</button><button id="dur">DUR</button><button data-y="sag">▶</button>
 <span></span><button data-y="geri">▼</button><span></span>
</div>
<div class="kutu">
 <label>Hız: <b id="hizy">40</b> %<br><input type="range" id="hiz" min="15" max="100" value="40" style="width:100%"></label>
 <label>Dönüş hızı: <b id="donusy">35</b> %<br><input type="range" id="donus" min="15" max="100" value="35" style="width:100%"></label>
 <small>Klavye: W A S D ya da ok tuşları (basılı tut). Boşluk = dur.</small>
</div>
<div class="kutu" id="durum">bağlanıyor…</div>
<script>
const $=id=>document.getElementById(id);
let yon=null, zam=null, kamIp=null;
const hiz=()=>+$('hiz').value, donus=()=>+$('donus').value;
$('hiz').oninput=()=>$('hizy').textContent=hiz();
$('donus').oninput=()=>$('donusy').textContent=donus();
function komut(){
  let l=0,r=0;
  if(yon==='ileri'){l=r=hiz();} else if(yon==='geri'){l=r=-hiz();}
  else if(yon==='sol'){l=-donus();r=donus();} else if(yon==='sag'){l=donus();r=-donus();}
  fetch('/sur?sol='+l+'&sag='+r).catch(()=>{});
}
function basla(y){ if(yon===y) return; yon=y; komut(); clearInterval(zam); zam=setInterval(komut,150);
  document.querySelectorAll('[data-y]').forEach(b=>b.classList.toggle('basili',b.dataset.y===y)); }
function birak(){ yon=null; clearInterval(zam); fetch('/sur?sol=0&sag=0').catch(()=>{});
  document.querySelectorAll('[data-y]').forEach(b=>b.classList.remove('basili')); }
document.querySelectorAll('[data-y]').forEach(b=>{
  b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);basla(b.dataset.y);});
  b.addEventListener('pointerup',birak); b.addEventListener('pointercancel',birak);
});
$('dur').onclick=birak;
const tus={w:'ileri',arrowup:'ileri',s:'geri',arrowdown:'geri',a:'sol',arrowleft:'sol',d:'sag',arrowright:'sag'};
addEventListener('keydown',e=>{const y=tus[e.key.toLowerCase()]; if(y){e.preventDefault();basla(y);} if(e.key===' ')birak();});
addEventListener('keyup',e=>{if(tus[e.key.toLowerCase()]===yon)birak();});
addEventListener('blur',birak);
async function guncelle(){
  try{
    const d=await (await fetch('/durum')).json();
    const mm=v=> v===null ? 'yok' : (v<0 ? '> 120 cm' : (v/10).toFixed(1)+' cm');
    $('mes').textContent = mm(d.mesafe_mm); $('mes_sol').textContent = mm(d.sol_mm); $('mes_sag').textContent = mm(d.sag_mm);
    if(d.kamera_ip && kamIp!==d.kamera_ip){ kamIp=d.kamera_ip; $('kam').src='http://'+kamIp+':81/stream'; $('kam').style.display='block'; }
    $('kamy').textContent = d.kamera_ip ? 'Kamera '+d.kamera_ip+' · '+d.kamera_hiz.toFixed(1)+' kare/s'
                          : (d.kamera_bagli ? 'Kamera bağlı, Wi-Fi bekleniyor…' : 'Kamera J4\'ten cevap vermiyor');
    $('engel').textContent = d.engel ? 'ÖNDE ENGEL: ileri kesildi' : '';
    $('durum').innerHTML = 'Enkoder sol: <b>'+d.enk_sol+'</b> · sağ: <b>'+d.enk_sag+'</b><br>'+
      'Gyro yön: <b>'+(d.imu? d.yon_der.toFixed(1)+'°' : 'IMU yok')+'</b><br>'+
      'Motor PWM sol: '+d.pwm_sol+' % · sağ: '+d.pwm_sag+' %<br>'+
      'Pil (J6): '+d.pil_v.toFixed(2)+' V · Wi-Fi: '+d.istemci+' cihaz bağlı';
  }catch(e){ $('durum').textContent='bağlantı yok'; }
}
setInterval(guncelle,300); guncelle();
</script></body></html>)HTML";

static void sayfa() { sunucu.send_P(200, "text/html; charset=utf-8", SAYFA); }

static float sinirla(float v) { return v > 1 ? 1 : (v < -1 ? -1 : v); }

static void sur() {
  hedef[SOL] = sinirla(sunucu.arg("sol").toFloat() / 100.0f);
  hedef[SAG] = sinirla(sunucu.arg("sag").toFloat() / 100.0f);
  son_komut_ms = millis();
  sunucu.send(200, "text/plain", "ok");
}

// JSON için mm: null = sensör yok / okunmuyor, -1 = menzil dışı
static const char *mm_json(int i, char *b, size_t n) {
  float m = mesafe_m[i];
  if (!tof_var(i) || isnan(m)) return "null";
  if (isinf(m)) return "-1";
  snprintf(b, n, "%.0f", m * 1000);
  return b;
}

static void durum() {
  char b[480], m0[12], m1[12], m2[12];
  snprintf(b, sizeof b,
           "{\"mesafe_mm\":%s,\"sol_mm\":%s,\"sag_mm\":%s,\"engel\":%s,\"enk_sol\":%lld,\"enk_sag\":%lld,"
           "\"imu\":%s,\"yon_der\":%.1f,\"pwm_sol\":%d,\"pwm_sag\":%d,\"pil_v\":%.2f,\"istemci\":%d,"
           "\"kamera_bagli\":%s,\"kamera_ip\":\"%s\",\"kamera_hiz\":%.1f}",
           mm_json(TOF_ON, m0, sizeof m0), mm_json(TOF_SOL, m1, sizeof m1), mm_json(TOF_SAG, m2, sizeof m2),
           engel_kesti ? "true" : "false", (long long)enkoder(SOL), (long long)enkoder(SAG),
           imu_ok ? "true" : "false", yon_rad * RAD_TO_DEG, (int)lroundf(simdiki[SOL] * 100),
           (int)lroundf(simdiki[SAG] * 100), pil_volt(), WiFi.softAPgetStationNum(),
           kamera::bagli() ? "true" : "false", kamera::ip(), kamera::hiz());
  sunucu.send(200, "application/json", b);
}

// Ölü bölge: küçük komutlar motoru kıpırdatmaz; 0 dışındaki her komutu MOTOR_OLU_BOLGE'den başlat.
static float olu_bolge(float u) {
  if (fabsf(u) < 0.01f) return 0;
  return copysignf(MOTOR_OLU_BOLGE + (1 - MOTOR_OLU_BOLGE) * fabsf(u), u);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== RosCar v2 WEB ===");
  motorlar_baslat();                                // önce motorlar: STBY açılmadan fren
  motorlar_dur();
  // Wi-Fi açılırken radyo kısa süre yüksek akım çeker; USB'den beslenirken bu 3,3 V'u düşürüp
  // "BROWNOUT" resetine yol açabiliyor (görüldü 2026-12-09). Verici gücü düşük tutulur (oda içi için yeterli) ve Wi-Fi sensörlerden ÖNCE açılır:
  // brownout olursa VL53L0X açılışın ortasında kalmasın (ESP resetlenir, sensörün beslemesi kesilmez).
  Serial.println("Wi-Fi açılıyor...");
  Serial.flush();
  WiFi.mode(WIFI_AP);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.softAP(AP_ADI, AP_SIFRE);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.setSleep(false);
  bool hat = i2c_hat_kontrol(Serial);
  if (hat) {
    i2c_baslat();
    delay(50);
    for (int deneme = 0; deneme < 3 && tof_sayisi() == 0; deneme++) {
      tof_baslat(deneme == 2 ? &Serial : nullptr);
      if (tof_sayisi() == 0) delay(100);
    }
    if (tof_sayisi()) tof_baslat(&Serial);           // açılmayan varsa bir kez daha dene, sonucu yaz
    i2c_tara(Serial);
    imu_ok = imu_baslat();
    Serial.println(imu_ok ? "IMU: bulundu" : "IMU: YOK");
  } else {
    Serial.println("I2C hattı bozuk: sensörler atlandı, yalnız sürüş çalışır");
  }
  enkoderler_baslat();
  if (imu_ok) {                                     // kıpırdatmadan 1 s gyro sapması
    double t = 0; int n = 0; float g;
    uint32_t t0 = millis();
    while (millis() - t0 < 1000) { if (imu_gyro_z(g)) { t += g; n++; } delay(5); }
    gyro_sapma = n ? t / n : 0;
  }
  sunucu.on("/", sayfa);
  sunucu.on("/sur", sur);
  sunucu.on("/durum", durum);
  sunucu.onNotFound([] { sunucu.send(404, "text/plain", "yok"); });
  sunucu.begin();
  kamera::baslat();
  kamera::wifi_ver(AP_ADI, AP_SIFRE);               // kamera bu ağa katılır, IP'sini UART'tan bildirir
  Serial.printf("Wi-Fi ağı: %s  şifre: %s\n", AP_ADI, AP_SIFRE);
  Serial.printf("Tarayıcıda aç: http://%s\n", WiFi.softAPIP().toString().c_str());
}

void loop() {
  sunucu.handleClient();
  kamera::guncelle();
  uint32_t simdi = millis();

  for (int i = 0; i < TOF_SAYI; i++)
    if (tof_hazir(i)) mesafe_m[i] = tof_oku(i);
  static uint32_t son_kam_yaz = 0;
  if (simdi - son_kam_yaz > 10000) { son_kam_yaz = simdi; kamera::durum_yaz(Serial); }

  static uint32_t son_gyro = 0;
  if (imu_ok && simdi - son_gyro >= 5) {
    float g;
    float dt = (simdi - son_gyro) / 1000.0f;
    if (son_gyro && imu_gyro_z(g)) yon_rad += (g - gyro_sapma) * dt;
    son_gyro = simdi;
  }

  static uint32_t son_motor = 0;
  if (simdi - son_motor >= 10) {
    float dt = (simdi - son_motor) / 1000.0f;
    son_motor = simdi;
    float h[2] = {hedef[SOL], hedef[SAG]};
    if (simdi - son_komut_ms > KOMUT_ZAMAN_ASIMI_MS) h[SOL] = h[SAG] = 0;   // komut kesildi -> dur
    engel_kesti = false;
    bool ileri = h[SOL] > 0 && h[SAG] > 0;
    float on = mesafe_m[TOF_ON];
    if (ileri && !isnan(on) && !isinf(on) && on < ON_ENGEL_M) {
      h[SOL] = h[SAG] = 0;
      engel_kesti = true;
    }
    float adim = RAMPA_SN * dt;
    for (int t = 0; t < 2; t++) {
      simdiki[t] += constrain(h[t] - simdiki[t], -adim, adim);
      if (h[t] == 0 && fabsf(simdiki[t]) < adim) simdiki[t] = 0;
      motor_yaz(t, olu_bolge(simdiki[t]));
    }
  }
}
