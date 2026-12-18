// RosCar v2 — micro-ROS ana yazılımı (Wi-Fi / UDP, ROS 2 Jazzy).
//
// Yayınlar:   /scan   sensor_msgs/LaserScan  her dönerek taramanın sonunda (frame: lazer_link)
//             /odom   nav_msgs/Odometry      20 Hz (odom -> base_link; TF'yi bilgisayardaki odom_tf düğümü yayar)
//             /mesafe sensor_msgs/Range      10 Hz, ön VL53L0X (frame tof_on_link)
//             /mesafe_sol, /mesafe_sag       10 Hz, yan VL53L0X'ler (takılıysa; frame tof_sol_link / tof_sag_link)
//             /kamera/url std_msgs/String   2 s'de bir, kameranın görüntü adresi (http://<ip>:81/stream), bilinince
//             /pil    std_msgs/Float32       0,5 Hz, volt
// Dinler:     /cmd_vel geometry_msgs/Twist   sürüş (tarama sırasında yok sayılır)
//             /tara    std_msgs/Empty        hemen bir tarama yap
// Seri (115200): "t" = tara, "d" = durum.
// Kamera (J4, UART1): açılışta bu Wi-Fi ağının adı/şifresi kameraya yollanır; kamera aynı ağa katılır.
//
// Yapı: sürüş + tarama (gyro 200 Hz, hız denetimi 50 Hz, VL53L0X) çekirdek 1'de yüksek öncelikli bir görevde;
// micro-ROS ana döngüde. Güvenilir (reliable) yayın Wi-Fi'de onay beklerken gyro tümlemesi kesilmesin diye.
#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <sensor_msgs/msg/range.h>
#include <nav_msgs/msg/odometry.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/empty.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/string.h>
#include <string.h>
#include <math.h>
#include "ayarlar.h"
#include "donanim.h"
#include "surus.h"
#include "tarama.h"
#include "kamera.h"

#if !__has_include("wifi_bilgi.h")
#error "include/wifi_bilgi_ornek.h dosyasini include/wifi_bilgi.h adiyla kopyala; Wi-Fi adi/sifresi ve bilgisayarin IP'sini yaz (KURULUM.md Adim 4)"
#endif
#include "wifi_bilgi.h"
#ifndef AJAN_IP
#error "include/wifi_bilgi.h icine AJAN_IP yaz (Ubuntu bilgisayarinin IP'si, ornek: #define AJAN_IP 192, 168, 1, 34) - AJAN_IP tanimli degil"
#endif

#ifdef YALNIZ_ALGI
// -e roscar_algi: yalnız kamera + 3 VL53L0X + IMU yayını. Motor ayarları ölçülmemişse sürüş ve tarama kendiliğinden
// kapalı kalır (surus::ayarlar_tamam() false): /cmd_vel ve /tara yok sayılır, /scan yayınlanmaz.
#else
static_assert(ENKODER_DARBE_TUR > 0, "ENKODER_DARBE_TUR olculmedi: once test yazilimi (KURULUM.md Adim 3), sonucu ayarlar.h'ye yaz");
static_assert(TEKER_MAKS_HIZ > 0, "TEKER_MAKS_HIZ olculmedi: test yazilimi 'h' komutu (KURULUM.md Adim 3)");
#endif

// ---------------- Denetim görevi (sürüş + tarama) ----------------
static volatile float cmd_v = 0, cmd_w = 0;
static volatile uint32_t cmd_ms = 0;                 // son /cmd_vel zamanı (0 = hiç)
static volatile bool istek_tara = false, istek_iptal = false;
static volatile bool ros_bagli = false;

static void denetim_gorevi(void *) {
  double son_tarama_yol = -1e9;                       // açılışta ilk tarama: bağlanınca, araç durunca
  uint32_t dur_baslangic = 0;
  for (;;) {
    surus::guncelle();
    tarama::guncelle();

    if (istek_iptal) { istek_iptal = false; tarama::iptal(); }
    bool cmd_taze = cmd_ms != 0 && millis() - cmd_ms < CMD_ZAMAN_ASIMI_S * 1000;
    bool hareket_istegi = cmd_taze && (fabsf(cmd_v) > 1e-3f || fabsf(cmd_w) > 1e-3f);

    if (tarama::aktif()) {
      if (hareket_istegi) tarama::iptal();             // kullanıcı sürmek istiyor: taramayı bırak
    } else {
      if (hareket_istegi && ros_bagli) {
        float v = cmd_v;
        float m = tarama::son_mesafe();
        if (v > 0 && !isnan(m) && millis() - tarama::son_mesafe_ms() < 300 && m < ON_ENGEL_M) v = 0;   // önde duvar
        surus::hedef(v, cmd_w);
        dur_baslangic = 0;
      } else {
        surus::dur();
        if (surus::duruyor() && dur_baslangic == 0) dur_baslangic = millis();
      }
      bool oto = OTOMATIK_TARAMA && ros_bagli && !hareket_istegi && dur_baslangic &&
                 millis() - dur_baslangic > OTO_TARAMA_BEKLE_S * 1000 &&
                 surus::toplam_yol() - son_tarama_yol >= OTO_TARAMA_YOL_M;
      if ((istek_tara || oto) && tarama::durum() == tarama::Durum::BOS) {
        istek_tara = false;
        if (tarama::baslat()) son_tarama_yol = surus::toplam_yol();
      }
    }
    vTaskDelay(1);
  }
}

// ---------------- micro-ROS ----------------
static rcl_allocator_t allocator;
static rclc_support_t support;
static rcl_node_t node;
static rclc_executor_t executor;
static rcl_publisher_t pub_scan, pub_odom, pub_mesafe[donanim::TOF_SAYI], pub_pil, pub_kamera;
static rcl_subscription_t sub_cmd, sub_tara;
static sensor_msgs__msg__LaserScan msg_scan;
static nav_msgs__msg__Odometry msg_odom;
static sensor_msgs__msg__Range msg_mesafe[donanim::TOF_SAYI];
static std_msgs__msg__String msg_kamera;
static char kamera_url[48];
static std_msgs__msg__Float32 msg_pil;
static geometry_msgs__msg__Twist msg_cmd;
static std_msgs__msg__Empty msg_tara;
static float scan_dizi[TARAMA_DILIM];

static void metin_ata(rosidl_runtime_c__String &s, const char *t) {
  s.data = (char *)t;
  s.size = strlen(t);
  s.capacity = s.size + 1;
}

static builtin_interfaces__msg__Time zaman() {
  int64_t ns = rmw_uros_epoch_nanos();               // ajanla eşitlenmiş saat
  builtin_interfaces__msg__Time t;
  t.sec = (int32_t)(ns / 1000000000LL);
  t.nanosec = (uint32_t)(ns % 1000000000LL);
  return t;
}

static void cmd_geldi(const void *m) {
  const geometry_msgs__msg__Twist *t = (const geometry_msgs__msg__Twist *)m;
  cmd_v = t->linear.x;
  cmd_w = t->angular.z;
  cmd_ms = millis();
  if (cmd_ms == 0) cmd_ms = 1;
}

static void tara_geldi(const void *) { istek_tara = true; }

static void mesajlari_hazirla() {
  metin_ata(msg_scan.header.frame_id, "lazer_link");
  msg_scan.angle_min = -PI;
  msg_scan.angle_increment = 2 * PI / TARAMA_DILIM;
  msg_scan.angle_max = msg_scan.angle_min + (TARAMA_DILIM - 1) * msg_scan.angle_increment;
  msg_scan.time_increment = 0;                       // ölçümler zaten tarama sonu yönüne çevrildi
  msg_scan.range_min = TOF_X_M + TOF_MIN_M;          // değerler dönme merkezinden
  msg_scan.range_max = TOF_X_M + TOF_MAKS_M;
  msg_scan.ranges.data = scan_dizi;
  msg_scan.ranges.size = msg_scan.ranges.capacity = TARAMA_DILIM;

  metin_ata(msg_odom.header.frame_id, "odom");
  metin_ata(msg_odom.child_frame_id, "base_link");
  for (int i = 0; i < 36; i++) msg_odom.pose.covariance[i] = msg_odom.twist.covariance[i] = 0;
  const double kov[6] = {1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2};   // x y z yuvarlanma yunuslama sapma
  for (int i = 0; i < 6; i++) msg_odom.pose.covariance[i * 7] = msg_odom.twist.covariance[i * 7] = kov[i];

  static const char *const cerceve[donanim::TOF_SAYI] = {"tof_on_link", "tof_sol_link", "tof_sag_link"};
  for (int i = 0; i < donanim::TOF_SAYI; i++) {
    metin_ata(msg_mesafe[i].header.frame_id, cerceve[i]);
    msg_mesafe[i].radiation_type = sensor_msgs__msg__Range__INFRARED;
    msg_mesafe[i].field_of_view = TOF_GORUS_ACISI_DER * DEG_TO_RAD;
    msg_mesafe[i].min_range = TOF_MIN_M;
    msg_mesafe[i].max_range = TOF_MAKS_M;
  }
  msg_kamera.data.data = kamera_url;
  msg_kamera.data.capacity = sizeof kamera_url;
  msg_kamera.data.size = 0;
}

static void odom_yayinla(const builtin_interfaces__msg__Time &t) {
  surus::Konum k = surus::konum();
  msg_odom.header.stamp = t;
  msg_odom.pose.pose.position.x = k.x;
  msg_odom.pose.pose.position.y = k.y;
  msg_odom.pose.pose.position.z = 0;
  msg_odom.pose.pose.orientation.x = 0;
  msg_odom.pose.pose.orientation.y = 0;
  msg_odom.pose.pose.orientation.z = sin(k.teta / 2);
  msg_odom.pose.pose.orientation.w = cos(k.teta / 2);
  msg_odom.twist.twist.linear.x = k.v;
  msg_odom.twist.twist.angular.z = k.w;
  (void)rcl_publish(&pub_odom, &msg_odom, NULL);
}

#define KONTROL(x)                                                                   \
  do {                                                                               \
    rcl_ret_t r_ = (x);                                                              \
    if (r_ != RCL_RET_OK) {                                                          \
      Serial.printf("micro-ROS hata %d, satir %d: %s\n", (int)r_, __LINE__, #x);      \
      return false;                                                                  \
    }                                                                                \
  } while (0)

static bool varliklari_olustur() {
  pub_scan = pub_odom = pub_pil = pub_kamera = rcl_get_zero_initialized_publisher();
  for (auto &p : pub_mesafe) p = rcl_get_zero_initialized_publisher();
  sub_cmd = sub_tara = rcl_get_zero_initialized_subscription();
  node = rcl_get_zero_initialized_node();
  executor = rclc_executor_get_zero_initialized_executor();
  allocator = rcl_get_default_allocator();
  KONTROL(rclc_support_init(&support, 0, NULL, &allocator));
  KONTROL(rclc_node_init_default(&node, "roscar", "", &support));
  // /scan ve /odom 512 baytlık UDP paketine sığmaz: parçalanabilsin diye güvenilir (varsayılan) QoS.
  KONTROL(rclc_publisher_init_default(&pub_scan, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "scan"));
  KONTROL(rclc_publisher_init_default(&pub_odom, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
  static const char *const konu[donanim::TOF_SAYI] = {"mesafe", "mesafe_sol", "mesafe_sag"};
  for (int i = 0; i < donanim::TOF_SAYI; i++)
    KONTROL(rclc_publisher_init_best_effort(&pub_mesafe[i], &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), konu[i]));
  KONTROL(rclc_publisher_init_default(&pub_kamera, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "kamera/url"));
  KONTROL(rclc_publisher_init_best_effort(&pub_pil, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "pil"));
  KONTROL(rclc_subscription_init_default(&sub_cmd, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
  KONTROL(rclc_subscription_init_default(&sub_tara, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Empty), "tara"));
  KONTROL(rclc_executor_init(&executor, &support.context, 2, &allocator));
  KONTROL(rclc_executor_add_subscription(&executor, &sub_cmd, &msg_cmd, &cmd_geldi, ON_NEW_DATA));
  KONTROL(rclc_executor_add_subscription(&executor, &sub_tara, &msg_tara, &tara_geldi, ON_NEW_DATA));
  if (rmw_uros_sync_session(1000) != RMW_RET_OK) Serial.println("saat eşitlenemedi (zaman damgaları yanlış olabilir)");
  return true;
}

static void varliklari_yok_et() {
  rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  (void)rcl_publisher_fini(&pub_scan, &node);
  (void)rcl_publisher_fini(&pub_odom, &node);
  for (auto &p : pub_mesafe) (void)rcl_publisher_fini(&p, &node);
  (void)rcl_publisher_fini(&pub_kamera, &node);
  (void)rcl_publisher_fini(&pub_pil, &node);
  (void)rcl_subscription_fini(&sub_cmd, &node);
  (void)rcl_subscription_fini(&sub_tara, &node);
  (void)rclc_executor_fini(&executor);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

enum class Baglanti { AJAN_BEKLE, AJAN_VAR, BAGLI, KOPTU };
static Baglanti baglanti = Baglanti::AJAN_BEKLE;

static void durum_yaz() {
  surus::Konum k = surus::konum();
  const char *b[] = {"ajan bekleniyor", "ajan bulundu", "BAĞLI", "koptu"};
  Serial.printf("Wi-Fi %s (IP %s) | ROS %s | pil %.2f V | x %.2f y %.2f yön %.0f° | ön %.3f sol %.3f sağ %.3f m | tarama %d\n",
                WiFi.status() == WL_CONNECTED ? "bağlı" : "YOK", WiFi.localIP().toString().c_str(),
                b[(int)baglanti], donanim::pil_volt(), k.x, k.y, k.teta * RAD_TO_DEG, tarama::son_mesafe(donanim::TOF_ON),
                tarama::son_mesafe(donanim::TOF_SOL), tarama::son_mesafe(donanim::TOF_SAG), (int)tarama::durum());
  kamera::durum_yaz(Serial);
}

static void seri_komut() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 't') { istek_tara = true; Serial.println("tarama istendi"); }
    if (c == 'd') durum_yaz();
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== RosCar v2 micro-ROS ===");
  donanim::i2c_baslat();
  donanim::i2c_tara(Serial);
  if (!donanim::tof_baslat(&Serial)) Serial.println("VL53L0X: HİÇBİRİ AÇILMADI (tarama yapılamaz)");
  donanim::i2c_tara(Serial);
  kamera::baslat();
  kamera::wifi_ver(WIFI_ADI, WIFI_SIFRE);           // kamera aynı ağa katılır
  Serial.println("Gyro sapması ölçülüyor: aracı kıpırdatma...");
  surus::baslat(Serial);
  xTaskCreatePinnedToCore(denetim_gorevi, "denetim", 8192, NULL, 5, NULL, 1);

  mesajlari_hazirla();
  static char ssid[] = WIFI_ADI, sifre[] = WIFI_SIFRE;
  IPAddress ajan(AJAN_IP);
  Serial.printf("Wi-Fi'ye bağlanıyor; ajan %s:%u\n", ajan.toString().c_str(), AJAN_PORT);
  set_microros_wifi_transports(ssid, sifre, ajan, AJAN_PORT);   // Wi-Fi bağlanana kadar bekler
  WiFi.setSleep(false);                                         // güç tasarrufu gecikmeyi 100 ms'lere çıkarıyor
  Serial.printf("Wi-Fi bağlı, robotun IP'si %s\n", WiFi.localIP().toString().c_str());
}

void loop() {
  static uint32_t t_ping = 0, t_odom = 0, t_mesafe = 0, t_pil = 0, t_durum = 0, t_esitle = 0, t_kamera = 0;
  uint32_t simdi = millis();
  seri_komut();
  kamera::guncelle();
  if (simdi - t_durum > 5000) { t_durum = simdi; durum_yaz(); }

  switch (baglanti) {
    case Baglanti::AJAN_BEKLE:
      if (simdi - t_ping > 500) {
        t_ping = simdi;
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) baglanti = Baglanti::AJAN_VAR;
      }
      break;
    case Baglanti::AJAN_VAR:
      if (varliklari_olustur()) {
        baglanti = Baglanti::BAGLI;
        ros_bagli = true;
        t_esitle = simdi;
        Serial.println("ROS 2 ajanına bağlandı");
      } else {
        varliklari_yok_et();
        baglanti = Baglanti::AJAN_BEKLE;
      }
      break;
    case Baglanti::BAGLI:
      if (simdi - t_ping > 1000) {
        t_ping = simdi;
        if (rmw_uros_ping_agent(50, 3) != RMW_RET_OK) { baglanti = Baglanti::KOPTU; break; }
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(2));
      if (simdi - t_esitle > 60000) { t_esitle = simdi; (void)rmw_uros_sync_session(200); }

      if (tarama::durum() == tarama::Durum::HAZIR) {
        // Araç duruyor: aynı zaman damgasıyla önce odometri, sonra tarama (slam_toolbox o anın TF'sini arar).
        builtin_interfaces__msg__Time t = zaman();
        odom_yayinla(t);
        memcpy(scan_dizi, tarama::sonuc(), sizeof scan_dizi);
        msg_scan.header.stamp = t;
        msg_scan.scan_time = tarama::sure_s();
        rcl_ret_t r = rcl_publish(&pub_scan, &msg_scan, NULL);
        Serial.printf("TARAMA: %lu ölçüm, %.1f s, %.0f° -> /scan %s\n", (unsigned long)tarama::olcum_sayisi(),
                      tarama::sure_s(), tarama::donulen_aci() * RAD_TO_DEG, r == RCL_RET_OK ? "yayınlandı" : "YAYINLANAMADI");
        tarama::sonucu_al();
        t_odom = simdi;
      } else if (tarama::durum() == tarama::Durum::HATA) {
        Serial.printf("TARAMA HATA: %.0f s'de %.0f° dönebildi\n", tarama::sure_s(), tarama::donulen_aci() * RAD_TO_DEG);
        tarama::sonucu_al();
      }
      if (simdi - t_odom >= 50) { t_odom = simdi; odom_yayinla(zaman()); }
      if (simdi - t_mesafe >= 100) {
        t_mesafe = simdi;
        for (int i = 0; i < donanim::TOF_SAYI; i++) {
          float m = tarama::son_mesafe(i);
          if (!donanim::tof_var(i) || isnan(m)) continue;
          msg_mesafe[i].header.stamp = zaman();
          msg_mesafe[i].range = m;
          (void)rcl_publish(&pub_mesafe[i], &msg_mesafe[i], NULL);
        }
      }
      if (simdi - t_kamera >= 2000) {
        t_kamera = simdi;
        if (kamera::ip()[0]) {
          snprintf(kamera_url, sizeof kamera_url, "http://%s:81/stream", kamera::ip());
          msg_kamera.data.size = strlen(kamera_url);
          (void)rcl_publish(&pub_kamera, &msg_kamera, NULL);
        }
      }
      if (simdi - t_pil >= 2000) {
        t_pil = simdi;
        msg_pil.data = donanim::pil_volt();
        (void)rcl_publish(&pub_pil, &msg_pil, NULL);
      }
      break;
    case Baglanti::KOPTU:
      ros_bagli = false;
      istek_iptal = true;                               // dönüyorsa dur; /cmd_vel zaten zaman aşımıyla durur
      cmd_ms = 0;
      if (tarama::durum() == tarama::Durum::HAZIR) tarama::sonucu_al();   // yayınlanamayan eski taramayı at
      varliklari_yok_et();
      baglanti = Baglanti::AJAN_BEKLE;
      Serial.println("ROS 2 bağlantısı koptu, ajan bekleniyor");
      break;
  }
  delay(1);
}
