# RosCar v2 — Kalibrasyon kayıtları

## 2026-12-15 — Encoder ve IMU (ilk kalibrasyon)

Araç: N20 motorlar (6 V'luk, 5 V ile sürülüyor, TB6612), LSM6DS3 IMU, ön VL53L0X.
Ölçümler `roscar_kopru` üzerinden, araç WiFi ile bağlıyken yapıldı.

### Sonuç: `roscar_kopru` parametreleri

| Parametre   | Eski   | Yeni       | Nasıl bulundu |
|-------------|--------|------------|---------------|
| `tik_tur`   | 330    | **858.9**  | Teker elle 10 tur çevrildi: sol 859,1 / sağ 858,6 tik/tur |
| `teker_r`   | 0.017  | **0.01625**| Teker çapı kumpasla 32,5 mm |
| `iz`        | 0.083  | **0.0851** | Yerinde 360° dönüş, gerçek açı bantla ölçüldü (iki deneme: 85,8 ve 84,5 mm → ortalama) |
| `imu_olcek` | (yoktu)| **−1.022** | Gyro Z **ters** ve %2,2 eksik ölçüyor (2026-12-15 düzeltmesine bak) |

Bu değerler artık `roscar_kopru` varsayılanları; ayrıca parametre vermeye gerek yok.

### Encoder

- Yön kontrolü: `P 400 0` / `P 0 400` / `P 400 400` ile her teker ileri döndü, ilgili enkoder + saydı (gözle doğrulandı).
- 10 tur elle (araç havada): sol −8596, −8591 (ilk iki denemede teker ters çevrildi); sağ +8586 → **858,9 tik/tur**.
  - Eski 330 değeriyle odometri mesafeyi ~2,6 kat fazla hesaplıyordu.
- Düz gitme: 0,1 m/s, encoder 62,3 cm dedi; gerçek mesafe ile uyumlu bulundu.
- Yerinde dönüş (tekerler kaydığı için encoder açıyı fazla ölçüyor → `iz` büyütüldü):

| Deneme | `iz` ayarı | Encoder | IMU (ham) | Gerçek (bant) |
|--------|-----------|---------|-----------|---------------|
| 1      | 83 mm     | 369,7°  | 365,7°    | ≈357,8° (sağ ön köşe 0,8 mm geride) |
| 2      | 85,8 mm   | 354,7°  | 368,2°    | ≈360° (0,3 mm) |

### IMU (LSM6DS3, ±500 dps)

- Ham gyro sapması ≈ −0,086 rad/s (≈ −4,9 °/s). Firmware açılışta ve araç dururken sapmayı ölçüp çıkarıyor
  → **araç açılırken ilk saniyelerde kıpırdatılmamalı.**
- `Z` komutundan sonra 20 s durağan: kalan sapma −0,0098 °/s (≈ 0), gürültü σ ≈ 0,002 rad/s (0,11 °/s).
- Ölçek: IMU açıyı fazla ölçüyor

| Test | Fazlalık |
|------|----------|
| Motorla yerinde dönüş 1 | %2,2 |
| Motorla yerinde dönüş 2 | %2,3 |
| Elle 5 tur (1800° → 1839,1°) | %2,17 |

→ ~~`imu_olcek = 1800 / 1839,1 = 0,9788`~~ **YANLIŞ**, aşağıdaki düzeltmeye bakın.

### ⚠️ Düzeltme (aynı gün): gyro Z işareti ters

Yukarıdaki tablolar tek-tur açıları `360° + artık` diye yorumladı. Gyro ters olduğu için IMU aslında
`−(360° − artık)` ölçüyordu; ±360° belirsizliği bunu gizledi. `araclar/donus_kaydi.py` ile 50 Hz
kayıtta görüldü: encoder +355,5°, IMU **−341,3°**. Köprünün `gyro ile enkoder yönü ters!` uyarısı doğruydu.

Doğru değerler:

| Test | IMU (gerçek işaretiyle) | Gerçek | Oran |
|------|-------------------------|--------|------|
| Motorla dönüş 1 | −354,3° | ≈357,8° | 1,010 |
| Motorla dönüş 2 | −351,8° | ≈360°   | 1,023 |
| Elle 5 tur      | −1760,9° | 1800°  | **1,022** |

→ `imu_olcek = −1.022` (işaret + ölçek). Doğrulama (`donus_kaydi_2.csv`): IMU 357,0°, encoder 355,3°,
EKF 357,0°; dönüş boyunca fark ≤ 1,7°.

## 2026-12-15 — EKF (robot_localization)

- `gercek.launch.py` varsayılan `ekf:=true`: köprü ham teker odometrisini `/odom_teker`'e verir
  (`tf_yayinla:=false`, `yaw_imu:=false`), `ekf_node` (`config/ekf.yaml`) `/odom` + TF üretir.
- Birleştirilen: teker vx, vyaw (σ² 0,02, kayma yüzünden zayıf), IMU yaw (araçta 208 Hz tümlenmiş,
  σ² 1e-4) ve vyaw (σ² 2e-5).
- Köprüde: hızlar firmware saatinden (WiFi yığılması hızı bozmaz); durağanken (tekerler kıpırdamıyor ve
  komut yok, ~0,2 s) IMU yaw sabit tutulur (ZUPT). 24 s durağan: kayma 0.
- İlk denemede EKF gyro hızını (gz) tümlüyordu: WiFi gecikmesi + ters gyro ile 1 turda +22° hata.
  Araçta tümlenen yaw'a geçildi.
- Bilinen sınır: ZUPT yüzünden araç elle (tekerler dönmeden) çevrilirse EKF bunu görmez.

### Kapalı rota testi (EKF ile)

`araclar/geri_donus_testi.py --rota kare`: 60 ileri → sağ → 60 → sağ → 85 → sağ → 60 → sağ → 25
(toplam 2,90 m, 4 × 90° dönüş, ~60 s).

| | İleri/geri | Yön |
|---|---|---|
| Odometri (EKF) | 0,8 mm geride | 0,00° |
| Gerçek (bantla) | **2,6 mm geride** | sağ ön köşe 0,5 mm geride → **≈1,4°** sağa |

→ 2,9 m'lik turda gerçek konum hatası ≈ 3 mm, yön hatası ≈ 1,4°.

### Açık konular

- Araç iki kez WiFi'dan düştü (biri dururken). Güç kaynağı / pil kontrol edilmeli.
- Geri dönüş testi (`araclar/geri_donus_testi.py`): odometriye göre 1,8 mm / 0,3° ile döndü; gerçek kayma düzgün zeminde ölçülecek.
- Sırada: ToF kalibrasyonu, `slam_toolbox` (scan matching kapalı), Nav2.
