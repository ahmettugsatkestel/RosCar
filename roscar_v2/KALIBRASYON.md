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
| `imu_olcek` | (yoktu)| **0.9788** | IMU açıyı %2,2 fazla ölçüyor (3 test, aşağıda) |

Çalıştırma (varsayılanlar henüz güncellenmedi, parametreyle verilir):

```bash
ros2 run roscar_sim roscar_kopru --ros-args \
  -p tik_tur:=858.9 -p teker_r:=0.01625 -p iz:=0.0851 -p yaw_imu:=true -p imu_olcek:=0.9788
```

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

→ `imu_olcek = 1800 / 1839,1 = 0,9788`

### Açık konular

- `gyro ile enkoder yönü ters!` uyarısı dönüşlerde ara sıra çıkıyor; toplam açılarda IMU ve encoder aynı yönde. Yanlış alarm olabilir, incelenecek.
- Araç iki kez WiFi'dan düştü (biri dururken). Güç kaynağı / pil kontrol edilmeli.
- Geri dönüş testi (`araclar/geri_donus_testi.py`): odometriye göre 1,8 mm / 0,3° ile döndü; gerçek kayma düzgün zeminde ölçülecek.
- Sırada: EKF (`robot_localization`), ToF kalibrasyonu, `slam_toolbox`, Nav2.
