# RosCar sürü (roscar_suru)

Labirentte birlikte haritalayan ve nesne arayan küçük ROS2 araçları.

| Klasör | İçerik |
|---|---|
| `belgeler/` | `TASARIM.md`, `KALIBRASYON.md`, `KURULUM.md`, `olcum/` |
| `kicad/` | Ana kart v2 (KiCad), üretim çıktıları, üretici betikler |
| `cad/` | SolidWorks montajı, yazdırmalık STL'ler |
| `firmware/` | ESP32-S3 ana kart firmware'leri: `roscar_wifi` (UDP), `roscar_mikroros` (micro-ROS) |
| `kamera/` | ESP32-S3-CAM (OV5640) çizimleri, araçlar, FOMO rehberi |
| `roscar_pi/` | Raspberry Pi 4'lü araç |
| `ros2_ws/` | ROS2 colcon workspace: `roscar_sim`, `roscar_harita`, `roscar_kamera` |
| `haritalar/` | Kaydedilen haritalar |
| `arsiv/v1/` | İlk araç (eski, sadece başvuru için) |

Claude ile çalışırken önce `CLAUDE.md` okunur (Ubuntu ve Windows ortak notları).

## Çalıştırma

```bash
cd ~/roscar_suru/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch roscar_sim sim.launch.py
```

## İsim kuralları

- Klasör ve dosya adları küçük harf + alt çizgi, boşluk ve Türkçe karakter yok.
- ROS2 paket adları REP 144'e uyar: `roscar_` ile başlar, küçük harf, alt çizgi (ör. `roscar_sim`).
- `ros2_ws/build`, `install`, `log` derleme çıktısıdır, gite girmez.
