# RosCar sürü (roscar_suru)

Labirentte birlikte haritalayan ve nesne arayan küçük ROS2 araçları.

| Klasör | İçerik |
|---|---|
| `belgeler/` | `TASARIM.md` (donanım, mekanik, yazılım), `KALIBRASYON.md` |
| `kicad/` | Ana kart v2 (KiCad), üretim çıktıları, üretici betikler |
| `cad/` | SolidWorks montajı, yazdırmalık STL'ler |
| `firmware/roscar_wifi/` | ESP32-S3 firmware (PlatformIO) |
| `ros2_ws/` | ROS2 colcon workspace; paket `src/roscar_sim` |
| `haritalar/` | Kaydedilen haritalar |
| `arsiv/v1/` | İlk araç (eski, sadece başvuru için) |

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
