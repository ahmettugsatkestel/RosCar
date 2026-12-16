# RosCar-Pi (Raspberry Pi 4 aracı) — mekanik

2026-12-16. Parçalar `roscar_v2/cad/sw/` içinde (aynı SolidWorks klasörü), STL'ler `roscar_v2/cad/stl/`.

| Dosya | Ne |
|---|---|
| `pi_kasa.SLDPRT` | Alt kasa 90×108×28: N20 ×2 (enkoder yukarı), sarhoş cebi, XL4015 + TB6612 kızağı, 70×30 pertinaks (ESP32) kızağı |
| `pi_orta_kat.SLDPRT` | 2,5 mm kat: Pi 4 ayakları (M2.5), 2×18650 yuvası yeri, kapak kenarı |
| `pi_ust_kapak.SLDPRT` | Kapak 90×108×28, Kamera Modül 3 ön duvarda, USB/Ethernet ve SD ağızları |
| `pi_sarhos_pul_{2,4}mm.SLDPRT` | Sarhoş teker kısa gelirse cebe pul |
| `kaba_*.SLDPRT` | Montaj kontrolü için kaba modeller (Pi 4, kamera, pil yuvası, XL4015, ESP32+pertinaks, teker, sarhoş) |
| `RosCar_Pi_MONTAJ.SLDASM` | Montaj |

Çerçeve: yer z=0, +Y ön. Teker ekseni y=4, z=25 (Ø50 teker). Kasa altı yerden 18,4; orta kat üstü 48,9; kapak üstü 76,9.

## Kaynaklar

- Pi 4 ölçüleri ✔ Raspberry Pi 4 resmî mekanik çizimi (85×56, delikler 58×49, Ø2,7).
- Kamera Modül 3 ✔ resmî ürün özeti (25×23,862, delik 21×12,5, Ø2,2; lens merkezi alttan ~14,4).
- XL4015: 53×21×14 (direnc.net), 51×26,3×14 (Motorobit, ekranlı) — kızak ikisini de alır.
- 2×18650 yuva: 75×41×20 (Motorobit, kapaksız).
- Teker: robotus 50×11 geçmeli, 3 mm D adaptörü.
- Sarhoş: trudyo yeşil, 20 mm metal bilye, 2× M3×10. ⚠ Boyu ve delik aralığı sayfada yok.

## Montaj kontrolü (2026-12-16)

- Çakışma: yalnız N20 mili ↔ teker göbeği 33,8 mm³ ×2 (mil tekere ~4,8 mm giriyor, beklenen).
- En yakın mesafeler: Pi–kamera 0,39 · Pi–kapak 0,5 · Pi–pil yuvası 0,7 · XL4015–orta kat 1,4 · teker–kasa 1,0 · pil yuvası–kapak 1,8 mm.
- Temas (bilerek): kamera kartı kapak ön duvarına, sarhoş cep tavanına, kapak orta kat kenarına.
- STL hacmi SolidWorks hacmiyle %0,01 içinde: kasa 70000,6 · orta kat 25587,6 · kapak 35333,6 mm³.

## ⚠ Ölçülecek

- Sarhoş toplam boyu (yer → vida yüzü): cep 28 mm sayar; kısaysa 2/4 mm pul.
- ESP32 kartının ölçüsü (30 / 38 pin): 70×30 pertinaks + 55×28 DevKit varsayıldı.
- Pi 4'ü GPIO 5 V'tan beslemek giriş korumasını atlar; XL4015 çıkışı bağlamadan önce 5,1 V ölçülür.
