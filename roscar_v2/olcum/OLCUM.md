# RosCar v2 — kart ölçüm listesi

Resimler:
- [olcum_parca_yuzu.png](olcum_parca_yuzu.png): soketlerin olduğu üst yüz, üstten bakış.
- [olcum_lehim_yuzu.png](olcum_lehim_yuzu.png): bakır yolların olduğu alt yüz, kartı ters çevirince gördüğün hali (**aynalı**).

Resimlerdeki etiketler `ağ adı ·pin no` biçiminde. Kare ped = 1. pin. Soket pinleri:
- **U1A**: ESP DevKit'in J1 sırası (3V3 ·1 … 5V ·21).
- **U1B**: ESP DevKit'in J3 sırası (GND ·1 …).
- **U2A / U2B**: TB6612 modülünün iki sırası.
- **U3A / U3B**: IMU modülünün iki sırası.

Kaynak: `kicad/roscar_v2.kicad_sch` netlisti ve `roscar_v2.kicad_pcb`, 2026-12-08. Son DRC raporunda (`kicad/raporlar/drc_son.rpt`) bağlanmamış yol yok.

---

## 0. Hazırlık

1. USB kablosunu ve 5 V beslemeyi çıkar.
2. **ESP, TB6612 ve IMU modüllerini soketlerinden çıkar.** Modül takılıyken bip ölçümü modülün içinden geçip yanlış sonuç verebilir.
3. Multimetreyi **bip (süreklilik)** kademesine al. Uçları birbirine değdirip bip sesini dene.

## 1. Kısa devre kontrolü — burada BİP ÖTMEMELİ

| # | Kırmızı uç | Siyah uç | Beklenen |
|---|---|---|---|
| K1 | J5 ·1 (5V giriş) | J5 ·2 (GND) | bip yok |
| K2 | C3 + bacağı (5V, resimde V2) | J5 ·2 | bip yok* |
| K3 | U1A ·1 (3V3) | U1B ·1 (GND) | bip yok |
| K4 | U1A ·21 (5V) | U1A ·1 (3V3) | bip yok |
| K5 | J1 ·2 (SCL) | J1 ·3 (SDA) | bip yok |
| K6 | J2 ·1 (MA1) | J2 ·6 (MA2) | bip yok |
| K7 | J3 ·1 (MB1) | J3 ·6 (MB2) | bip yok |

\* C1 (470 µF) ve C3 (100 µF) dolarken bip bir an ötüp susabilir, bu normal. **Sürekli** ötüyorsa kısa devre var: güç vermeden önce bul.

## 2. GND hattı — BİP ÖTMELİ

Siyah uç **J5 ·2** üzerinde kalsın. Kırmızı uçla sırayla şunlara değ:

U1B ·1, U1B ·21, U1B ·22 (ESP GND) · U2A ·8, U2B ·8 (TB6612) · U3A ·3, U3A ·7, U3B ·4, U3B ·5 (IMU) · J1 ·4, J7 ·5, J8 ·5 (VL53L0X) · J2 ·5, J3 ·5 (motor kabloları) · J4 ·2 (kamera) · J6 ·2 · C1 −, C3 −, C4 − bacakları · R2 ve R3'ün GND ucu

Bip ötmeyen nokta varsa önce **W2** ve **W4** köprü tellerinin iki ucunun lehimine bak. Sonra o noktaya giden yolda kırık ya da kopuk olup olmadığını büyüteçle kontrol et.

## 3. 5 V hattı — BİP ÖTMELİ

| Nereden | Nereye | Not |
|---|---|---|
| J5 ·1 | SW1 ·1 | 5 V girişi |
| SW1 ·1 | SW1 ·2 | **Yalnız anahtar açıkken ya da köprü takılıyken öter.** Anahtar takılı değilse burada bip yok, ESP'ye 5 V gitmemesinin sebebi bu. |
| SW1 ·2 | C3 +, C1 +, J4 ·1, U2B ·1 | anahtardan sonraki 5 V |
| SW1 ·2 | U1A ·21 (ESP 5V) | **W1** köprü telinden geçer |

## 4. 3,3 V hattı — BİP ÖTMELİ

| Nereden | Nereye | Not |
|---|---|---|
| U1A ·1 | U1A ·2, U2B ·2, U3A ·2, U3A ·6, J2 ·2, J3 ·2 | ESP'nin 3V3 çıkışı |
| U1A ·1 | J1 ·1, J7 ·2, J8 ·2 | **W3** köprü telinden geçer |

## 5. Sinyal yolları — BİP ÖTMELİ (bir yanındaki pinle ÖTMEMELİ)

| Sinyal | ESP soketi | Gittiği yer |
|---|---|---|
| PWMA | U1A ·7 | U2A ·1 |
| AIN2 | U1A ·8 | U2A ·2 |
| AIN1 | U1A ·9 | U2A ·3 |
| STBY | U1A ·10 | U2A ·4, R3 ·1 |
| BIN1 | U1A ·11 | U2A ·5 |
| BIN2 | U1A ·12 | U2A ·6 |
| PWMB | U1A ·15 | U2A ·7 |
| ENC_LA | U1A ·4 | J2 ·3 |
| ENC_LB | U1A ·5 | J2 ·4 |
| ENC_RB | U1A ·18 | J3 ·4 |
| ENC_RA | U1A ·19 | J3 ·3 |
| SCL | U1B ·16 | J1 ·2, J7 ·3, J8 ·3, U3A ·4 |
| SDA | U1B ·17 | J1 ·3, J7 ·4, J8 ·4, U3A ·5 |
| XSHUT_L | U1B ·8 | J7 ·1 |
| XSHUT_R | U1B ·9 | J8 ·1 |
| CAM RX | U1B ·7 | J4 ·3 |
| CAM TX | U1B ·6 | J4 ·4 |
| MA1 / MA2 | U2B ·4 / U2B ·5 | J2 ·1 / J2 ·6 |
| MB2 / MB1 | U2B ·6 / U2B ·7 | J3 ·6 / J3 ·1 |

Direnç kademesinde ölçülecekler:
- **J6 ·1 ile U1B ·4 arası:** ≈ 100 kΩ (R1).
- **U1B ·4 ile GND arası:** ≈ 100 kΩ (R2). C4 dolarken değer birkaç saniye artar, sonra oturur.
- **U1A ·10 (STBY) ile GND arası:** ≈ 10 kΩ (R3).

## 6. Güç açık — gerilim ölçümü (resimdeki mavi V noktaları)

Modülleri geri tak ve **USB'yi çıkar**. SW1'i kapat: anahtar yoksa SW1 ·1 ile SW1 ·2 arasına köprü tak. J5'ten 5 V ver: J5 ·1 = +, J5 ·2 = −. Multimetre DC V kademesinde olsun, **siyah uç G (J5 ·2)** noktasında.

| Nokta | Yer | Beklenen | Yoksa nereye bak |
|---|---|---|---|
| V1 | J5 ·1 | ≈ 5 V | güç kaynağı, klemens yönü |
| V2 | C3 + bacağı | ≈ 5 V | V1 var V2 yoksa SW1 köprüsü / anahtarı |
| V3 | U1A ·21 (ESP 5V) | ≈ 5 V | **W1** teli |
| V4 | U2B ·1 (TB6612 VM) | ≈ 5 V | SW1 ·2 → U2B yolu |
| V5 | J4 ·1 (kamera 5V) | ≈ 5 V | SW1 ·2 → J4 yolu |
| V6 | U1A ·1 (ESP 3V3) | ≈ 3,3 V | V3 yoksa ESP 5 V almıyordur. V3 varsa ESP kartının regülatörüne bak. |
| V7 | U2B ·2 (TB6612 VCC) | ≈ 3,3 V | 3V3 yolu |
| V8 | U3A ·2 (IMU VIN) | ≈ 3,3 V | 3V3 yolu |
| V9 | J2 ·2 (sol enkoder +) | ≈ 3,3 V | 3V3 yolu |
| V10 | J3 ·2 (sağ enkoder +) | ≈ 3,3 V | 3V3 yolu |
| V11 | J1 ·1 (VL53L0X 3V3) | ≈ 3,3 V | **W3** teli |
| V12 | R3 ·1 (STBY, U2A ·4'ün hemen altı) | ≈ 3,3 V | Test yazılımı çalışırken ESP bu pini 1 yapar. 0 V ise ESP çalışmıyordur ya da program başlamamıştır. |

**USB ile J5'i aynı anda bağlama.** Espressif'in ESP32-S3-DevKitC-1 v1.1 kullanıcı kılavuzu ("Power Supply Options" bölümü, 2026-12-09'da okundu) kartın üç besleme yolunu "mutually exclusive", yani birbirini dışlayan seçenekler olarak sayıyor: (1) USB portları, (2) 5V ve G pinleri, (3) 3V3 ve G pinleri. Kartımızda J5 → SW1 → W1 yolu ESP'nin 5V pinine (2. yol) bağlanıyor. ⚠ DevKit şemasında USB ile 5V pini arasında diyot olup olmadığını okumadım: SCH_ESP32-S3-DevKitC-1_V1.1_20221130.pdf.
Hem J5'ten beslemek hem bilgisayarla konuşmak gerekiyorsa, 5 V telini kesen bir USB kablosu (yalnız veri) ya da USB güç kesici aparat kullan.

⚠ J6'ya 6,6 V'tan yüksek gerilim verme. 100k/100k bölücü gerilimi yarıya indirir; 6,6 V'ta ESP pinine 3,3 V düşer (Hesap).

---

Resimleri yeniden üretmek için iki adım var:
1. KiCad'in python'u ile PCB'den `pcb.json` dosyası çıkarılır (pad, yol ve dolgu bilgisi).
2. `python kicad/araclar/olcum_ciz.py pcb.json roscar_v2/olcum` komutu çalıştırılır (Pillow gerekir).
