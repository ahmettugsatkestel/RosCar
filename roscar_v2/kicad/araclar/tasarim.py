"""RosCar v2 ana kart — tek kaynak tanım (şema + PCB bu dosyadan üretilir).

Koordinatlar ROBOT çerçevesinde (mm): X sağa, Y ileri, (0,0) = iki teker ekseninin ortası
(LSM6DS3 bu noktanın tam üstünde). KiCad'e çevirme: kx = 100 + X, ky = 100 - Y.

Kart: tek yüz (bakır yalnız B.Cu), bütün parçalar delikli (THT), modüller dişi soketle takılır.
Elde (toner transfer + kimyasal) üretim için: yol >= 1.5 mm (kullanıcı, 2026-11-30), aralık >= 0.6 mm.

Kaynaklar:
- ESP32-S3-DevKitC-1 J1/J3 pin sırası: Espressif user guide v1.1, "Header Block" tablosu (G1).
  GPIO35/36/37 N16R8'de (oktal PSRAM) kullanılamaz; GPIO38 kart üstü RGB LED (aynı belge).
- Sıra arası 25.4 mm: KiCad forumu + Espressif PCB çizimi "25.40mm" (G3) -> ⚠ kartı ölçerek doğrula.
- TB6612FNG modül sırası: eski roscarpcb şeması (kullanıcının modülü) + yaygın modül etiketi.
- LSM6DS3 modül bacakları: eski roscarpcb şeması (J11/J12) — ⚠ modülün üstündeki yazıyla doğrula.
- VL53L0X V2: VIN GND SCL SDA GPIO1 XSHUT (eski şema J10).
- N20 enkoderli motor 6 pin: M1 GND C1(A) C2(B) VCC M2 (yaygın Çin tipi, JST PH2.0) — ⚠ kabloyla doğrula.
"""

NC = None

# Her parça: ref, value, symbol (lib_id), footprint, pins {no: ağ}, yer: (ped_a, (X,Y), yön, ped_b)
#   yön: ped_a'dan ped_b'ye birim vektör (robot çerçevesi).  body: gövdenin hangi yöne baktığı (isteğe bağlı)
P = []


def part(ref, value, sym, fp, pins, a_xy, d, a="1", b="2", body=None, note=""):
    P.append(dict(ref=ref, value=value, sym=sym, fp=fp, pins=pins, a=a, b=b, a_xy=a_xy, d=d, body=body, note=note))


CG = "Connector_Generic:Conn_01x%02d"
PS = "Connector_PinSocket_2.54mm:PinSocket_1x%02d_P2.54mm_Vertical"
PH = "Connector_PinHeader_2.54mm:PinHeader_1x%02d_P2.54mm_Vertical"

# --- ESP32-S3-DevKitC-1 N16R8 (2 x 22 dişi soket, sıra arası 25.4 mm — kullanıcı doğruladı), kartın ORTASINDA.
#     J1 öne (Y=+12.7), J3 arkaya (Y=-12.7). Anten ucu (pin 1) SOLDA, USB SAĞDA.
esp_j1 = {i: NC for i in range(1, 23)}
esp_j1.update({1: "+3V3", 2: "+3V3",              # 3 = RST(EN) boş
               4: "ENC_LA", 5: "ENC_LB",           # GPIO4, GPIO5
               7: "PWMA", 8: "AIN2", 9: "AIN1",    # GPIO7, GPIO15, GPIO16
               10: "STBY", 11: "BIN1", 12: "BIN2", # GPIO17, GPIO18, GPIO8
               15: "PWMB",                         # GPIO9   (GPIO3 / GPIO46 strapping: boş)
               18: "ENC_RB", 19: "ENC_RA",         # GPIO12, GPIO13
               21: "+5V"})          # 22 = GND: DevKitC içinde J3 GND pinlerine bağlı, kartta boş
esp_j3 = {i: NC for i in range(1, 23)}
esp_j3.update({1: "GND", 4: "VBAT_ADC",            # GPIO1 = ADC1_CH0
               6: "CAM_TXD", 7: "CAM_RXD",         # GPIO42 = TX -> kamera RX, GPIO41 = RX <- kamera TX
               8: "XSHUT_L", 9: "XSHUT_R",         # GPIO40 (MTDO), GPIO39 (MTCK) -> yan VL53L0X XSHUT
                                                   #   (Espressif DevKitC-1 v1.1 kılavuzu J3 tablosu, 2026-11-24 okundu)
               16: "I2C_SCL", 17: "I2C_SDA",       # GPIO48, GPIO47 (LSM6DS3 + VL53L0X ortak hat)
               21: "GND", 22: "GND"})
part("U1A", "ESP32-S3-DevKitC-1 J1", CG % 22, PS % 22, esp_j1, (-26.67, 12.7), (1, 0))
part("U1B", "ESP32-S3-DevKitC-1 J3", CG % 22, PS % 22, esp_j3, (-26.67, -12.7), (1, 0))

# --- LSM6DS3 modülü (mor kart, kullanıcının resmi): sağ sıra VIN 3V3 GND SCL SDA CS SA0, sol sıra OCS INT2 INT1 SCX SDX.
#     Sıralar arası 10.16 mm; sol sıra sağdakinin 2..6. pinleriyle hizalı. DevKitC'nin ALTINDA, alçak lehimli.
#     CS -> 3V3 (I2C kipi), SA0 -> GND (adres 0x6A). VIN kullanılmıyor (3V3 doğrudan).
part("U3A", "LSM6DS3 (VIN..SA0)", CG % 7, PS % 7,
     {1: NC, 2: "+3V3", 3: "GND", 4: "I2C_SCL", 5: "I2C_SDA", 6: "+3V3", 7: "GND"},
     (5.08, 7.62), (0, -1))
part("U3B", "LSM6DS3 (OCS..SDX)", CG % 5, PS % 5,
     {1: NC, 2: NC, 3: NC, 4: "GND", 5: "GND"},          # OCS boş; SCx/SDx -> GND (LSM6DS3 DS s.18 Tablo 2)
     (-5.08, 5.08), (0, -1))

# --- TB6612FNG modülü (2 x 8 dişi soket, sıra arası 17.78 mm = 0,7"; GrabCAD modelinde 17,46 — ⚠ cetvelle doğrula)
part("U2A", "TB6612FNG kontrol", CG % 8, PS % 8,
     {1: "PWMA", 2: "AIN2", 3: "AIN1", 4: "STBY", 5: "BIN1", 6: "BIN2", 7: "PWMB", 8: "GND"},
     (-8.89, 17.78), (1, 0))
part("U2B", "TB6612FNG güç", CG % 8, PS % 8,
     {1: "+5V", 2: "+3V3", 3: NC, 4: "MA1", 5: "MA2", 6: "MB2", 7: "MB1", 8: "GND"},   # 3 = GND: modül içinde 8 ile bağlı
     (-8.89, 35.56), (1, 0))

# --- N20 enkoderli motorlar, kablo sırası (kullanıcının resmi): 1 Motor+  2 Enk+(VCC)  3 A  4 B  5 Enk-(GND)  6 Motor-
#     JST PH 2.0 (⚠ soket adımını motorla doğrula). Pin 1 dış uçta.
JPH = "Connector_JST:JST_PH_B6B-PH-K_1x06_P2.00mm_Vertical"
part("J2", "Motor SOL (N20 enk.)", CG % 6, JPH,
     {1: "MA1", 2: "+3V3", 3: "ENC_LA", 4: "ENC_LB", 5: "GND", 6: "MA2"}, (-30.0, 24.0), (1, 0))
part("J3", "Motor SAG (N20 enk.)", CG % 6, JPH,
     {1: "MB1", 2: "+3V3", 3: "ENC_RA", 4: "ENC_RB", 5: "GND", 6: "MB2"}, (30.0, 24.0), (-1, 0))

# --- VL53L0X: ön tutucuda; 4 damarlı Dupont. VIN = 3V3: çip AVDD ve SDA/SCL mutlak en çok 3,6 V
#     (VL53L0X DS DocID029104 Rev2 s.22 Tablo 6) -> modülde regülatör olsa da olmasa da güvenli.
part("J1", "VL53L0X kablosu", CG % 4, PH % 4,
     {1: "+3V3", 2: "I2C_SCL", 3: "I2C_SDA", 4: "GND"}, (-8.89, -20.46), (0, -1))
# --- Yan VL53L0X'ler (2026-11-24, kullanıcı isteği): J1'in yanında, satırları J1 ile hizalı (3V3/SCL/SDA/GND düz geçer),
#     1. pin XSHUT (ESP'ye en yakın uç). Üç sensör aynı adreste (0x29) açılır; açılışta XSHUT ile sırayla adres verilir.
part("J7", "VL53L0X SOL", CG % 5, PH % 5,
     {1: "XSHUT_L", 2: "+3V3", 3: "I2C_SCL", 4: "I2C_SDA", 5: "GND"}, (-3.81, -17.92), (0, -1))
part("J8", "VL53L0X SAG", CG % 5, PH % 5,
     {1: "XSHUT_R", 2: "+3V3", 3: "I2C_SCL", 4: "I2C_SDA", 5: "GND"}, (1.27, -17.92), (0, -1))

# --- Kamera kartı (ESP32-S3-CAM) Dupont: 5V, GND, RX(ESP), TX(ESP)
part("J4", "KAMERA kablosu", CG % 4, PH % 4,
     {1: "+5V", 2: "GND", 3: "CAM_RXD", 4: "CAM_TXD"}, (-16.51, -27.62), (0, 1))

# --- Güç: kullanıcının güç devresinden 5V -> klemens -> anahtar -> +5V  (sağ arka)
part("J5", "5V GIRIS", CG % 2,
     "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2_1x02_P5.00mm_Horizontal",
     {1: "VIN_5V", 2: "GND"}, (21.0, -37.0), (-1, 0))
part("SW1", "ACMA/KAPAMA", CG % 3, PH % 3, {1: "VIN_5V", 2: "+5V", 3: NC}, (27.0, -41.5), (1, 0))

# --- Pil gerilimi ölçümü (pil + -> bölücü -> GPIO1)
part("J6", "VBAT olcum", CG % 2, PH % 2, {1: "VBAT", 2: "GND"}, (-36.0, -36.0), (1, 0))
RAX = "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal"
part("R1", "100k", "Device:R", RAX, {1: "VBAT", 2: "VBAT_ADC"}, (-30.0, -30.0), (0, 1))
part("R2", "100k", "Device:R", RAX, {1: "VBAT_ADC", 2: "GND"}, (-26.0, -22.38), (0, -1))
part("C4", "100nF", "Device:C", "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P5.00mm",
     {1: "VBAT_ADC", 2: "GND"}, (-22.0, -22.38), (0, -1))

# --- Kondansatörler ve STBY çekme direnci
part("C1", "470uF 6.3-10V (D6.3)", "Device:C_Polarized", "Capacitor_THT:CP_Radial_D6.3mm_P2.50mm",
     {1: "+5V", 2: "GND"}, (-10.75, 41.5), (-1, 0))
part("C3", "100uF 10V", "Device:C_Polarized", "Capacitor_THT:CP_Radial_D6.3mm_P2.50mm",
     {1: "+5V", 2: "GND"}, (36.0, -30.0), (0, -1))
part("R3", "10k", "Device:R", RAX, {1: "STBY", 2: "GND"}, (-1.27, 24.13), (1, 0))

# --- Köprü teli (üst yüzde düz tel): 5V'u ESP'nin 5V pinine, 3V3 hattının üstünden atlatır
part("W1", "kopru teli 12.7mm", CG % 2, "RosCar:Kopru_Teli_P12.70mm",
     {1: "+5V", 2: "+5V"}, (36.83, 8.5), (-1, 0))
# --- Köprü teli 2: TB modülünün solunda; motor ve 3V3 hatlarının üstünden GND (orta bölge -> ön-sol bölge)
part("W2", "kopru teli 12.7mm", CG % 2, "RosCar:Kopru_Teli_P12.70mm",
     {1: "GND", 2: "GND"}, (-15.0, 22.5), (0, 1))
# --- Köprü teli 4: TB güç sırasının GND pinini (motor dönüş akımı) ana GND'ye bağlar (KiCad dolgusuyla bulundu)
part("W4", "kopru teli 5.08mm", CG % 2, "RosCar:Kopru_Teli_P5.08mm",
     {1: "GND", 2: "GND"}, (12.25, 30.5), (0, 1))
# --- Köprü teli 3: 3V3'ü ESP'nin sol ucundan arka bölgeye (VL53L0X VIN), VBAT ve kamera hatlarının üstünden
part("W3", "kopru teli 20.32mm", CG % 2, "RosCar:Kopru_Teli_P20.32mm",
     {1: "+3V3", 2: "+3V3"}, (-31.0, -17.0), (1, 0))

# --- Güç hatlarının izinli koridorları (robot çerçevesi, dikdörtgen x0, x1, y0, y1).
#     Tek yüzde güç hatları planlanan yoldan gitsin diye; sinyaller serbest.
CORRIDOR = {
    "+5V": [(-20, 31, -47.5, -42.6),              # arka kenar: anahtar -> ToF / kamera
            (-19, -14, -45, -26),
            (28.5, 47.5, -42.5, -26),             # anahtar -> C3 -> sağ kenar
            (42, 47.5, -31, 22),                  # sağ kenar
            (35.5, 47.5, 7.0, 10.0),              # W1 dış ucu
            (22.5, 26.0, 7.0, 12.5),              # W1 iç ucu -> J1.21
            (31.5, 47.5, 18, 31), (27, 42, 29, 38), (19, 35, 36, 45), (-11, 25, 38.5, 47.6),  # sağ-ön pah + ön kenar
            (-11, -7, 36, 47.6), (-21, -8, 37, 47.6)],  # VM ve C1
    "+3V3": [(-28, -23, 12, 14.5), (-40, -23, 13, 23), (-37, -31.3, 18, 33),   # J1.1 -> sol kenar
             (-30, -26, 21, 23.5),                 # J2.2 alt
             (-37, -9.3, 28.5, 34.3), (-10.5, -5.4, 31.0, 34.6),   # ön-sol -> modül sol ucu -> VCC arka
             (-28, -22.5, 5.5, 12.3),             # J1.1 kanal tarafı (IMU koridorları aynalamadan SONRA eklenir)
             (26.0, 32.5, 4.0, 23.5),
             (-33.5, -28.9, -18.5, -8.0), (-33.5, -26.0, -8.0, 9.0), (-12.0, -7.0, -21.5, -15.5)],   # J1.1 kanal -> sol çıkış -> W3 -> VL53L0X VIN   # IMU -> kanal sağ çıkış -> J3.2
    # motor hatları: TB modülü altında STBY direncinin (Y=24) üstünden geçsin, uçlarda serbest
    **{n: [(-10.5, 10.5, 29.4, 37), (-47.5, -10.0, 10, 48), (10.0, 47.5, 10, 48)] for n in ("MA1", "MB1")},   # üst şerit
    **{n: [(-10.5, 10.5, 26.4, 37), (-47.5, -10.0, 10, 48), (10.0, 47.5, 10, 48)] for n in ("MA2", "MB2")},   # alt şerit
}
JUMPERS = ["W1", "W2", "W3", "W4"]

# --- Montaj delikleri (M3): arka 2 kasa direği; ön 2 delik hem kasa direği hem kamera tutucu vidası
HOLES = [("H1", (-40.0, -23.0)), ("H2", (40.0, -23.0)),          ("H5", (-19.0, 44.0)), ("H6", (19.0, 44.0))]

# --- Kart dış hattı (sekizgen: ön köşeler 30 mm pah -> kablo geçişi, arka köşeler 18 mm)
OUTLINE = [(-48, 18), (-18, 48), (18, 48), (48, 18), (48, -30), (30, -48), (-30, -48), (-48, -30)]

# --- Ağ sınıfları (mm): ad -> (yol genişliği, aralık)
NETCLASS = {"GUC": (1.5, 0.6), "MOTOR": (1.0, 0.6), "Default": (0.8, 0.6)}   # YÖNLENDİRME genişliği; sonra yol_genislet.py yolları sığdığı kadar 1,5 / 2,0 mm yapar (kullanıcı 2026-11-30)
NET_OF_CLASS = {"+5V": "GUC", "VIN_5V": "GUC", "GND": "GUC",
                "MA1": "MOTOR", "MA2": "MOTOR", "MB1": "MOTOR", "MB2": "MOTOR", "+3V3": "MOTOR"}


def kicad(xy):
    return (100.0 + xy[0], 100.0 - xy[1])


def nets():
    out = {}
    for p in P:
        for n, net in p["pins"].items():
            if net:
                out.setdefault(net, []).append((p["ref"], str(n)))
    return out


if __name__ == "__main__":
    for k, v in sorted(nets().items()):
        print(f"{k:10s} {len(v):2d}  {v}")


# =====================================================================================================
# AYNALAMA (2026-11-24): GrabCAD ESP32-S3-DevKitC-1 modeli gösterdi ki anten solda iken J1 ARKADA kalır
# (Espressif kılavuzu: anten yukarı -> J1 solda). Yukarıdaki yerleşim ön-arka aynalanır: Y -> -Y.
# Pin-ağ eşleşmeleri ve yönlendirme topolojisi aynen geçerli; TB6612 + motor soketleri arkaya,
# kamera / VL53L0X kabloları öne geçer. Montaj delikleri simetrik dört direk.
# =====================================================================================================
for _p in P:
    if _p["ref"] in ("U3A", "U3B"):
        continue          # IMU modülü aynalanamaz (ters yüz olur); aynı yönde kalır
    _p["a_xy"] = (_p["a_xy"][0], -_p["a_xy"][1])
    _p["d"] = (_p["d"][0], -_p["d"][1])
    if _p["body"]:
        _p["body"] = (_p["body"][0], -_p["body"][1])
CORRIDOR = {n: [(x0, x1, -y1, -y0) for x0, x1, y0, y1 in r] for n, r in CORRIDOR.items()}
OUTLINE = [(x, -y) for x, y in OUTLINE][::-1]
HOLES = [("H1", (-40.0, -23.0)), ("H2", (40.0, -23.0)), ("H3", (-40.0, 23.0)), ("H4", (40.0, 23.0))]
AYNA = -1     # uret_pcb yazı konumları için
# IMU (aynalanmadı) çevresinde 3V3, SON koordinatlarda: üstten 3V3 pinine, alttan-sağdan CS pinine,
# böylece iki sıra arasındaki bölge alttan GND'ye açık kalır (IMU GND pini cebe düşmesin).
CORRIDOR["+3V3"] += [(-28, -22.5, -12.3, 8.4),            # J1.1/1.2 kanal tarafı -> yukarı
                     (-28, 3.7, 6.4, 8.4), (1.6, 3.7, 4.0, 8.4), (1.6, 4.6, 4.0, 6.0),   # üst kol -> pin2 (3V3)
                     (-28, 8.2, -10.5, -9.8),              # alt kol (U3A pin7'nin altından)
                     (6.9, 8.2, -10.5, -4.2), (4.6, 8.2, -6.0, -4.2),   # -> pin6 (CS)
                     (6.9, 30.0, -6.3, -4.2),              # -> kanal sağ çıkışı (W1 pedinin üstünden)
                     (-9.5, 2.4, 19.4, 21.5)]              # J1.1 -> J7.2 -> J8.2 (yan ToF 3V3 satırı)
