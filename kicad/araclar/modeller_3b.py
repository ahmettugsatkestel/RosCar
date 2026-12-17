"""Kullanıcının GrabCAD modüllerini KiCad 3B görünümüne bağlar (KiCad python):  python.exe modeller_3b.py <pcb>

Modüller soketlere takılı halde gösterilir: dişi soket 8,5 mm + erkek pin plastiği ~2,5 mm.
Model, ayak izinin 1. pinine göre konur; ayak izi 90° döndüğü için ofset ters döndürülerek verilir
(son konum = R(ayak izi) * (model + ofset)). Değerler SolidWorks montajıyla aynı (cad/sw/RosCar_v2_MONTAJ).

- U1A (DevKitC J1 soketi): ESP32-S3-WROOM-1.STEP = tüm DevKitC-1 kartı. Modelde J1 pin 1 (-3.7, 17.355),
  kart altı z = -1.01. Kartta: pin 1 -> U1A.1, kart altı PCB üstünden 11,0 mm yukarıda.
- U2A (TB6612 kontrol soketi): Untitled.step (GrabCAD TB6612FNG Breakout). Sıralar model X = ±8,73,
  pin plastiği altı z = -4,1. Kartta modül merkezi (0, -26,67), sıralar X yönünde (model 90° döner).
  ⚠ Bu modelde pin adları yazılı değil; sıra yönü (VM tarafı) kullanıcının modülüne göre değil.
"""
import sys, os
import pcbnew

PCB = sys.argv[1]
b = pcbnew.LoadBoard(PCB)
GC = "${KIPRJMOD}/../cad/grabcad/"
MODELS = {
    # ref: (dosya, ofset (x, y, z) mm, dönüş (x, y, z) derece)  — ayak izinin kendi ekseninde (KiCad 3B: +Y yukarı)
    "U1A": (GC + "esp32_s3_devkit/ESP32-S3-WROOM-1.STEP", (3.7, -17.355, 12.01), (0, 0, 0)),
    "U2A": (GC + "tb6612fng/Untitled.step", (-8.89, -8.89, 12.6), (0, 0, 0)),   # 90° dönüşü ayak izi veriyor
}

for fp in b.GetFootprints():
    ref = fp.GetReference()
    if ref not in MODELS:
        continue
    fn, off, rot = MODELS[ref]
    # aynı dosya daha önce eklendiyse kaldır (betik tekrar çalışabilsin)
    keep = [m for m in fp.Models() if "grabcad" not in m.m_Filename]
    fp.Models().clear()
    for m in keep:
        fp.Models().push_back(m)
    m = pcbnew.FP_3DMODEL()
    m.m_Filename = fn
    m.m_Offset = pcbnew.VECTOR3D(*off)
    m.m_Rotation = pcbnew.VECTOR3D(*rot)
    m.m_Scale = pcbnew.VECTOR3D(1, 1, 1)
    m.m_Show = True
    fp.Add3DModel(m)
    print(ref, fp.GetOrientationDegrees(), "->", fn, off, rot)

b.Save(PCB)
print("kaydedildi", PCB)
