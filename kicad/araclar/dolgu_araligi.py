"""GND dolgusunun yollardan / pedlerden uzaklığını değiştirip dolguyu yeniden doldurur (KiCad python).

Kimyasal (toner + perklorür) için yol–dolgu arası dar boşluklar en çok köprü yapan yerdir;
yönlendirmeden sonra dolgu aralığı büyütülür. Ardından DRC ile GND adası / kopukluk kontrol edilmeli.
Kullanım: python.exe dolgu_araligi.py <pcb> <aralik_mm> [en_ince_dolgu_mm] [isil_kol_mm]
"""
import sys
import pcbnew

PCB, CLR = sys.argv[1], float(sys.argv[2])
MINW = float(sys.argv[3]) if len(sys.argv) > 3 else 0.8
KOL = float(sys.argv[4]) if len(sys.argv) > 4 else 1.2
b = pcbnew.LoadBoard(PCB)
MM = lambda v: pcbnew.FromMM(float(v))
for z in b.Zones():
    if z.GetNetname() == "GND":
        z.SetLocalClearance(MM(CLR))
        z.SetThermalReliefGap(MM(CLR))
        z.SetMinThickness(MM(MINW))
        z.SetThermalReliefSpokeWidth(MM(KOL))
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
b.Save(PCB)
print("dolgu araligi", CLR, "en ince", MINW, "kol", KOL, "->", PCB)
