"""İki GND pedi arasına düz kısa yol ekler ve dolguyu yeniden doldurur (KiCad python).
Kullanım: python.exe gnd_kisa_yol.py <pcb> <REF.PED> <REF.PED> [genislik_mm=1.2]
(2026-11-30: dolgu aralığı 0,7 mm'ye çıkınca U2B.8 – W4.2 arası dolgu kopuyordu.)
"""
import sys
import pcbnew
PCB, A, B = sys.argv[1:4]
W = float(sys.argv[4]) if len(sys.argv) > 4 else 1.2
b = pcbnew.LoadBoard(PCB)
def ped(s):
    r, n = s.split(".")
    for p in b.FindFootprintByReference(r).Pads():
        if p.GetNumber() == n:
            return p
pa, pb = ped(A), ped(B)
assert pa.GetNetname() == pb.GetNetname()
t = pcbnew.PCB_TRACK(b)
t.SetStart(pa.GetPosition()); t.SetEnd(pb.GetPosition())
t.SetWidth(pcbnew.FromMM(W)); t.SetLayer(pcbnew.B_Cu); t.SetNet(pa.GetNet())
b.Add(t)
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
b.Save(PCB)
print("eklendi", A, "->", B, pa.GetNetname(), W, "mm")
