"""Elde üretim çıktıları (KiCad python ile çalıştır):  python.exe cikti.py <pcb>

uretim/
  toner_alt_bakir_1-1.pdf : B.Cu + kenar, 1:1, siyah-beyaz, ped ortasında küçük delik işareti (Dremel ucu kaymasın).
                            AYNALANMAZ: kağıdın toner yüzü bakıra kapanınca görüntü doğru yöne döner.
  ust_yerlesim.pdf        : üst yüz parça yerleşimi (referans; takarken bakmak için)
  delik_listesi.txt       : çapa göre delik sayısı + köprü telleri
  render_ust.png / render_alt.png
"""
import sys, os, subprocess, collections
import pcbnew

PCB = os.path.abspath(sys.argv[1])
OUT = os.path.join(os.path.dirname(PCB), "uretim")
os.makedirs(OUT, exist_ok=True)
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"


def run(*a):
    r = subprocess.run([CLI, *a], capture_output=True, text=True, errors="replace")
    if r.returncode:
        print(r.stdout, r.stderr)
        raise SystemExit("kicad-cli hata")


run("pcb", "export", "pdf", "--mode-single", "-l", "B.Cu,Edge.Cuts", "--black-and-white",
    "--drill-shape-opt", "1", "--erd", "--ev", "--check-zones",
    "-o", os.path.join(OUT, "toner_alt_bakir_1-1.pdf"), PCB)
run("pcb", "export", "pdf", "--mode-single", "-l", "F.Silkscreen,F.Fab,Edge.Cuts", "--sp",
    "-o", os.path.join(OUT, "ust_yerlesim.pdf"), PCB)
run("pcb", "render", "--side", "top", "--width", "1600", "--height", "1400", "-o", os.path.join(OUT, "render_ust.png"), PCB)
run("pcb", "render", "--side", "bottom", "--width", "1600", "--height", "1400", "-o", os.path.join(OUT, "render_alt.png"), PCB)

b = pcbnew.LoadBoard(PCB)
cnt = collections.Counter()
for fp in b.GetFootprints():
    for p in fp.Pads():
        d = round(pcbnew.ToMM(p.GetDrillSize().x), 2)
        if d > 0:
            cnt[d] += 1
lines = ["RosCar v2 - delik listesi (Dremel)", ""]
for d in sorted(cnt):
    lines.append(f"  O{d:.1f} mm : {cnt[d]} adet")
lines.append(f"  toplam   : {sum(cnt.values())}")
lines += ["", "Kopru telleri (ust yuzde duz tel, alt yuzde lehim):"]
for fp in sorted(b.GetFootprints(), key=lambda f: f.GetReference()):
    if fp.GetReference().startswith("W"):
        ps = list(fp.Pads())
        a, c = ps[0].GetPosition(), ps[1].GetPosition()
        L = pcbnew.ToMM((a - c).EuclideanNorm())
        lines.append(f"  {fp.GetReference():4s} {ps[0].GetNetname():8s} {L:5.1f} mm")
open(os.path.join(OUT, "delik_listesi.txt"), "w", encoding="utf-8").write("\n".join(lines) + "\n")
print("\n".join(lines))
print("cikti:", OUT)
