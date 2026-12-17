"""PCB'nin üst ve alt bakırını PNG'ye çevirir. Kullanım: python pcb_resim.py <pcb> <çıktı öneki> [x0 y0 x1 y1 (mm)]"""
import subprocess, sys, os
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
pcb, on = sys.argv[1], sys.argv[2]
box = [float(v) for v in sys.argv[3:7]] if len(sys.argv) >= 7 else [117, 65, 180, 124]
import pypdfium2 as p
for yuz, katman, ayna in (("F", "F.Cu,F.SilkS,F.Fab,Edge.Cuts", []), ("B", "B.Cu,B.SilkS,B.Fab,Edge.Cuts", [])):
    pdf = f"{on}_{yuz}.pdf"
    subprocess.run([CLI, "pcb", "export", "pdf", "--mode-single", "-l", katman, "--sp", "--cdnp", "-o", pdf, pcb] + ayna, check=True, capture_output=True)
    d = p.PdfDocument(pdf); pg = d[0]; W, H = pg.get_size()
    sc = float(sys.argv[7]) if len(sys.argv) >= 8 else 6; im = pg.render(scale=sc).to_pil(); mm = 72 / 25.4 * sc
    im.crop((int(box[0]*mm), int(box[1]*mm), int(box[2]*mm), int(box[3]*mm))).save(f"{on}_{yuz}.png")
    d.close(); os.remove(pdf)
    print(f"{on}_{yuz}.png")
