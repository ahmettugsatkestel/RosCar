"""tasarim.py'den yolsuz roscar_v2.kicad_pcb üretir (KiCad python).

- Bakır yalnız B.Cu (tek yüz, elde üretim). Delikli pedler B.Cu + B.Mask'ta; F.Cu boş.
- 2.54 mm adımlı pedler Ø1.9 mm'ye büyütülür (toner aktarımında kopmasın), delik Ø1.0.
- Yerleşim: her parçanın 'a' pedi verilen noktaya, 'a'->'b' yönü verilen yöne oturur (0/90/180/270 denenir).
Kullanım: python.exe uret_pcb.py <çıkış.kicad_pcb>
"""
import sys, os, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew
import tasarim as T

FPDIR = r"C:\Program Files\KiCad\10.0\share\kicad\footprints"
OUT = sys.argv[1]
MM = lambda v: pcbnew.FromMM(float(v))
mm = pcbnew.ToMM

b = pcbnew.BOARD()
b.SetCopperLayerCount(2)

nets = {}
for name in sorted(T.nets()):
    ni = pcbnew.NETINFO_ITEM(b, name)
    b.Add(ni)
    nets[name] = ni


PROJLIB = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "RosCar.pretty")


def load(fpid):
    lib, name = fpid.split(":")
    d = PROJLIB if lib == "RosCar" else os.path.join(FPDIR, lib + ".pretty")
    fp = pcbnew.FootprintLoad(d, name)
    fp.SetFPIDAsString(fpid)
    return fp


def pad_xy(fp, num):
    for p in fp.Pads():
        if p.GetNumber() == num:
            q = p.GetPosition()
            return mm(q.x), mm(q.y)
    raise KeyError(num)


def body_dir(fp, a):
    """Gövdenin (avlu kutusu merkezi) a pedine göre yönü, KiCad ekseninde."""
    fp.BuildCourtyardCaches()
    bb = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
    cx, cy = mm(bb.Centre().x), mm(bb.Centre().y)
    ax, ay = pad_xy(fp, a)
    return cx - ax, cy - ay


def single_sided(fp, pitch_254=True):
    for p in fp.Pads():
        if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
            ls = pcbnew.LSET()
            ls.AddLayer(pcbnew.B_Cu)
            ls.AddLayer(pcbnew.B_Mask)
            p.SetLayerSet(ls)
            sz = p.GetSize(pcbnew.B_Cu)
            dr = p.GetDrillSize()
            if pitch_254 and mm(dr.x) <= 1.05 and max(mm(sz.x), mm(sz.y)) < 1.9:
                p.SetDrillSize(pcbnew.VECTOR2I(MM(1.0), MM(1.0)))
                p.SetSize(pcbnew.B_Cu, pcbnew.VECTOR2I(MM(1.9), MM(1.9)))
                if p.GetShape(pcbnew.B_Cu) not in (pcbnew.PAD_SHAPE_RECTANGLE,):
                    p.SetShape(pcbnew.B_Cu, pcbnew.PAD_SHAPE_CIRCLE)


for prt in T.P:
    fp = load(prt["fp"])
    fp.SetReference(prt["ref"])
    fp.SetValue(prt["value"])
    b.Add(fp)
    want = (prt["d"][0], -prt["d"][1])                 # robot -> KiCad yönü
    ok = None
    for ang in (0, 90, 180, 270):
        fp.SetOrientationDegrees(ang)
        fp.SetPosition(pcbnew.VECTOR2I(0, 0))
        ax, ay = pad_xy(fp, prt["a"])
        bx, by = pad_xy(fp, prt["b"])
        L = math.hypot(bx - ax, by - ay)
        if abs((bx - ax) / L - want[0]) < 1e-3 and abs((by - ay) / L - want[1]) < 1e-3:
            ok = ang
            break
    assert ok is not None, prt["ref"]
    if prt["body"]:
        dx, dy = body_dir(fp, prt["a"])
        bw = (prt["body"][0], -prt["body"][1])
        if dx * bw[0] + dy * bw[1] <= 0:
            print("UYARI gövde yönü istenenin tersi:", prt["ref"], (dx, dy))
    tx, ty = T.kicad(prt["a_xy"])
    ax, ay = pad_xy(fp, prt["a"])
    fp.SetPosition(pcbnew.VECTOR2I(MM(tx - ax), MM(ty - ay)))
    pitch = "P2.00mm" not in prt["fp"] and "P5.00mm" not in prt["fp"] and "P3.50" not in prt["fp"]
    single_sided(fp, pitch)
    # Dremel için delik çapları: 0.8 / 1.0 / 1.3 mm
    for p in fp.Pads():
        if p.GetAttribute() != pcbnew.PAD_ATTRIB_PTH:
            continue
        d = mm(p.GetDrillSize().x)
        nd = 0.8 if d < 0.9 else (1.0 if d <= 1.1 else 1.3)
        p.SetDrillSize(pcbnew.VECTOR2I(MM(nd), MM(nd)))
    for p in fp.Pads():
        net = prt["pins"].get(int(p.GetNumber())) if p.GetNumber().isdigit() else None
        if net:
            p.SetNet(nets[net])
    # serigrafi: değer görünür, referans görünür
    fp.Value().SetVisible(True)

for ref, xy in T.HOLES:
    fp = load("MountingHole:MountingHole_3.2mm_M3")
    fp.SetReference(ref)
    fp.SetValue("M3")
    pass  # fp.SetBoardOnly(True)
    b.Add(fp)
    x, y = T.kicad(xy)
    fp.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))

# dış hat
pts = [T.kicad(p) for p in T.OUTLINE]
for i in range(len(pts)):
    s = pcbnew.PCB_SHAPE(b)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetLayer(pcbnew.Edge_Cuts)
    s.SetWidth(MM(0.1))
    s.SetStart(pcbnew.VECTOR2I(MM(pts[i][0]), MM(pts[i][1])))
    s.SetEnd(pcbnew.VECTOR2I(MM(pts[(i + 1) % len(pts)][0]), MM(pts[(i + 1) % len(pts)][1])))
    b.Add(s)

# yazılar (bakır tarafında okunur olsun diye B.Cu metni aynalı)
def text(t, xy, layer, size=1.5, mirror=False):
    tx = pcbnew.PCB_TEXT(b)
    tx.SetText(t)
    xy = (xy[0], xy[1] * getattr(T, "AYNA", 1))
    x, y = T.kicad(xy)
    tx.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
    tx.SetLayer(layer)
    tx.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size)))
    tx.SetTextThickness(MM(size * 0.18))
    tx.SetMirrored(mirror)
    b.Add(tx)

text("RosCar v2", (20, 44.0), pcbnew.F_SilkS, 2.0)
text("ON (ileri)", (0, -46.0), pcbnew.F_SilkS, 1.5)
text("USB >", (35, 4), pcbnew.F_SilkS, 1.5)
text("< ANTEN", (-36, 4), pcbnew.F_SilkS, 1.2)
text("IMU = teker ekseni merkezi", (-30, -7.5), pcbnew.F_SilkS, 1.0)
# kablolu soketlerin pin adları (üst yüz)
for t_, xy_ in (("XSH", (3.0, -17.92)), ("3V3", (3.0, -20.46)), ("SCL", (3.0, -23.0)), ("SDA", (3.0, -25.54)),
                ("GND", (3.0, -28.08)),
                ("ON", (-10.0, -31.0)), ("SOL", (-5.2, -31.0)), ("SAG", (-0.1, -31.0)),
                ("RX", (-12.6, -22.54)), ("TX", (-12.6, -20.0)), ("GND", (-12.4, -25.08)), ("5V", (-12.6, -27.62))):
    tx_ = pcbnew.PCB_TEXT(b); tx_.SetText(t_); x_, y_ = T.kicad((xy_[0], xy_[1] * getattr(T, "AYNA", 1)))
    tx_.SetPosition(pcbnew.VECTOR2I(MM(x_ + len(t_) * 0.45), MM(y_)))
    tx_.SetLayer(pcbnew.F_SilkS); tx_.SetTextSize(pcbnew.VECTOR2I(MM(0.9), MM(0.9))); tx_.SetTextThickness(MM(0.15)); b.Add(tx_)
text("VL53L0X x3", (-3.8, -33.0), pcbnew.F_SilkS, 0.9)
text("KAMERA", (-21.5, -32.5), pcbnew.F_SilkS, 0.9)

b.Save(OUT)
print("yazildi", OUT, "parca", len(list(b.GetFootprints())))
for fp in sorted(b.GetFootprints(), key=lambda f: f.GetReference()):
    p = fp.GetPosition()
    print(f"{fp.GetReference():4s} rot {fp.GetOrientationDegrees():6.1f}  ({mm(p.x):7.2f},{mm(p.y):7.2f})")
