"""Yönlendirilmiş kartta her yolu SIĞDIĞI KADAR genişletir (KiCad python).

Kullanıcı (2026-11-30): kart toner + kimyasal ile elde yapılacak, ince yol çıkmıyor → yollar >= 1,5 mm.
1,5 mm ile baştan yönlendirme 2,54 mm adımlı pin sıralarından çıkamadı (komşu ped kenarı 1,59 mm).
Bu yüzden çalışan yol düzeni korunur; her yol 0,8 mm'lik parçalara bölünür ve her parça
diğer ağlara >= ARALIK kalacak en geniş değere çıkarılır. Pin diplerinde kendiliğinden daralır.

  1. geçiş: bütün yollar en çok 1,5 mm
  2. geçiş: güç yolları (+5V, VIN_5V, +3V3) en çok 2,0 mm
Sonra aynı genişlikte ardışık parçalar birleştirilir. Hiçbir parça ilk genişliğinin altına inmez
(ilk hal DRC'den geçmişti, o yüzden hep geçerli bir geri dönüş var).

Kullanım: python.exe yol_genislet.py <pcb> [aralik_mm=0.6]
"""
import sys, math, collections
import pcbnew

PCB = sys.argv[1]
ARALIK = float(sys.argv[2]) if len(sys.argv) > 2 else 0.6
KENAR = 0.6
PARCA = 0.8
ADAY = [1.5, 1.4, 1.3, 1.2, 1.1, 1.0, 0.9, 0.8]
GUC = {"+5V", "VIN_5V", "+3V3"}
ADAY_GUC = [2.0, 1.9, 1.8, 1.7, 1.6]
MM = lambda v: pcbnew.FromMM(float(v))
mm = pcbnew.ToMM
L = pcbnew.B_Cu

b = pcbnew.LoadBoard(PCB)
CLR = MM(ARALIK + 0.02)

# engeller: pedler (bakır), bakırsız delikler, kart kenarı
pads = []
for p in b.GetPads():
    if p.IsOnLayer(L):
        pads.append((p.GetNetname(), p.GetEffectiveShape(L), p.GetBoundingBox()))
    if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
        pads.append(("__delik__", p.GetEffectiveHoleShape(), p.GetBoundingBox()))
edges = [s.GetEffectiveShape() for s in b.GetDrawings() if s.GetLayer() == pcbnew.Edge_Cuts]

# yolları parçala
old = [t for t in b.GetTracks() if t.GetClass() == "PCB_TRACK"]
pieces = []        # [net, x1, y1, x2, y2, w, w0, seg_id]
for sid, t in enumerate(old):
    s, e = t.GetStart(), t.GetEnd()
    n = max(1, math.ceil(mm(t.GetLength()) / PARCA))
    for k in range(n):
        a = (s.x + (e.x - s.x) * k / n, s.y + (e.y - s.y) * k / n)
        c = (s.x + (e.x - s.x) * (k + 1) / n, s.y + (e.y - s.y) * (k + 1) / n)
        pieces.append([t.GetNetname(), int(a[0]), int(a[1]), int(c[0]), int(c[1]), t.GetWidth(), t.GetWidth(), sid])
for t in old:
    b.Remove(t)


def seg_shape(x1, y1, x2, y2, w):
    return pcbnew.SHAPE_SEGMENT(pcbnew.VECTOR2I(x1, y1), pcbnew.VECTOR2I(x2, y2), w)


def bbox_near(p, q, pad):
    x1, y1, x2, y2 = p
    return not (max(x1, x2) + pad < q.GetLeft() or min(x1, x2) - pad > q.GetRight() or
                max(y1, y2) + pad < q.GetTop() or min(y1, y2) - pad > q.GetBottom())


# hızlı arama için parçaları ızgaraya koy
CELL = MM(3)
grid = collections.defaultdict(list)
for i, pc in enumerate(pieces):
    for gx in range(min(pc[1], pc[3]) // CELL - 1, max(pc[1], pc[3]) // CELL + 2):
        for gy in range(min(pc[2], pc[4]) // CELL - 1, max(pc[2], pc[4]) // CELL + 2):
            grid[(gx, gy)].append(i)


def fits(i, w):
    net, x1, y1, x2, y2 = pieces[i][:5]
    sh = seg_shape(x1, y1, x2, y2, w)
    reach = w // 2 + CLR + MM(1.3)
    for pn, ps, pb in pads:
        if pn != net and bbox_near((x1, y1, x2, y2), pb, reach) and sh.Collide(ps, CLR):
            return False
    for es in edges:
        if sh.Collide(es, MM(KENAR)):
            return False
    seen = set()
    for gx in range(min(x1, x2) // CELL - 1, max(x1, x2) // CELL + 2):
        for gy in range(min(y1, y2) // CELL - 1, max(y1, y2) // CELL + 2):
            for j in grid.get((gx, gy), ()):
                if j in seen or pieces[j][0] == net:
                    continue
                seen.add(j)
                o = pieces[j]
                if sh.Collide(seg_shape(o[1], o[2], o[3], o[4], o[5]), CLR):
                    return False
    return True


def gecis(adaylar, sec):
    for i, pc in enumerate(pieces):
        if not sec(pc[0]):
            continue
        for w in adaylar:
            w = MM(w)
            if w <= pc[5]:
                break
            if fits(i, w):
                pc[5] = w
                break


gecis(ADAY, lambda n: n in GUC)          # önce güç (ana yollar yerini alsın)
gecis(ADAY, lambda n: n not in GUC)
gecis(ADAY_GUC, lambda n: n in GUC)

# aynı segmentten gelen, aynı genişlikteki ardışık parçaları birleştir
netinfo = {}
out = []
for pc in pieces:
    if out and out[-1][7] == pc[7] and out[-1][5] == pc[5]:
        out[-1][3], out[-1][4] = pc[3], pc[4]
    else:
        out.append(list(pc))
for net, x1, y1, x2, y2, w, w0, sid in out:
    t = pcbnew.PCB_TRACK(b)
    t.SetStart(pcbnew.VECTOR2I(x1, y1)); t.SetEnd(pcbnew.VECTOR2I(x2, y2))
    t.SetWidth(w); t.SetLayer(L)
    if net not in netinfo:
        netinfo[net] = b.FindNet(net)
    t.SetNet(netinfo[net])
    b.Add(t)

pcbnew.ZONE_FILLER(b).Fill(b.Zones())
b.Save(PCB)

# özet: uzunluk / genişlik
uz = collections.defaultdict(float)
dar = collections.defaultdict(float)
for net, x1, y1, x2, y2, w, w0, sid in out:
    l = mm(math.hypot(x2 - x1, y2 - y1))
    uz[round(mm(w), 2)] += l
    if mm(w) < 1.5 - 1e-6:
        dar[net] += l
top = sum(uz.values())
print(f"parca {len(pieces)} -> segment {len(out)}, toplam {top:.0f} mm")
for w in sorted(uz):
    print(f"  {w:4.2f} mm : {uz[w]:6.1f} mm  ({100 * uz[w] / top:4.1f} %)")
print("1,5 mm altinda kalan (ag: mm):", {k: round(v, 1) for k, v in sorted(dar.items(), key=lambda x: -x[1])})
