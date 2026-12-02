"""Tek yüz (B.Cu) ızgara yol bulucu + köprü teli (elde üretim kartı için).

KiCad python ile:  python.exe yonlendir.py <giris.kicad_pcb> <cikis.kicad_pcb> [deneme_sayisi]
- Izgara 0.25 mm, 8 yön, dönüş cezası (düzgün 45° yollar).
- Yol genişliği ağ sınıfından (tasarim.NETCLASS), aralık 0.5 mm, kenara 0.6 mm.
- Bir ağ tek yüzde geçemiyorsa yatay/dikey KÖPRÜ TELİ (W1, W2 ...) atlaması kullanır:
  boy 5.08..20.32 mm (2.54 katı), pedler Ø1.8 / delik Ø0.8; tel üst yüzde.
- Birkaç sıra dener, en az köprü + en kısa toplam uzunluğu seçer.
- Sonunda GND dolgusu (B.Cu) eklenir.
"""
import sys, os, math, heapq, random, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import pcbnew
import tasarim as T

MM = lambda v: pcbnew.FromMM(float(v))
mm = pcbnew.ToMM
IN, OUTP = sys.argv[1], sys.argv[2]
TRIES = int(sys.argv[3]) if len(sys.argv) > 3 else 6
G = 0.25
CLR = 0.6
EDGE = 0.6
# Kimyasal üretim (kullanıcı 2026-11-30): yollar için YOL_HEDEF genişliğinde yer ayır, yalnız
# kendi pedlerinin NECK_R yakınında (2,54 mm pin sıralarından çıkış) dar geçmeye izin ver.
# Çizilen yol ağ sınıfı genişliğindedir; sonra yol_genislet.py sığdığı kadar genişletir.
YOL_HEDEF = float(os.environ.get("YOL_HEDEF", "0"))
NECK_R = float(os.environ.get("NECK_R", "2.0"))
JP_D, JP_H = 1.8, 0.8
JUMPS_MM = [5.08, 7.62, 10.16, 12.7, 15.24, 17.78, 20.32]
JPEN = 25.0 / G           # köprünün ek maliyeti (25 mm yol kadar)
TURN = {0: 0.0, 1: 0.35, 2: 1.2, 3: 6.0, 4: 50.0}

xs = [T.kicad(p)[0] for p in T.OUTLINE]
ys = [T.kicad(p)[1] for p in T.OUTLINE]
X0, Y0 = min(xs) - 1, min(ys) - 1
NX = int((max(xs) + 1 - X0) / G) + 1
NY = int((max(ys) + 1 - Y0) / G) + 1
GX = X0 + np.arange(NX) * G
GY = Y0 + np.arange(NY) * G
CX, CY = np.meshgrid(GX, GY, indexing="ij")          # [i, j] -> x, y

# kart içi (dışbükey çokgen, saat yönü KiCad ekseninde)
poly = [T.kicad(p) for p in T.OUTLINE]
inside = np.ones((NX, NY), bool)
sgn = None
for k in range(len(poly)):
    (x1, y1), (x2, y2) = poly[k], poly[(k + 1) % len(poly)]
    cr = (x2 - x1) * (CY - y1) - (y2 - y1) * (CX - x1)
    if sgn is None:
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        sgn = np.sign((x2 - x1) * (my - y1) - (y2 - y1) * (mx - x1))
    inside &= (cr * sgn) > 0
# kenar mesafesi (her kenara uzaklık)
edist = np.full((NX, NY), 1e9)
for k in range(len(poly)):
    (x1, y1), (x2, y2) = poly[k], poly[(k + 1) % len(poly)]
    dx, dy = x2 - x1, y2 - y1
    L2 = dx * dx + dy * dy
    t = np.clip(((CX - x1) * dx + (CY - y1) * dy) / L2, 0, 1)
    d = np.hypot(CX - (x1 + t * dx), CY - (y1 + t * dy))
    edist = np.minimum(edist, d)
edist[~inside] = 0


def disk(r):
    n = int(math.ceil(r / G))
    return [(a, c) for a in range(-n, n + 1) for c in range(-n, n + 1) if (a * a + c * c) * G * G <= r * r + 1e-9]


def dilate(m, r):
    out = m.copy()
    for a, c in disk(r):
        if a == 0 and c == 0:
            continue
        sa = slice(max(a, 0), NX + min(a, 0)); da = slice(max(-a, 0), NX + min(-a, 0))
        sc = slice(max(c, 0), NY + min(c, 0)); dc = slice(max(-c, 0), NY + min(-c, 0))
        out[da, dc] |= m[sa, sc]
    return out


def seg_mask(x1, y1, x2, y2, r):
    dx, dy = x2 - x1, y2 - y1
    L2 = dx * dx + dy * dy
    i0 = max(int((min(x1, x2) - r - X0) / G) - 1, 0); i1 = min(int((max(x1, x2) + r - X0) / G) + 2, NX)
    j0 = max(int((min(y1, y2) - r - Y0) / G) - 1, 0); j1 = min(int((max(y1, y2) + r - Y0) / G) + 2, NY)
    px, py = CX[i0:i1, j0:j1], CY[i0:i1, j0:j1]
    t = np.clip(((px - x1) * dx + (py - y1) * dy) / L2, 0, 1) if L2 > 0 else 0
    d = np.hypot(px - (x1 + t * dx), py - (y1 + t * dy))
    return (i0, i1, j0, j1), d <= r


def rect_mask(cx, cy, w, h):
    i0 = max(int((cx - w / 2 - X0) / G) - 1, 0); i1 = min(int((cx + w / 2 - X0) / G) + 2, NX)
    j0 = max(int((cy - h / 2 - Y0) / G) - 1, 0); j1 = min(int((cy + h / 2 - Y0) / G) + 2, NY)
    px, py = CX[i0:i1, j0:j1], CY[i0:i1, j0:j1]
    return (i0, i1, j0, j1), (abs(px - cx) <= w / 2) & (abs(py - cy) <= h / 2)


def pad_shape_mask(p):
    q = p.GetPosition(); cx, cy = mm(q.x), mm(q.y)
    sz = p.GetSize(pcbnew.B_Cu); w, h = mm(sz.x), mm(sz.y)
    ang = round(p.GetOrientationDegrees()) % 180
    if ang == 90:
        w, h = h, w
    sh = p.GetShape(pcbnew.B_Cu)
    if sh == pcbnew.PAD_SHAPE_CIRCLE:
        return seg_mask(cx, cy, cx, cy, w / 2)
    if sh == pcbnew.PAD_SHAPE_OVAL:
        if w >= h:
            return seg_mask(cx - (w - h) / 2, cy, cx + (w - h) / 2, cy, h / 2)
        return seg_mask(cx, cy - (h - w) / 2, cx, cy + (h - w) / 2, w / 2)
    return rect_mask(cx, cy, w, h)


def stamp(grid, win_mask, val):
    (i0, i1, j0, j1), m = win_mask
    sub = grid[i0:i1, j0:j1]
    sub[m] = val


DIRS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]
SQ2 = math.sqrt(2)


def hw_of(net):
    return T.NETCLASS[T.NET_OF_CLASS.get(net, "Default")][0] / 2


class Router:
    def __init__(self, b, order, rot=0):
        self.b = b
        self.order = order
        self.netid = {n: k for k, n in enumerate(sorted(T.nets()))}
        self.own = np.full((NX, NY), -1, np.int32)
        self.own[~inside] = -2
        self.pads = {}                       # net -> [(ref.pad, center, mask window)]
        for fp in b.GetFootprints():
            for p in fp.Pads():
                if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                    q = p.GetPosition()
                    stamp(self.own, seg_mask(mm(q.x), mm(q.y), mm(q.x), mm(q.y), mm(p.GetDrillSize().x) / 2 + 0.3), -2)
                    continue
                if not p.IsOnLayer(pcbnew.B_Cu):
                    continue
                net = p.GetNetname()
                wm = pad_shape_mask(p)
                q = p.GetPosition()
                if net in self.netid:
                    stamp(self.own, wm, self.netid[net])
                    self.pads.setdefault(net, []).append((fp.GetReference() + "." + p.GetNumber(), (mm(q.x), mm(q.y)), wm))
                else:
                    stamp(self.own, wm, 10000)   # bağlantısız ped: herkese engel
        self.top = np.zeros((NX, NY), bool)  # üst yüz parça gövdeleri (köprü teli geçemez)
        for fp in b.GetFootprints():
            if fp.GetReference().startswith("H"):
                continue
            fp.BuildCourtyardCaches()
            bb = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
            if bb.GetWidth() <= 0:
                continue
            x0_, y0_ = mm(bb.GetX()), mm(bb.GetY())
            stamp(self.top, rect_mask(x0_ + mm(bb.GetWidth()) / 2, y0_ + mm(bb.GetHeight()) / 2,
                                      mm(bb.GetWidth()), mm(bb.GetHeight())), True)
        self.top = dilate(self.top, 1.0)       # köprü pedi gövdeye en az ~1 mm uzak
        self.virt = np.zeros((NX, NY), bool)
        self.virtn = {}
        for ref in getattr(T, "JUMPERS", []):
            fp = b.FindFootprintByReference(ref)
            ps = [(mm(p.GetPosition().x), mm(p.GetPosition().y), p.GetNetname()) for p in fp.Pads()]
            (x1, y1, n1), (x2, y2, n2) = ps[0], ps[1]
            vm = seg_mask(x1, y1, x2, y2, 0.3)
            stamp(self.virt, vm, True)
            stamp(self.virtn.setdefault(n1, np.zeros((NX, NY), bool)), vm, True)
        self.jump_ok = True
        # deterministik sıra (dosyadaki parça sırasından bağımsız); denemeye göre kök ped döndürülür
        sira = {p["ref"]: i for i, p in enumerate(T.P)}
        for net in self.pads:
            ps = sorted(self.pads[net], key=lambda t: (sira.get(t[0].split(".")[0], 999), t[0]), reverse=bool(rot % 2))
            self.pads[net] = ps
        self.tracks = []                    # (net, x1, y1, x2, y2, w)
        self.dar = []                       # geniş yer bulamayıp dar geçen bağlantılar
        self.hedef = 0.0                    # ilk yönlendirmede geniş yer ayırma yok
        self.izin_dar = True
        self.jumpers = []                   # (net, (x1,y1), (x2,y2))
        self.failed = []

    def cell(self, x, y):
        return int(round((x - X0) / G)), int(round((y - Y0) / G))

    def route_net(self, net):
        nid = self.netid[net]
        hw = hw_of(net)
        other = ((self.own >= 0) & (self.own != nid)) | (self.own == -2)
        blk = dilate(other, hw + CLR + (0.28 if hw >= 0.7 else 0.18)) | (edist < hw + EDGE)
        blk_dar = blk
        hw_r = max(hw, self.hedef / 2)
        if hw_r > hw:
            near = np.zeros((NX, NY), bool)
            for _n, (cx, cy), _w in self.pads[net]:
                stamp(near, seg_mask(cx, cy, cx, cy, NECK_R), True)
            wide = dilate(other, hw_r + CLR + 0.28) | (edist < hw_r + EDGE)
            blk = np.where(near, blk, wide)
        self.hw_r = hw_r
        blkj = dilate(other, JP_D / 2 + CLR + 0.18) | (edist < JP_D / 2 + EDGE)
        if net in getattr(T, "CORRIDOR", {}):
            ok = np.zeros((NX, NY), bool)
            for x0, x1, y0, y1 in T.CORRIDOR[net]:
                ok |= (CX >= 100 + x0) & (CX <= 100 + x1) & (CY >= 100 - y1) & (CY <= 100 - y0)
            blk = blk | ~ok
            blkj = blkj | ~ok
            blk_dar = blk_dar | ~ok
        pads = self.pads[net]
        vn = self.virtn.setdefault(net, np.zeros((NX, NY), bool))
        cu = (self.own == nid) | vn
        lab, _ = components(cu)
        p0 = self.cell(*pads[0][1])
        tree = (lab == lab[p0]) if lab[p0] >= 0 else np.zeros((NX, NY), bool)
        stamp(tree, pads[0][2], True)
        todo = list(range(1, len(pads)))
        while todo:
            # ağaca en yakın pedi seç
            tc = np.argwhere(tree)
            def dist(k):
                cx, cy = pads[k][1]
                ci, cj = self.cell(cx, cy)
                return np.min(np.abs(tc[:, 0] - ci) + np.abs(tc[:, 1] - cj))
            todo.sort(key=dist)
            k = todo.pop(0)
            tgt = np.zeros((NX, NY), bool)
            stamp(tgt, pads[k][2], True)
            tgt &= (self.own == nid)
            if (tree & tgt).any():          # zaten bağlı (aynı bakır)
                tree |= tgt
                continue
            self.hw_r = hw_r
            src_ = tree & (self.own == nid)
            if hw_r > hw and not self.jump_ok and not ulasir(src_, tgt, ~blk):
                path = None                      # geniş yerden ulaşılamıyor: aramayı hiç yapma
            else:
                path = self.astar(src_, tgt, blk, blkj, pads[k][1])
            if path is None and hw_r > hw and self.izin_dar:
                # geniş yer yok: bu bağlantı dar geçsin (yalnız kendi genişliğiyle yer ayırır)
                path = self.astar(tree & (self.own == nid), tgt, blk_dar, blkj, pads[k][1])
                self.hw_r = hw
                if path is not None:
                    self.dar.append((net, pads[k][0]))
            if path is None:
                self.failed.append((net, pads[k][0]))
                continue
            self.commit(net, nid, hw, path, tree)
            tree |= tgt

    def astar(self, src, tgt, blk, blkj, tpos):
        ti, tj = self.cell(*tpos)
        si = np.argwhere(src)
        free = ~blk
        tg = tgt
        H = lambda i, j: max(abs(i - ti), abs(j - tj)) + (SQ2 - 1) * min(abs(i - ti), abs(j - tj))
        openq = []
        best = {}
        par = {}
        for i, j in si:
            i, j = int(i), int(j)
            if not (free[i, j] or src[i, j]):
                continue
            st = (i, j, 8)
            best[st] = 0.0
            heapq.heappush(openq, (H(i, j), 0.0, st))
            par[st] = None
        jl = [int(round(L / G)) for L in JUMPS_MM]
        pops = 0
        while openq:
            f, g, st = heapq.heappop(openq)
            if best.get(st, 1e18) < g - 1e-9:
                continue
            i, j, d = st
            pops += 1
            if pops > 600000:
                return None
            if tg[i, j]:
                out = []
                while st is not None:
                    out.append(st)
                    st = par[st]
                return out[::-1]
            for nd, (di, dj) in enumerate(DIRS):
                ni, nj = i + di, j + dj
                if ni < 0 or nj < 0 or ni >= NX or nj >= NY:
                    continue
                if not (free[ni, nj] or tg[ni, nj]):
                    continue
                if di and dj and not (free[i + di, j] or free[i, j + dj] or tg[ni, nj]):
                    continue
                c = SQ2 if (di and dj) else 1.0
                if d < 8:
                    t = min((nd - d) % 8, (d - nd) % 8)
                    c += TURN[t]
                ng = g + c
                ns = (ni, nj, nd)
                if ng < best.get(ns, 1e18) - 1e-9:
                    best[ns] = ng
                    par[ns] = st
                    heapq.heappush(openq, (ng + H(ni, nj), ng, ns))
            # köprü teli: yalnız yatay/dikey, iki ucu da ped koyulabilir olmalı
            if self.jump_ok and not blkj[i, j] and not self.top[i, j]:
                for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    for L in jl:
                        ni, nj = i + di * L, j + dj * L
                        if ni < 0 or nj < 0 or ni >= NX or nj >= NY or blkj[ni, nj]:
                            continue
                        if di:
                            lo, hi = sorted((i, ni)); seg = self.top[lo:hi + 1, j]
                        else:
                            lo, hi = sorted((j, nj)); seg = self.top[i, lo:hi + 1]
                        if seg.any():
                            break           # gövdeye çarptı: daha uzunu da çarpar
                        ng = g + JPEN + L
                        ns = (ni, nj, 9)
                        if ng < best.get(ns, 1e18) - 1e-9:
                            best[ns] = ng
                            par[ns] = st
                            heapq.heappush(openq, (ng + H(ni, nj), ng, ns))
        return None

    def commit(self, net, nid, hw, path, tree):
        pts = [(X0 + i * G, Y0 + j * G, d) for i, j, d in path]
        # parçalara böl: köprü (d == 9) bir önceki noktadan atlama
        runs, cur = [], [pts[0]]
        for p in pts[1:]:
            if p[2] == 9:
                runs.append(cur)
                self.jumpers.append((net, cur[-1][:2], p[:2]))
                vm = seg_mask(cur[-1][0], cur[-1][1], p[0], p[1], 0.3)
                stamp(self.virt, vm, True)
                stamp(self.virtn.setdefault(net, np.zeros((NX, NY), bool)), vm, True)
                for (x, y) in (cur[-1][:2], p[:2]):
                    wm = seg_mask(x, y, x, y, JP_D / 2)
                    stamp(self.own, wm, nid); stamp(tree, wm, True)
                cur = [p]
            else:
                cur.append(p)
        runs.append(cur)
        for run in runs:
            if len(run) < 2:
                continue
            # aynı yöndeki adımları birleştir
            seg_start = run[0]
            for k in range(1, len(run)):
                last = (k == len(run) - 1)
                if last or run[k + 1][2] != run[k][2]:
                    x1, y1 = seg_start[:2]; x2, y2 = run[k][:2]
                    self.tracks.append((net, x1, y1, x2, y2, hw * 2))
                    wm = seg_mask(x1, y1, x2, y2, max(hw, getattr(self, "hw_r", hw)))   # ayrılan genişlik
                    stamp(self.own, wm, nid); stamp(tree, wm, True)
                    seg_start = run[k]

    def genislet(self, hedef, gecis=2):
        """Her ağı sök, kendi pedlerinin dışında `hedef` genişlikte yer ayırarak yeniden çiz;
        bütün bağlantıları kurulamazsa eski halini geri koy (hiçbir bağlantı kopmaz)."""
        self.hedef, self.izin_dar = hedef, False
        kazanc = []
        for g in range(gecis):
            for net in self.order:
                if net == "GND" or any(j[0] == net for j in self.jumpers):
                    continue
                nid = self.netid[net]
                yedek = (self.own.copy(), list(self.tracks), list(self.failed))
                self.own[self.own == nid] = -1
                for _n, _c, wm in self.pads[net]:
                    stamp(self.own, wm, nid)
                self.tracks = [t for t in self.tracks if t[0] != net]
                nf = len(self.failed)
                self.jump_ok = False
                self.route_net(net)
                if len(self.failed) > nf:
                    self.own, self.tracks, self.failed = yedek
                else:
                    kazanc.append((g, net))
        self.hedef, self.izin_dar = 0.0, True
        return kazanc

    def run(self):
        for net in self.order:
            self.jump_ok = net in JUMP_NETS
            nf = len(self.failed)
            self.route_net(net)
            if len(self.failed) > nf and not self.jump_ok:
                # köprüsüz olmadı: bu ağın eksik bağlantılarını köprüyle dene
                self.failed = self.failed[:nf]
                self.jump_ok = True
                self.route_net(net)
        L = sum(math.hypot(t[3] - t[1], t[4] - t[2]) for t in self.tracks)
        return len(self.failed), len(self.jumpers), L


def ulasir(src, tgt, free):
    """8 komşulu taşma (numpy): src'den yalnız free hücrelerden tgt'ye varılır mı."""
    r = src.copy()
    fr = free | src | tgt
    while True:
        n = r.copy()
        n[1:, :] |= r[:-1, :]; n[:-1, :] |= r[1:, :]; n[:, 1:] |= r[:, :-1]; n[:, :-1] |= r[:, 1:]
        n[1:, 1:] |= r[:-1, :-1]; n[:-1, :-1] |= r[1:, 1:]; n[1:, :-1] |= r[:-1, 1:]; n[:-1, 1:] |= r[1:, :-1]
        n &= fr
        if (n & tgt).any():
            return True
        if (n == r).all():
            return False
        r = n


def base_order():
    nets = sorted(T.nets())
    sig = [n for n in nets if n != "GND"]
    return sig, ["GND"]



def erode(m, r):
    return ~dilate(~m, r)


def components(mask):
    """4-komşu bağlı bileşen etiketleri (saf python BFS)."""
    lab = np.full(mask.shape, -1, np.int32)
    idx = np.argwhere(mask)
    n = 0
    for i0, j0 in idx:
        if lab[i0, j0] >= 0:
            continue
        st = [(int(i0), int(j0))]
        lab[i0, j0] = n
        while st:
            i, j = st.pop()
            for a, c in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                if 0 <= a < NX and 0 <= c < NY and mask[a, c] and lab[a, c] < 0:
                    lab[a, c] = n
                    st.append((a, c))
        n += 1
    return lab, n


def gnd_fix(R):
    """GND dolgusunu yaklaşık hesapla, kopuk GND adalarını ana adaya yol/köprü ile bağla."""
    nid = R.netid["GND"]
    seen_fix = {}
    for rnd in range(30):
        other = ((R.own >= 0) & (R.own != nid)) | (R.own == -2)
        pour = inside & (edist >= 0.6 + 0.2) & ~dilate(other, 0.6 + 0.2)
        pour = dilate(erode(pour, 0.35), 0.35) & pour
        gcu = pour | (R.own == nid) | R.virt
        lab, n = components(gcu)
        # her GND pedinin adası
        isl = {}
        for name, (cx, cy), wm in R.pads["GND"]:
            ci, cj = R.cell(cx, cy)
            isl.setdefault(int(lab[ci, cj]), []).append(name)
        if len(isl) <= 1:
            print("GND: tek ada,", rnd, "tur")
            return
        main = max(isl, key=lambda k: len(isl[k]))
        print("  GND adalari:", {kk: v for kk, v in isl.items()})
        k = next(k for k in isl if k != main)
        key_ = tuple(isl[k])
        seen_fix.setdefault(key_, 0)
        seen_fix[key_] += 1
        if seen_fix[key_] > 2:
            print("  ayni ada tekrar ediyor, birakiliyor:", key_)
            for name, (cx, cy), wm in R.pads["GND"]:
                ci, cj = R.cell(cx, cy)
                if lab[ci, cj] == k:
                    stamp(R.own, wm, -3)
            continue
        src = lab == main
        tgt = lab == k
        hw = 0.4
        blk = dilate(other, hw + CLR + (0.28 if hw >= 0.7 else 0.18)) | (edist < hw + EDGE)
        blkj = dilate(other, JP_D / 2 + CLR + 0.18) | (edist < JP_D / 2 + EDGE)
        tpos = None
        for name, (cx, cy), wm in R.pads["GND"]:
            ci, cj = R.cell(cx, cy)
            if lab[ci, cj] == k:
                tpos = (cx, cy)
                break
        path = R.astar(src, tgt, blk, blkj, tpos)
        if path is None:
            R.failed.append(("GND", isl[k][0]))
            # bu adayı yok say: hedef pedleri geçici işaretle
            for name, (cx, cy), wm in R.pads["GND"]:
                ci, cj = R.cell(cx, cy)
                if lab[ci, cj] == k:
                    stamp(R.own, wm, -3)
            continue
        print("GND adasi baglandi:", isl[k], "kopru" if any(st[2] == 9 for st in path) else "yol")
        tree = np.zeros((NX, NY), bool)
        R.commit("GND", nid, hw, path, tree)


b0 = pcbnew.LoadBoard(IN)
nets_all = sorted(T.nets())
POWER = ["VIN_5V", "+5V", "+3V3", "MA1", "MA2", "MB1", "MB2"]
JUMP_NETS = {"GND"}
def span(n):
    pts = []
    for fp in b0.GetFootprints():
        for p in fp.Pads():
            if p.GetNetname() == n:
                q = p.GetPosition(); pts.append((mm(q.x), mm(q.y)))
    xs_ = [p[0] for p in pts]; ys_ = [p[1] for p in pts]
    return (max(xs_) - min(xs_)) + (max(ys_) - min(ys_))
sig = sorted([n for n in nets_all if n not in POWER and n != "GND"], key=span)

best = None
rng = random.Random(11)
for k in range(TRIES):
    order = list(sig); pw = list(POWER)
    if k > 0:
        for _ in range(len(order) // 2):
            a, c = rng.randrange(len(order)), rng.randrange(len(order))
            order[a], order[c] = order[c], order[a]
        if k % 2 == 0:
            pw[3:] = pw[3:][::-1]
    t0 = time.time()
    R = Router(b0, pw + order, rot=k)
    res = R.run()
    print(f"deneme {k}: basarisiz {res[0]}  kopru {res[1]}  uzunluk {res[2]:.0f} mm  ({time.time() - t0:.0f} s)", flush=True)
    if best is None or res < best[0]:
        best = (res, R, pw + order)

res, R, order = best
print("SECILEN:", res, "sira:", order)
if YOL_HEDEF > 0 and res[0] == 0:
    t0 = time.time()
    kz = R.genislet(YOL_HEDEF)
    print(f"GENIS YENIDEN CIZILEN ({YOL_HEDEF} mm, {time.time() - t0:.0f} s):", kz, flush=True)
gnd_fix(R)
R.own[R.own == -3] = -1
print("toplam kopru:", len(R.jumpers))
if R.failed:
    print("BAGLANAMAYAN:", R.failed)

# kartı yaz
b = pcbnew.LoadBoard(IN)
netinfo = {n: b.FindNet(n) for n in T.nets()}
PROJLIB = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "RosCar.pretty")
jcount = [len(getattr(T, "JUMPERS", []))]


def add_jumper(net, p1, p2):
    """Köprü teli: proje kütüphanesindeki ayak izi (jumper_pad_groups 1-2) uzunluğa uyarlanır."""
    jcount[0] += 1
    fp = pcbnew.FootprintLoad(PROJLIB, "Kopru_Teli_P12.70mm")
    fp.SetFPIDAsString("RosCar:Kopru_Teli_P12.70mm")
    fp.SetReference(f"W{jcount[0]}")
    fp.SetValue("kopru teli")
    b.Add(fp)
    ang = math.degrees(math.atan2(-(p2[1] - p1[1]), p2[0] - p1[0]))
    fp.SetOrientationDegrees(round(ang))
    fp.SetPosition(pcbnew.VECTOR2I(MM(p1[0]), MM(p1[1])))
    for pd in fp.Pads():
        if pd.GetNumber() == "2":
            pd.SetPosition(pcbnew.VECTOR2I(MM(p2[0]), MM(p2[1])))
        pd.SetNet(netinfo[net])
    for it in list(fp.GraphicalItems()):
        if it.GetLayer() == pcbnew.F_SilkS and it.GetClass() == "PCB_SHAPE":
            it.SetStart(pcbnew.VECTOR2I(MM(p1[0]), MM(p1[1]))); it.SetEnd(pcbnew.VECTOR2I(MM(p2[0]), MM(p2[1])))
        # (avlu çizgisi silinmez: fp.Remove() KiCad 10.0.6 python'unda SWIG tip tablosunu bozuyordu,
        #  ardından ZONE.Outline() / FootprintLoad 'SwigPyObject' hatası veriyordu — 2026-11-30)
    fp.Value().SetVisible(False)
    return fp


def add_track(net, x1, y1, x2, y2, w):
    if abs(x1 - x2) < 1e-6 and abs(y1 - y2) < 1e-6:
        return
    t = pcbnew.PCB_TRACK(b)
    t.SetStart(pcbnew.VECTOR2I(MM(x1), MM(y1))); t.SetEnd(pcbnew.VECTOR2I(MM(x2), MM(y2)))
    t.SetWidth(MM(w)); t.SetLayer(pcbnew.B_Cu); t.SetNet(netinfo[net])
    b.Add(t)


for net, p1, p2 in R.jumpers:
    add_jumper(net, p1, p2)
for net, x1, y1, x2, y2, w in list(R.tracks):
    add_track(net, x1, y1, x2, y2, w)

# GND dolgusu
z = pcbnew.ZONE(b)
z.SetLayer(pcbnew.B_Cu)
z.SetNet(netinfo["GND"])
ol = z.Outline()
ol.NewOutline()
for x, y in poly:
    ol.Append(MM(x), MM(y))
z.SetLocalClearance(MM(0.6))
z.SetMinThickness(MM(0.6))
z.SetThermalReliefGap(MM(0.6))
z.SetThermalReliefSpokeWidth(MM(0.9))
z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
b.Add(z)
pcbnew.ZONE_FILLER(b).Fill(b.Zones())


def raster_poly(pts):
    """Çokgenin içini ızgaraya basar (çift-tek kuralı, satır tarama)."""
    m = np.zeros((NX, NY), bool)
    xs_ = np.array([p[0] for p in pts]); ys_ = np.array([p[1] for p in pts])
    x2 = np.roll(xs_, -1); y2 = np.roll(ys_, -1)
    for j in range(NY):
        yy = GY[j]
        c = ((ys_ <= yy) & (y2 > yy)) | ((y2 <= yy) & (ys_ > yy))
        if not c.any():
            continue
        xi = np.sort(xs_[c] + (yy - ys_[c]) * (x2[c] - xs_[c]) / (y2[c] - ys_[c]))
        for k in range(0, len(xi) - 1, 2):
            i0 = int(np.ceil((xi[k] - X0) / G)); i1 = int(np.floor((xi[k + 1] - X0) / G))
            if i1 >= i0:
                m[max(i0, 0):min(i1 + 1, NX), j] = True
    return m


def kicad_gnd_fix():
    nid = R.netid["GND"]
    gnet = b.FindNet("GND")
    for tur in range(8):
        pcbnew.ZONE_FILLER(b).Fill(b.Zones())
        zm = np.zeros((NX, NY), bool)
        for zz in b.Zones():
            if zz.GetNetname() != "GND":
                continue
            ps = zz.GetFilledPolysList(pcbnew.B_Cu)
            for i in range(ps.OutlineCount()):
                ol_ = ps.Outline(i)
                part_ = raster_poly([(mm(ol_.CPoint(q).x), mm(ol_.CPoint(q).y)) for q in range(ol_.PointCount())])
                for h in range(ps.HoleCount(i)):
                    hl = ps.Hole(i, h)
                    part_ &= ~raster_poly([(mm(hl.CPoint(q).x), mm(hl.CPoint(q).y)) for q in range(hl.PointCount())])
                zm |= part_
        gcu = zm | (R.own == nid)
        lab, n = components(gcu)
        # birleşim: köprü telleri (aynı ağın iki pedi)
        parent = list(range(n))
        def f_(a_):
            while parent[a_] != a_:
                parent[a_] = parent[parent[a_]]; a_ = parent[a_]
            return a_
        for fp in b.GetFootprints():
            if not fp.GetReference().startswith("W"):
                continue
            ps_ = [p for p in fp.Pads() if p.GetNetname() == "GND"]
            if len(ps_) == 2:
                la = [lab[R.cell(mm(p.GetPosition().x), mm(p.GetPosition().y))] for p in ps_]
                if la[0] >= 0 and la[1] >= 0:
                    parent[f_(la[0])] = f_(la[1])
        isl = {}
        padwin = {}
        for name, (cx, cy), wm in R.pads["GND"]:
            pm = np.zeros((NX, NY), bool); stamp(pm, wm, True)
            ls_ = lab[pm & gcu]
            l_ = int(np.bincount(ls_[ls_ >= 0]).argmax()) if (ls_ >= 0).any() else -1
            key_ = f_(l_) if l_ >= 0 else ("tek", name)
            isl.setdefault(key_, []).append((name, (cx, cy)))
            padwin[name] = pm
        print(f"  KiCad dolgusu GND adaları (tur {tur}):", {k: [x[0] for x in v] for k, v in isl.items()})
        if len(isl) <= 1:
            return True
        main = max(isl, key=lambda k: len(isl[k]))
        k = next(k for k in isl if k != main)
        rootmap = np.vectorize(lambda v: f_(v) if v >= 0 else -1)(lab) if n < 5000 else lab
        src = (rootmap == main) & gcu
        if isinstance(k, tuple):
            tgt = padwin[k[1]].copy()
        else:
            tgt = (rootmap == k) & gcu
        other = ((R.own >= 0) & (R.own != nid)) | (R.own == -2)
        blk = dilate(other, 0.4 + CLR + 0.18) | (edist < 0.4 + EDGE)
        blkj = dilate(other, JP_D / 2 + CLR + 0.18) | (edist < JP_D / 2 + EDGE)
        R.jump_ok = True
        path = R.astar(src, tgt, blk, blkj, isl[k][0][1])
        if path is None:
            print("  GND adası bağlanamadı:", isl[k])
            return False
        nt0, nj0 = len(R.tracks), len(R.jumpers)
        R.commit("GND", nid, 0.4, path, np.zeros((NX, NY), bool))
        for net, x1, y1, x2, y2, w in R.tracks[nt0:]:
            add_track(net, x1, y1, x2, y2, w)
        for net, p1, p2 in R.jumpers[nj0:]:
            fpj = add_jumper(net, p1, p2)
            print("  GND köprüsü:", fpj.GetReference(), p1, p2)
    return False


kicad_gnd_fix()
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
for fp in b.GetFootprints():
    if fp.GetReference().startswith("H"):
        fp.SetBoardOnly(True)          # montaj delikleri şemada yok (yönlendirmeden SONRA: önce işaretlenirse pedleri görünmüyor)
b.Save(OUTP)
print("yazildi", OUTP, "yol", len(R.tracks), "kopru", len(R.jumpers))
for k, (net, p1, p2) in enumerate(R.jumpers, len(getattr(T, "JUMPERS", [])) + 1):
    print(f"  W{k}: {net:8s} ({p1[0]:.2f},{p1[1]:.2f}) -> ({p2[0]:.2f},{p2[1]:.2f})  {math.hypot(p2[0]-p1[0], p2[1]-p1[1]):.2f} mm")
