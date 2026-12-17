"""Şema (.kicad_sch) için ortak yardımcılar.

Sheet(sch, 1)          : sayfadaki semboller ve pin uç noktaları (pin_points, anchors)
wires_of(sch)          : (tel, a, b) listesi
on_segment, key, network, stub_chain : bağlantı izleme
clone_symbol(tmpl, ref, value, (x, y), açı, {alan: değer}) : var olan bir sembolden yeni sembol
mk_wire(a, b), mk_label(metin, p, açı), U() (uuid), fmt(v), num(x)
"""
import sys, uuid, copy, math
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sexp import parse, dump, find, first, prop, Sym

G = 1.27  # KiCad ızgarası
EPS = 1e-3


def U():
    return str(uuid.uuid4())


def num(x):
    return float(x)


def fmt(v):
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return Sym("0" if s in ("-0", "") else s)


def key(p):
    return (round(p[0], 3), round(p[1], 3))


# ---------------------------------------------------------------- geometri
def lib_pins(symdef):
    out = []
    for unit in find(symdef, "symbol"):
        for p in find(unit, "pin"):
            at = first(p, "at")
            out.append((first(p, "number")[1], first(p, "name")[1],
                        num(at[1]), num(at[2]), num(at[3]) if len(at) > 3 else 0.0))
    return out


def transform(inst, px, py, rot_sign):
    at = first(inst, "at")
    x, y, a = num(at[1]), num(at[2]), num(at[3]) if len(at) > 3 else 0.0
    m = first(inst, "mirror")
    if m is not None:
        if m[1] == "x":
            py = -py
        else:
            px = -px
    t = math.radians(a) * rot_sign
    rx = px * math.cos(t) - py * math.sin(t)
    ry = px * math.sin(t) + py * math.cos(t)
    return (x + rx, y - ry)


def wires_of(sch):
    out = []
    for w in find(sch, "wire"):
        pts = first(w, "pts")
        xy = find(pts, "xy")
        out.append((w, (num(xy[0][1]), num(xy[0][2])), (num(xy[1][1]), num(xy[1][2]))))
    return out


def on_segment(p, a, b):
    (x, y), (x1, y1), (x2, y2) = p, a, b
    if abs((x2 - x1) * (y - y1) - (y2 - y1) * (x - x1)) > EPS:
        return False
    return min(x1, x2) - EPS <= x <= max(x1, x2) + EPS and min(y1, y2) - EPS <= y <= max(y1, y2) + EPS


class Sheet:
    def __init__(self, sch, rot_sign):
        self.sch = sch
        self.rot_sign = rot_sign
        self.libs = {s[1]: s for s in find(first(sch, "lib_symbols"), "symbol")}

    def symbols(self):
        return find(self.sch, "symbol")

    def pin_points(self, inst):
        lib = self.libs[first(inst, "lib_id")[1]]
        return [(n, nm, transform(inst, x, y, self.rot_sign)) for n, nm, x, y, a in lib_pins(lib)]

    def anchors(self, skip=()):
        """Bağlantı yapan bütün noktalar: (nokta, tür, nesne)."""
        out = []
        for s in self.symbols():
            if any(s is k for k in skip):
                continue
            for n, nm, p in self.pin_points(s):
                out.append((p, "pin", s))
        for kind in ("label", "global_label", "hierarchical_label"):
            for l in find(self.sch, kind):
                at = first(l, "at")
                out.append(((num(at[1]), num(at[2])), kind, l))
        for j in find(self.sch, "junction"):
            at = first(j, "at")
            out.append(((num(at[1]), num(at[2])), "junction", j))
        for nc in find(self.sch, "no_connect"):
            at = first(nc, "at")
            out.append(((num(at[1]), num(at[2])), "no_connect", nc))
        return out


# ---------------------------------------------------------------- ağ yürüyüşü
def network(sheet, start, skip_syms=()):
    """start noktasından tellerle ulaşılan noktalar, teller ve bağlantı nesneleri."""
    wires = wires_of(sheet.sch)
    anchors = sheet.anchors(skip=skip_syms)
    seen_w, pts, todo, hits = set(), {key(start)}, [start], []
    while todo:
        p = todo.pop()
        for (pt, kind, obj) in anchors:
            if key(pt) == key(p) and not any(obj is h[1] for h in hits):
                hits.append((kind, obj))
        for i, (w, a, b) in enumerate(wires):
            if i in seen_w:
                continue
            if on_segment(p, a, b) or key(a) == key(p) or key(b) == key(p):
                seen_w.add(i)
                for q in (a, b):
                    if key(q) not in pts:
                        pts.add(key(q))
                        todo.append(q)
            # bu telin bir ucu başka bir telin ortasına değiyorsa
        for i, (w, a, b) in enumerate(wires):
            if i in seen_w:
                continue
            for q in (a, b):
                if any(on_segment(q, wires[j][1], wires[j][2]) for j in seen_w):
                    seen_w.add(i)
                    for r in (a, b):
                        if key(r) not in pts:
                            pts.add(key(r))
                            todo.append(r)
                    break
    # telin ORTASINA oturan etiketler/pinler de bağlıdır (KiCad kuralı)
    for i in seen_w:
        w, a, b = wires[i]
        for (pt, kind, obj) in anchors:
            if on_segment(pt, a, b) and not any(obj is h[1] for h in hits):
                hits.append((kind, obj))
    return [wires[i][0] for i in seen_w], hits


def power_value(inst):
    return prop(inst, "Value")


def stub_chain(sheet, start, skip_syms):
    """Bacaktan ilk 'düğüme' (etiket, başka pin, kavşak, 3+ tel) kadar olan teller."""
    wires = wires_of(sheet.sch)
    anchors = sheet.anchors(skip=skip_syms)
    chain, p, used = [], start, set()
    while True:
        touching = [(i, w, a, b) for i, (w, a, b) in enumerate(wires)
                    if i not in used and (key(a) == key(p) or key(b) == key(p))]
        mids = [i for i, (w, a, b) in enumerate(wires)
                if i not in used and on_segment(p, a, b) and key(a) != key(p) and key(b) != key(p)]
        if len(touching) != 1 or mids:
            break
        i, w, a, b = touching[0]
        far = b if key(a) == key(p) else a
        inner = [pt for pt, kind, obj in anchors
                 if on_segment(pt, a, b) and key(pt) != key(a) and key(pt) != key(b)]
        if inner:
            # telin ortasında etiket/pin var: teli o noktaya kadar kısalt, ötesini koru
            near = min(inner, key=lambda q: (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2)
            xy = find(first(w, "pts"), "xy")
            end = 0 if key((num(xy[0][1]), num(xy[0][2]))) == key(p) else 1
            xy[end][1], xy[end][2] = fmt(near[0]), fmt(near[1])
            break
        used.add(i)
        chain.append(w)
        p = far
        if any(key(pt) == key(p) for pt, kind, obj in anchors):
            break
        deg = sum(1 for j, (w2, a2, b2) in enumerate(wires)
                  if j not in used and (key(a2) == key(p) or key(b2) == key(p) or on_segment(p, a2, b2)))
        if deg != 1:
            break
    return chain


# ---------------------------------------------------------------- yeni nesneler
def mk_wire(a, b):
    return [Sym("wire"), [Sym("pts"), [Sym("xy"), fmt(a[0]), fmt(a[1])], [Sym("xy"), fmt(b[0]), fmt(b[1])]],
            [Sym("stroke"), [Sym("width"), Sym("0")], [Sym("type"), Sym("default")]],
            [Sym("uuid"), U()]]


def mk_label(text, p, ang):
    just = {0: "left", 180: "right", 90: "left", 270: "right"}[ang]
    return [Sym("label"), text, [Sym("at"), fmt(p[0]), fmt(p[1]), Sym(str(ang))],
            [Sym("effects"), [Sym("font"), [Sym("size"), Sym("1.27"), Sym("1.27")]],
             [Sym("justify"), Sym(just), Sym("bottom")]],
            [Sym("uuid"), U()]]


def set_at(node, p, ang=None):
    at = first(node, "at")
    at[1], at[2] = fmt(p[0]), fmt(p[1])
    if ang is not None:
        if len(at) > 3:
            at[3] = Sym(str(ang))
        else:
            at.append(Sym(str(ang)))


def clone_symbol(tmpl, ref, value, p, ang, extra_props=None):
    s = copy.deepcopy(tmpl)
    old = first(s, "at")
    dx, dy = p[0] - num(old[1]), p[1] - num(old[2])
    set_at(s, p, ang)
    first(s, "uuid")[1] = U()
    for pr in find(s, "property"):
        a = first(pr, "at")
        a[1], a[2] = fmt(num(a[1]) + dx), fmt(num(a[2]) + dy)
        if pr[1] == "Reference":
            pr[2] = ref
        if pr[1] == "Value":
            pr[2] = value
        if extra_props and pr[1] in extra_props:
            pr[2] = extra_props[pr[1]]
    for pn in find(s, "pin"):
        first(pn, "uuid")[1] = U()
    for path in find(first(first(s, "instances"), "project"), "path"):
        first(path, "reference")[1] = ref
    return s
