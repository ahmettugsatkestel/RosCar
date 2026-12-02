"""tasarim.py'den roscar_v2.kicad_sch üretir (tek sayfa, A3).

Her bacak ucuna ağ adıyla yerel etiket konur; boş bacağa no_connect. Böylece şema = tasarim.py.
Kullanım: python uret_sema.py <çıkış.kicad_sch>
"""
import sys, os, uuid
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sexp import parse, dump, find, first, Sym
from sch_yardimci import lib_pins, transform, fmt
import tasarim as T

LIBDIR = r"C:\Program Files\KiCad\10.0\share\kicad\symbols"
OUT = sys.argv[1]
ROOT = str(uuid.uuid4())
U = lambda: str(uuid.uuid4())


def load_sym(lib_id):
    lib, name = lib_id.split(":")
    tree = parse(open(os.path.join(LIBDIR, lib + ".kicad_sym"), encoding="utf-8").read())
    for s in find(tree, "symbol"):
        if s[1] == name:
            s[1] = lib_id
            # alt birim adları da "Ad_0_1" -> değişmez (KiCad yalnız üst adı kütüphane adıyla ister)
            return s
    raise KeyError(lib_id)


def font(hide=False, just=None):
    e = [Sym("effects"), [Sym("font"), [Sym("size"), Sym("1.27"), Sym("1.27")]]]
    if just:
        e.append([Sym("justify")] + [Sym(j) for j in just])
    if hide:
        e.append([Sym("hide"), Sym("yes")])
    return e


def prop(k, v, x, y, hide=False, ang=0):
    return [Sym("property"), k, v, [Sym("at"), fmt(x), fmt(y), Sym(str(ang))], font(hide)]


libs = {}
for p in T.P:
    if p["sym"] not in libs:
        libs[p["sym"]] = load_sym(p["sym"])

sch = [Sym("kicad_sch"), [Sym("version"), Sym("20250114")], [Sym("generator"), "eeschema"],
       [Sym("generator_version"), "10.0"], [Sym("uuid"), ROOT], [Sym("paper"), "A3"],
       [Sym("title_block"), [Sym("title"), "RosCar v2 ana kart"], [Sym("rev"), "1"],
        [Sym("comment"), Sym("1"), "Tek yuz, THT, moduller soketli. Kaynak: araclar/tasarim.py"]],
       [Sym("lib_symbols")] + list(libs.values())]

# yerleşim ızgarası: sütunlar soldan sağa
cols = [["U1A", "U1B"], ["U2A", "U2B", "U3A", "U3B"], ["J1", "J7", "J8", "J2", "J3", "J4"],
        ["J5", "SW1", "J6", "R1", "R2", "C4"], ["C1", "C3", "R3", "W1", "W2", "W3", "W4"]]
colx = [round(v / 2.54) * 2.54 for v in (60, 130, 195, 265, 335)]
byref = {p["ref"]: p for p in T.P}
placed = set()
for ci, refs in enumerate(cols):
    y = 45.72
    for ref in refs:
        p = byref[ref]
        placed.add(ref)
        lib = libs[p["sym"]]
        pins = lib_pins(lib)
        ys = [py for _, _, px, py, _ in pins]
        h = max(ys) - min(ys)
        x0 = colx[ci]
        y0 = y + max(ys) + 5.08          # sembol orijini: en üst pinin 5 mm altı
        y0 = round(y0 / 2.54) * 2.54
        inst = [Sym("symbol"), [Sym("lib_id"), p["sym"]], [Sym("at"), fmt(x0), fmt(y0), Sym("0")],
                [Sym("unit"), Sym("1")], [Sym("exclude_from_sim"), Sym("no")], [Sym("in_bom"), Sym("yes")],
                [Sym("on_board"), Sym("yes")], [Sym("dnp"), Sym("no")], [Sym("uuid"), U()],
                prop("Reference", ref, x0 + 2.54, y0 - max(ys) - 3.0),
                prop("Value", p["value"], x0 + 2.54, y0 - max(ys) - 1.0),
                prop("Footprint", p["fp"], x0, y0, hide=True),
                prop("Datasheet", "~", x0, y0, hide=True)]
        if p.get("note"):
            inst.append(prop("Not", p["note"], x0, y0, hide=True))
        for n, nm, px, py, a in pins:
            inst.append([Sym("pin"), n, [Sym("uuid"), U()]])
        inst.append([Sym("instances"), [Sym("project"), "roscar_v2",
                     [Sym("path"), "/" + ROOT, [Sym("reference"), ref], [Sym("unit"), Sym("1")]]]])
        sch.append(inst)
        # etiketler / no_connect
        for n, nm, px, py, a in pins:
            ex, ey = transform(inst, px, py, 1)
            net = p["pins"].get(int(n)) if n.isdigit() else None
            if net:
                ang = {0: 180, 180: 0, 90: 270, 270: 90}[int(a) % 360]
                just = {180: ["right", "bottom"], 0: ["left", "bottom"], 90: ["left", "bottom"], 270: ["right", "bottom"]}[ang]
                sch.append([Sym("global_label"), net, [Sym("shape"), Sym("passive")],
                            [Sym("at"), fmt(ex), fmt(ey), Sym(str(ang))],
                            [Sym("fields_autoplaced"), Sym("yes")],
                            font(just=[just[0]]), [Sym("uuid"), U()]])
            else:
                sch.append([Sym("no_connect"), [Sym("at"), fmt(ex), fmt(ey)], [Sym("uuid"), U()]])
        y += h + 15.24

assert placed == set(byref), set(byref) - placed
sch.append([Sym("sheet_instances"), [Sym("path"), "/", [Sym("page"), "1"]]])
sch.append([Sym("embedded_fonts"), Sym("no")])
open(OUT, "w", encoding="utf-8").write(dump(sch) + "\n")
print("yazildi", OUT)
