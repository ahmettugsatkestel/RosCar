"""Kartın deliklerini JSON'a döker (KiCad python): python.exe delik_dok.py <pcb> <çıkış.json>"""
import sys, json, pcbnew
b = pcbnew.LoadBoard(sys.argv[1]); mm = pcbnew.ToMM
out = {"holes": [], "outline": [], "fps": []}
for fp in b.GetFootprints():
    p0 = fp.GetPosition()
    out["fps"].append({"ref": fp.GetReference(), "x": mm(p0.x), "y": mm(p0.y)})
    for p in fp.Pads():
        d = mm(p.GetDrillSize().x)
        if d <= 0:
            continue
        q = p.GetPosition()
        out["holes"].append({"ref": fp.GetReference(), "pad": p.GetNumber(), "x": mm(q.x), "y": mm(q.y), "d": round(d, 2),
                             "npth": p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH, "net": p.GetNetname()})
for s in b.GetDrawings():
    if s.GetLayer() == pcbnew.Edge_Cuts:
        a, e = s.GetStart(), s.GetEnd()
        out["outline"].append([mm(a.x), mm(a.y), mm(e.x), mm(e.y)])
json.dump(out, open(sys.argv[2], "w"), indent=0)
print(len(out["holes"]), "delik")
