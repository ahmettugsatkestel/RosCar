"""PCB'deki ped ağlarını netlistle karşılaştırır (KiCad python ile çalışır).
Kullanım: python pcb_fark.py <kicad_pcb> <netlist>"""
import sys, os, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew
from sexp import parse, find, first

def netlist_pads(path):
    n = parse(open(path, encoding="utf-8").read())
    m = {}
    for net in find(first(n, "nets"), "net"):
        name = first(net, "name")[1]
        for x in find(net, "node"):
            m[(first(x, "ref")[1], first(x, "pin")[1])] = name
    comps = {first(c, "ref")[1]: c for c in find(first(n, "components"), "comp")}
    return m, comps

if __name__ == "__main__":
    b = pcbnew.LoadBoard(sys.argv[1]); m, comps = netlist_pads(sys.argv[2])
    refs = {fp.GetReference() for fp in b.GetFootprints()}
    print("PCB'de olup şemada olmayan:", sorted(r for r in refs - set(comps) if not r.startswith(("H", "TP", "G", "LOGO", "REF"))), sorted(refs - set(comps)))
    print("Şemada olup PCB'de olmayan:", sorted(set(comps) - refs))
    deg = collections.defaultdict(list)
    for fp in b.GetFootprints():
        r = fp.GetReference()
        for p in fp.Pads():
            k = (r, p.GetNumber())
            if k in m and m[k] != p.GetNetname():
                deg[r].append((p.GetNumber(), p.GetNetname(), m[k]))
    for r, l in sorted(deg.items()):
        print(r, len(l))
        for x in l: print("   ", x)
