"""İki netlist'i bacak bacak karşılaştırır.

Kullanım: python netlist_fark.py <eski.net> <yeni.net> [U1-eşleme: F405 adı->G474 adı]
Her parça bacağının hangi bacaklarla AYNI ağda olduğunu karşılaştırır (ağ adlarından bağımsız).
U1 bacakları numara yerine ADIYLA eşlenir (F405 ve G474'te numaralar farklı).
"""
import sys, collections
sys.path.insert(0, __file__.rsplit("\\", 1)[0])
from sexp import parse, find, first

REN = {"PH0": "PF0", "PH1": "PF1", "NRST": "PG10"}


def load(path):
    n = parse(open(path, encoding="utf-8").read())
    nets = {}
    for net in find(first(n, "nets"), "net"):
        name = first(net, "name")[1]
        members = set()
        for node in find(net, "node"):
            ref, pin = first(node, "ref")[1], first(node, "pin")[1]
            pf = first(node, "pinfunction")
            if ref == "U1" and pf:
                nm = pf[1].rsplit("_", 1)[0] if pf[1].rsplit("_", 1)[-1].isdigit() else pf[1]
                nm = nm.split("-")[0] if nm.startswith("P") else nm
                pin = REN.get(nm, nm)
            members.add(f"{ref}.{pin}")
        nets[name] = members
    return nets


def groups(nets):
    g = {}
    for name, mem in nets.items():
        key = frozenset(m for m in mem)
        for m in mem:
            g[m] = (name, key)
    return g


if __name__ == "__main__":
    old, new = load(sys.argv[1]), load(sys.argv[2])
    go, gn = groups(old), groups(new)
    allp = sorted(set(go) | set(gn))
    only_old = [p for p in allp if p not in gn]
    only_new = [p for p in allp if p not in go]
    print("Yalnız Siroj'da olan bacaklar:", only_old)
    print("Yalnız yenide olan bacaklar:", only_new)
    diffs = collections.OrderedDict()
    for p in allp:
        if p in go and p in gn:
            a = go[p][1] - set(only_old)
            b = gn[p][1] - set(only_new)
            if a != b:
                diffs[(go[p][0], gn[p][0])] = (sorted(a - b), sorted(b - a))
    print(f"\nBağlantısı değişen ağlar: {len(diffs)}")
    for (na, nb), (lost, gained) in diffs.items():
        print(f"  {na}  ->  {nb}")
        if lost:
            print("     kaybedilen:", lost)
        if gained:
            print("     kazanılan :", gained)
