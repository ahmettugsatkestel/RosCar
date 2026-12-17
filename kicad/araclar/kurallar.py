"""roscar_v2.kicad_pro içine elde üretim kurallarını ve ağ sınıflarını yazar (tasarim.NETCLASS).
Kullanım: python kurallar.py <proje.kicad_pro>
"""
import sys, os, json, copy
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tasarim as T

p = sys.argv[1]
d = json.load(open(p, encoding="utf-8"))
ns = d.setdefault("net_settings", {})
base = next(c for c in ns["classes"] if c["name"] == "Default")
classes = []
for name, (w, clr) in T.NETCLASS.items():
    c = copy.deepcopy(base)
    c["name"] = name
    c["track_width"] = w
    c["clearance"] = clr
    c["via_diameter"] = 1.8
    c["via_drill"] = 0.8
    if name != "Default":
        c["priority"] = 0 if name == "GUC" else 1
    classes.append(c)
ns["classes"] = classes
ns["netclass_patterns"] = [{"netclass": cl, "pattern": net} for net, cl in T.NET_OF_CLASS.items()]
r = d["board"]["design_settings"]["rules"]
r.update({"min_clearance": 0.5, "min_track_width": 0.6, "min_copper_edge_clearance": 0.5,
          "min_hole_clearance": 0.25, "min_through_hole_diameter": 0.7, "min_text_height": 0.8, "min_resolved_spokes": 1})
json.dump(d, open(p, "w", encoding="utf-8"), indent=2)
print("kurallar yazildi:", [(c["name"], c["track_width"], c["clearance"]) for c in classes])
