"""Writes assets/physics.json in the venom-web checkout ($VENOM_WEB or ../venom-web): the simulation's physics shapes (the hidden group-3 geoms plus the foot spheres)
per link, in the link's own frame, in cm and grams, for the Simulation tab.  Reads model/venom.xml and model/meshes/parts.json.
Run from the repository root: .venv/bin/python site-tools/tools/export_physics.py"""
import json, os, xml.etree.ElementTree as ET
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
tree = ET.parse(os.path.join(ROOT, "model", "venom.xml")).getroot()
parts = json.load(open(os.path.join(ROOT, "model", "meshes", "parts.json")))
CM = 100.0
f = lambda s, d=None: [float(v) for v in s.split()] if s else d


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def category(body, g, kind):
    name = g.get("name", "")
    if name.startswith("foot_"): return "foot"
    if name == "plate_base": return "baseplate"
    if name in ("controller", "battery"): return "electronics"
    m = g.get("mesh")
    if m in ("frame_base", "frame_top", "frame_floor", "tibia_plate"): return "plate"
    if m == "end_effector": return "tip"
    size = f(g.get("size"))
    if kind == "box" and abs(float(g.get("mass", 0)) - 0.0546) < 1e-6: return "servo"
    return "bracket"


def shapes(body):
    out = []
    for g in body.findall("geom"):
        if g.get("group") in ("1", "2"): continue            # visual-only meshes
        pos = np.array(f(g.get("pos"), [0, 0, 0])); quat = f(g.get("quat"), [1, 0, 0, 0])
        mass = float(g.get("mass", 0)); typ = g.get("type", "sphere")
        collide = g.get("contype") != "0"
        if typ == "mesh":                                   # a CAD mesh: show its bounding box
            lo, hi = (np.array(b) for b in parts[g.get("mesh")]["bounds_m"])
            c = (lo + hi) / 2; half = (hi - lo) / 2
            pos = pos + rot(quat) @ c; kind, size = "box", half
        elif typ == "box": kind, size = "box", np.array(f(g.get("size")))
        else: kind, size = "sphere", np.array([f(g.get("size"))[0]])
        out.append(dict(t=kind, cat=category(body, g, kind), name=g.get("name", ""), mass_g=round(mass * 1000, 2), collide=collide,
                        pos=[round(v * CM, 3) for v in pos], quat=[round(v, 5) for v in quat], size=[round(v * CM, 3) for v in size]))
    return out


trunk = tree.find(".//body[@name='trunk']")
hip = trunk.find("body[@name='hip_A']"); femur = hip.find("body[@name='femur_A']"); tibia = femur.find("body[@name='tibia_A']")
res = {"trunk": shapes(trunk), "hip": shapes(hip), "femur": shapes(femur), "tibia": shapes(tibia)}
# the four legs must carry identical shapes
for n in "BCD":
    h = trunk.find(f"body[@name='hip_{n}']"); fe = h.find(f"body[@name='femur_{n}']"); ti = fe.find(f"body[@name='tibia_{n}']")
    for key, b in (("hip", h), ("femur", fe), ("tibia", ti)):
        a = [{k: v for k, v in s.items() if k != "name"} for s in res[key]]; c = [{k: v for k, v in s.items() if k != "name"} for s in shapes(b)]
        assert a == c, (n, key)
WEB = os.environ.get("VENOM_WEB") or os.path.join(ROOT, "..", "venom-web")
out = os.path.join(WEB, "assets", "physics.json")
json.dump(res, open(out, "w"), separators=(",", ":"))
tot = sum(s["mass_g"] for s in res["trunk"]) + 4 * sum(s["mass_g"] for k in ("hip", "femur", "tibia") for s in res[k])
print(out, {k: len(v) for k, v in res.items()}, f"total {tot:.0f} g")
