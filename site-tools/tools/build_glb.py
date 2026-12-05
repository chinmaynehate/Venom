#!/usr/bin/env python3
"""Build assets/venom.glb (in the venom-web checkout, $VENOM_WEB or ../venom-web): the robot's detailed visual meshes merged into rigid per-link meshes.

Source of truth (read only): venom/sim/visual_parts.manifest() -- the same list the MuJoCo model draws --
and the STL parts in model/meshes/vis/ (which come from the CAD exporter venom/sim/cad/export_meshes.py
and procedural AX-12A / Bioloid parts).  Nothing in sim/ or model/ is modified.

Output nodes (all in the link's own frame, centimetres, +z up as in the robot code):
  trunk   frame plates, controller, battery, the four hip servos
  hip     yaw horn + U bracket + femur-servo horn         (leg frame: x outward, origin on the yaw axis)
  femur   femur servo, knee servo, joiner plates          (origin on the femur axis)
  tibia   knee horn, two tibia plates, foot clamp         (origin on the knee axis; foot tip at x = tibia length)
All four legs share the same hip/femur/tibia geometry (asserted), so the page instances them.
Each node is split by colour into a few primitives with a plain PBR material.  No normals are stored;
the page renders with flat shading (the parts are mostly flat-faced), which halves the file.

Usage:  .venv/bin/python site-tools/tools/build_glb.py
"""
import os, sys, json, collections
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path[:0] = [ROOT, os.path.join(ROOT, "venom", "sim", "cad")]
import trimesh
from trimesh.visual.material import PBRMaterial
from trimesh.visual import TextureVisuals
from scipy.spatial.transform import Rotation as Rot
from venom.sim import visual_parts as vp

VIS = os.path.join(ROOT, "model", "meshes", "vis")
WEB = os.environ.get("VENOM_WEB") or os.path.join(ROOT, "..", "venom-web")
OUT = os.path.join(WEB, "assets", "venom.glb")
CM = 100.0   # metres -> centimetres

man = vp.manifest()                           # [(body, mesh, pos, quat wxyz, rgba)]
by_body = collections.defaultdict(list)
for body, mesh, pos, quat, rgba in man:
    by_body[body].append((mesh, pos, quat, rgba))

# the four legs must be identical in their own frames, or instancing would be wrong
for link in ("hip", "femur", "tibia"):
    ref = by_body[f"{link}_A"]
    for n in "BCD":
        assert by_body[f"{link}_{n}"] == ref, f"{link}_{n} differs from {link}_A"
links = {"trunk": by_body["trunk"], "hip": by_body["hip_A"], "femur": by_body["femur_A"], "tibia": by_body["tibia_A"]}

cache = {}
def load(name):
    if name not in cache:
        cache[name] = trimesh.load(os.path.join(VIS, name + ".stl"), force="mesh")
    return cache[name]

scene = trimesh.Scene()
stats = {}
for link, parts in links.items():
    groups = collections.defaultdict(list)
    for mesh, pos, quat, rgba in parts:
        m = load(mesh).copy()
        w, x, y, z = quat
        T = np.eye(4)
        T[:3, :3] = Rot.from_quat([x, y, z, w]).as_matrix()
        T[:3, 3] = pos
        m.apply_transform(T)
        m.apply_scale(CM)
        groups[tuple(rgba)].append(m)
    nf = 0
    for i, (rgba, ms) in enumerate(sorted(groups.items())):
        g = trimesh.util.concatenate(ms)
        g.merge_vertices(digits_vertex=4)                  # 0.1 um in cm: weld the STL's duplicated vertices
        g.update_faces(g.nondegenerate_faces())
        g.remove_unreferenced_vertices()
        g.visual = TextureVisuals(material=PBRMaterial(baseColorFactor=[int(round(c * 255)) for c in rgba[:3]] + [255],
                                                       metallicFactor=0.0, roughnessFactor=0.65, name=f"{link}_{i}"))
        scene.add_geometry(g, node_name=f"{link}__{i}", geom_name=f"{link}__{i}")
        nf += len(g.faces)
    stats[link] = dict(parts=len(parts), colours=len(groups), faces=nf)

os.makedirs(os.path.dirname(OUT), exist_ok=True)
from trimesh.exchange import gltf
data = gltf.export_glb(scene, include_normals=False)
open(OUT, "wb").write(data)
print(json.dumps(stats, indent=1))
print(f"wrote {OUT}: {len(data) / 1e6:.2f} MB")
# sanity: link bounding boxes (cm)
for link in links:
    sub = [g for n, g in scene.geometry.items() if n.startswith(link + "__")]
    b = np.array([g.bounds for g in sub]); print(link, "bounds lo", np.round(b[:, 0].min(0), 1), "hi", np.round(b[:, 1].max(0), 1))
