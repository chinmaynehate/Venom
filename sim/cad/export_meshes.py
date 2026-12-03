"""Export the CAD parts as STL meshes (metres) in sim/assets/, placed in the frames the MJCF uses,
plus sim/assets/parts.json with each part's volume and mass (volume x material density).

Frames:
  frame_top / frame_base / frame_floor : trunk frame, plate centre at the origin, x forward
      (plate x, 15.4 cm), y left (plate z, 16.13 cm: the wide side is the front), plate bottom
      at z = 0.
  tibia_plate : knee axis (the 8 mm horn hole) at the origin, the leg running along +x towards
      the foot, plate faces normal to y, plate centred on y = 0.
  end_effector : foot clamp, convex hull (the part is not a simple extrusion), its long axis on
      +x, origin at the end that slots into the tibia plates.

The CAD frame top / base are square plates, but the photos of the robot show an X-shaped
(spider) frame: the plates were cut down between the corner arms.  X_FRAME applies that cut,
keeping the CAD hole pattern and hip positions; arm and centre widths are photo estimates.
"""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import brep_mesh as bm
import smb_reader as r

HERE = os.path.dirname(__file__)
CAD = os.path.join(HERE, "..", "..", "CAD Files")
OUT = os.path.join(HERE, "..", "assets")
ACRYLIC = 1180.0             # kg/m3, laser-cut plates
PLA = 1240.0 * 0.6           # kg/m3, printed parts at ~60 % effective fill (estimate)

X_FRAME = dict(centre=0.090, arm_width=0.050, tip_radius=0.025)   # m, photo estimates


def _fix(m):
    m.merge_vertices(); m.update_faces(m.unique_faces()); m.remove_unreferenced_vertices()
    return m


def _plate_shape(name, normal=1, uv=(0, 2), centre=True):
    """Outline (+holes) of a flat CAD part as a shapely polygon (metres).  normal = CAD axis of
    the plate thickness, uv = CAD axes mapped to the 2D x, y.  Frame plates: x forward = plate x,
    y = plate z, centred on the plate.  Returns (shape, thickness)."""
    from shapely.geometry import Polygon
    from shapely.affinity import translate
    blob = bm.main_blob(os.path.join(CAD, name + ".f3d"))
    uv = list(uv)
    faces = [f for f in bm.planar_faces(blob) if abs(abs(f[1][normal]) / np.linalg.norm(f[1]) - 1) < 1e-6]
    offs = [f[0][normal] for f in faces]
    # largest cap face; among equal ones prefer a face whose loops are all clean (some caps carry a
    # self-crossing copy of a cutout, and repairing that is orientation-dependent)
    def rank(f):
        ps = [Polygon(l[:, uv]) for l in f[2] if len(l) > 2]
        return (round(max(p.area for p in ps), 3), all(p.is_valid for p in ps))
    cap = max(faces, key=rank)
    polys = sorted((Polygon(l[:, uv] * 0.01) for l in cap[2] if len(l) > 2), key=lambda g: -g.area)
    polys = [g if g.is_valid else g.buffer(0) for g in polys]
    shape = polys[0]
    for h in polys[1:]: shape = shape.difference(h)
    if centre:
        x0, y0, x1, y1 = polys[0].bounds
        shape = translate(shape, -(x0 + x1) / 2, -(y0 + y1) / 2)
    return shape, (max(offs) - min(offs)) * 0.01


def _x_shape():
    from shapely.geometry import Point, LineString, box
    from shapely.ops import unary_union
    hx, hy = _hips()
    c = X_FRAME["centre"] / 2
    arms = [LineString([(0, 0), (sx * hx, sy * hy)]).buffer(X_FRAME["arm_width"] / 2, cap_style=2)
            for sx in (1, -1) for sy in (1, -1)]
    tips = [Point(sx * hx, sy * hy).buffer(X_FRAME["tip_radius"]) for sx in (1, -1) for sy in (1, -1)]
    return unary_union([box(-c, -c, c, c)] + arms + tips)


def plate(name, x_cut):
    import trimesh
    shape, th = _plate_shape(name)
    if x_cut:
        shape = shape.intersection(_x_shape())
    return _fix(trimesh.creation.extrude_polygon(shape, th))


def _hips():
    d = json.load(open(os.path.join(HERE, "cad_dims.json")))["hip_span"]
    return d["x"] / 2 * 0.01, d["z"] / 2 * 0.01        # (fore-aft, lateral)


def tibia_plate():
    import trimesh
    from shapely.affinity import translate
    shape, th = _plate_shape("Tibia side plate", normal=2, uv=(0, 1), centre=False)
    b = bm.main_blob(os.path.join(CAD, "Tibia side plate.f3d"))
    c, _, _ = max(r.circles(b), key=lambda k: k[2])            # 8 mm horn hole = knee axis
    # CAD: plate in x-y, thickness along z, long axis y; the narrow (foot) end is at -y
    m = trimesh.creation.extrude_polygon(translate(shape.buffer(0), -c[0] * 0.01, -c[1] * 0.01), th)
    m.apply_translation([0, 0, -th / 2])
    # (x, y, z) -> (-y, z, x): foot end (-y) to +x, plate normal z to y
    T = np.array([[0, -1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    m.apply_transform(T)
    return _fix(m)


def end_effector():
    import trimesh
    b = bm.main_blob(os.path.join(CAD, "end-effector.f3d"))
    v = r.vertices(b) * 0.01
    m = trimesh.convex.convex_hull(v)
    # CAD: long axis y, slot end at +y (y max 1.25 cm), tip at -y; thickness z, width x
    lo, hi = m.bounds
    m.apply_translation([-(lo[0] + hi[0]) / 2, -hi[1], -(lo[2] + hi[2]) / 2])
    T = np.array([[0, -1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    m.apply_transform(T)
    return m


def main():
    os.makedirs(OUT, exist_ok=True)
    parts = {
        "frame_top": (plate("frame top", True), ACRYLIC),
        "frame_base": (plate("frame base", True), ACRYLIC),
        "frame_floor": (plate("frame additional floor", False), ACRYLIC),
        "tibia_plate": (tibia_plate(), ACRYLIC),
        "end_effector": (end_effector(), PLA),
    }
    info = {}
    for name, (m, rho) in parts.items():
        m.export(os.path.join(OUT, name + ".stl"))
        info[name] = dict(volume_cm3=round(m.volume * 1e6, 3), mass_kg=round(m.volume * rho, 4),
                          density=rho, watertight=bool(m.is_watertight),
                          bounds_m=np.round(m.bounds, 4).tolist())
        print(f"{name:13s} vol={m.volume*1e6:6.2f} cm3 mass={m.volume*rho*1000:5.1f} g "
              f"watertight={m.is_watertight} extents(cm)={np.round(m.extents*100, 2)}")
    json.dump(info, open(os.path.join(OUT, "parts.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
