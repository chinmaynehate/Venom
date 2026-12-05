"""High-fidelity *visual* geometry for Venom (no mass, no collision).

The physics model in venom_model.py stays simple (boxes / spheres carrying the masses); this module
builds the meshes that are drawn, and a manifest saying which body each one rides on and where.
Sources:
  * CAD part files (model/cad/*.f3d): frame top / base (plus the corner arms seen in the photos,
    see cad/export_meshes.py), tibia side plates, end-effector (foot clamp), meshed from their
    B-rep faces by cad/brep_mesh.py.
  * Dynamixel AX-12A servos: procedural, from the published 32 x 50 x 40 mm body; horn axis
    12 mm from the horn end (two servos back to back then put their horns 76 mm apart, the
    code's 7.6 cm femur); horn / idler discs, case screws, connectors, label beside the horn.
  * Robotis Bioloid frames (grey plastic) and the leg chain, as in the photos of the robot:
      hip  = hip servo between the plates on each corner arm, horn UP at the arm tip; a U bracket
             on that horn reaches out over the arm tip and down, its two side plates holding the
             femur servo's horn and idler (femur pivot R1 out, 5.5 cm below the yaw horn);
      femur= femur servo and knee servo bolted back to back (both bodies move with the femur);
      tibia= the two CAD side plates clamp the knee servo's horn / idler; CAD foot clamp; balloon.
    Parts on bodies that move relative to each other are kept apart for the joint ranges the
    gaits use (check_clipping.py verifies it).
  * CM-510 controller (the photos show a CM-510): procedural box, buttons, LEDs, switch; size read
    off the photos.  Battery between the plates (photo: dark pack between them), size estimated.
Everything is in metres.  Meshes are written to model/meshes/vis/ by build().
"""
import os, sys, json, math
import numpy as np
import trimesh
from shapely.geometry import Point, box, Polygon
from shapely.ops import unary_union
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "model", "meshes", "vis")
sys.path.insert(0, os.path.join(HERE, "cad"))

# ---- colours (rgba) ----
WHITE = (0.94, 0.94, 0.91, 1)          # laser-cut acrylic
SERVO = (0.09, 0.09, 0.10, 1)          # AX-12A case
HORN = (0.30, 0.31, 0.33, 1)           # horn / idler
METAL = (0.78, 0.78, 0.80, 1)          # screws
LABEL = (0.85, 0.85, 0.83, 1)
FRAME = (0.70, 0.71, 0.73, 1)          # Bioloid plastic frames (grey)
LINK = (0.90, 0.90, 0.88, 1)           # back-to-back servo joiner
PLA = (0.86, 0.15, 0.13, 1)            # printed foot clamp (red)
BALLOON = (0.98, 0.82, 0.10, 1)        # yellow balloon
CTRL = (0.66, 0.68, 0.70, 1)           # CM-510 grey case
CTRL_PANEL = (0.55, 0.57, 0.60, 1)
LED = (0.1, 0.95, 0.3, 1)
RED = (0.85, 0.08, 0.08, 1)
BATTERY = (0.22, 0.17, 0.13, 1)

# ---- AX-12A ----
AX_L, AX_W, AX_D = 0.050, 0.032, 0.040      # long side, along horn axis, depth
AX_AXIS = 0.012                             # horn axis from the horn end
AX_X0, AX_X1 = AX_AXIS - AX_L, AX_AXIS      # body spans x in servo frame (axis at origin, +y horn)
HORN_R, HORN_T = 0.0105, 0.003
IDLER_R = 0.0095

# ---- leg layout (hip frame: x out along the leg, y across, z up, origin on the yaw horn) ----
UB_Y = (AX_W / 2 + HORN_T, AX_W / 2 + HORN_T + 0.002)    # hip U-bracket side plates |y|
UB_H = 0.011                      # U-bracket side plate half-width
UB_T = 0.0025                     # U-bracket top web thickness (sits on the yaw horn, z >= 0)
LINK_Y = (0.0168, 0.0180)         # back-to-back joiner plates |y| (outside the case screws)
TIB_Y = 0.021                     # tibia plate centre |y| (plate 3 mm: 19.5..22.5 mm)
CM510 = (0.092, 0.062, 0.030)     # controller L, W, H (photo estimate)
BATT = (0.070, 0.035, 0.020)


# ------------------------------------------------------------------ geometry helpers
def rrect(x0, x1, y0, y1, r=0.0):
    b = box(x0 + r, y0 + r, x1 - r, y1 - r)
    return b.buffer(r, resolution=8) if r > 0 else box(x0, y0, x1, y1)


def circle(x, y, r, res=24):
    return Point(x, y).buffer(r, resolution=res)


def extrude(poly, axis, lo, hi):
    """Extrude a 2D polygon along a principal axis between lo and hi.
    axis 'z': poly in (x, y);  'y': poly in (x, z);  'x': poly in (y, z)."""
    m = trimesh.creation.extrude_polygon(poly.buffer(0), hi - lo)
    m.apply_translation([0, 0, lo])
    cols = {"z": [0, 1, 2], "y": [0, 2, 1], "x": [1, 2, 0]}[axis]
    T = np.eye(4); T[:3, :3] = np.eye(3)[:, cols]
    m.apply_transform(T)                 # trimesh re-winds faces itself when T mirrors
    return m


def cyl(axis, centre2, r, lo, hi, holes=()):
    p = circle(*centre2, r, 32)
    for h in holes:
        p = p.difference(h)
    return extrude(p, axis, lo, hi)


def cat(*ms):
    return trimesh.util.concatenate([m for m in ms if m is not None])


# ------------------------------------------------------------------ parts
def ax12_case():
    """Servo frame: horn axis = +y through the origin, body along -x, depth along z."""
    return extrude(rrect(AX_X0, AX_X1, -AX_D / 2, AX_D / 2, 0.003), "y", -AX_W / 2, AX_W / 2)


def ax12_details():
    """Screw heads on both big faces, connector ports on the back end."""
    parts = []
    for sy in (1, -1):
        lo, hi = (AX_W / 2, AX_W / 2 + 0.0006) if sy > 0 else (-AX_W / 2 - 0.0006, -AX_W / 2)
        for x in (AX_X0 + 0.004, AX_X1 - 0.004 - 0.018):
            for z in (-0.016, 0.016):
                parts.append(cyl("y", (x, z), 0.0013, lo, hi))
    for y0, y1 in ((-0.0125, -0.0035), (0.0035, 0.0125)):
        parts.append(extrude(rrect(y0, y1, -0.004, 0.004, 0.0005), "x", AX_X0 - 0.0025, AX_X0))
    return cat(*parts)


def ax12_label():
    """'DYNAMIXEL AX-12A' sticker on the horn face, beside the horn (as in the top-view photo)."""
    return extrude(rrect(AX_X0 + 0.007, -HORN_R - 0.002, -0.012, 0.012, 0.001), "y", AX_W / 2, AX_W / 2 + 0.0003)


def ax12_horn():
    """Horn (+y) and idler (-y) discs: they turn with the output, so they ride on the output body."""
    holes = [circle(0.008 * math.cos(a), 0.008 * math.sin(a), 0.0008, 12)
             for a in np.radians([45, 135, 225, 315])] + [circle(0, 0, 0.0015, 12)]
    horn = cyl("y", (0, 0), HORN_R, AX_W / 2, AX_W / 2 + HORN_T, holes)
    idler = cyl("y", (0, 0), IDLER_R, -AX_W / 2 - HORN_T, -AX_W / 2, [circle(0, 0, 0.002, 12)])
    return cat(horn, idler)


def yaw_horn(lo):
    """Hip servo horn: from the servo's top face (z = lo) up to the hip frame origin."""
    holes = [circle(0.008 * math.cos(a), 0.008 * math.sin(a), 0.0008, 12)
             for a in np.radians([45, 135, 225, 315])]
    return cyl("z", (0, 0), HORN_R, lo, 0.0, holes)


def hip_bracket(r1, drop):
    """U bracket: top web bolted on the yaw horn, out over the arm tip, two side plates down to
    the femur servo's horn / idler at (r1, ., -drop)."""
    # the web stops short of the femur axis: past it the raised femur (knee servo end) swings up
    # through z = 0; the side plates alone carry on out over the femur axis
    web = unary_union([circle(0, 0, 0.012, 32), rrect(0, r1 - 0.004, -UB_Y[1], UB_Y[1], 0.002)])
    for a in np.radians([45, 135, 225, 315]):
        web = web.difference(circle(0.008 * math.cos(a), 0.008 * math.sin(a), 0.0009, 12))
    web = web.difference(circle(0, 0, 0.003, 16))
    side = unary_union([rrect(r1 - UB_H, r1 + UB_H, -drop, UB_T, 0.001), circle(r1, -drop, UB_H, 32)])
    side = side.difference(circle(r1, -drop, 0.003, 16))
    for a in np.radians([45, 135, 225, 315]):
        side = side.difference(circle(r1 + 0.008 * math.cos(a), -drop + 0.008 * math.sin(a), 0.0009, 12))
    side = side.difference(rrect(r1 - 0.006, r1 + 0.006, -drop + 0.016, -0.008, 0.003))   # lightening window
    return cat(extrude(web, "z", 0.0, UB_T),
               extrude(side, "y", UB_Y[0], UB_Y[1]), extrude(side, "y", -UB_Y[1], -UB_Y[0]))


def servo_link(x_mid):
    """Joiner plates bolting the femur and knee servos back to back (femur frame)."""
    plate = rrect(x_mid - 0.012, x_mid + 0.012, -0.013, 0.013, 0.002)
    for dx in (-0.007, 0.007):
        for z in (-0.008, 0.008):
            plate = plate.difference(circle(x_mid + dx, z, 0.0011, 12))
    return cat(extrude(plate, "y", LINK_Y[0], LINK_Y[1]), extrude(plate, "y", -LINK_Y[1], -LINK_Y[0]))


def controller():
    """CM-510-like controller box, base at z = 0, centred, long side along x."""
    L, W, H = CM510
    return extrude(rrect(-L / 2, L / 2, -W / 2, W / 2, 0.006), "z", 0, H)


def controller_panel():
    L, W, H = CM510
    panel = extrude(rrect(-L / 2 + 0.006, L / 2 - 0.030, -W / 2 + 0.006, W / 2 - 0.006, 0.004), "z", H, H + 0.0006)
    cx = -0.012                                           # direction-pad cross of round buttons
    buttons = [cyl("z", (cx + dx, dy), 0.0032, H, H + 0.0018)
               for dx, dy in ((0, 0), (0.010, 0), (-0.010, 0), (0, 0.010), (0, -0.010))]
    switch = extrude(rrect(-L / 2 + 0.010, -L / 2 + 0.022, -0.018, -0.008, 0.001), "z", H, H + 0.002)
    ports = [extrude(rrect(y - 0.004, y + 0.004, 0.006, 0.016, 0.0005), "x", L / 2, L / 2 + 0.0006)
             for y in (-0.018, -0.006, 0.006, 0.018)]
    return cat(panel, *buttons, switch, *ports)


def controller_leds():
    L, W, H = CM510
    return cat(*[extrude(rrect(x - 0.0025, x + 0.0025, y - 0.0012, y + 0.0012, 0.0005), "z", H, H + 0.0008)
                 for x in (L / 2 - 0.022, L / 2 - 0.012) for y in (-0.012, -0.004, 0.004, 0.012)])


def controller_start():
    L, W, H = CM510
    return cyl("z", (L / 2 - 0.017, W / 2 - 0.012), 0.0035, H, H + 0.002)


def battery():
    L, W, H = BATT
    return extrude(rrect(-L / 2, L / 2, -W / 2, W / 2, 0.003), "z", 0, H)


# ------------------------------------------------------------------ CAD parts
def cad_tibia_plate():
    import export_meshes as em
    return em.tibia_plate()


def cad_foot_clamp():
    """End-effector, leg frame: tip at x = 0, tines towards -x, width across y, centred in z."""
    import brep_mesh as bm
    m = bm.slab_mesh(bm.main_blob(os.path.join(HERE, "..", "model", "cad", "end-effector.f3d")), axes=(2,))
    T = np.eye(4); T[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]   # CAD (x, y, z) -> (y, -x, z)
    m.apply_transform(T)
    lo, hi = m.bounds
    m.apply_translation([-hi[0], -(lo[1] + hi[1]) / 2, -0.003])     # main body (CAD z 0..6 mm) centred
    return m


def cad_plate(name, arms, top=False):
    import export_meshes as em
    return em.plate(name, arms, top)


# ------------------------------------------------------------------ build + manifest
PARTS = {}


def build(force=False):
    """Write every visual mesh to model/meshes/vis/<name>.stl (cached)."""
    import venom_model as vm
    os.makedirs(OUT, exist_ok=True)
    defs = {
        "ax12_case": (ax12_case, SERVO), "ax12_details": (ax12_details, METAL), "ax12_label": (ax12_label, LABEL),
        "ax12_horn": (ax12_horn, HORN), "yaw_horn": (lambda: yaw_horn(vm.HIP_SERVO_TOP), HORN),
        "hip_bracket": (lambda: hip_bracket(vm.R1, vm.HIP_DROP_PHYS), FRAME),
        "servo_link": (lambda: servo_link(-AX_X0), LINK),        # femur servo end = knee servo end
        "tibia_plate": (cad_tibia_plate, WHITE), "foot_clamp": (cad_foot_clamp, PLA),
        "frame_top": (lambda: cad_plate("frame top", True, top=True), WHITE),
        "frame_base": (lambda: cad_plate("frame base", True), WHITE),
        "controller": (controller, CTRL), "controller_panel": (controller_panel, CTRL_PANEL),
        "controller_leds": (controller_leds, LED), "controller_start": (controller_start, RED),
        "battery": (battery, BATTERY),
    }
    for name, (fn, rgba) in defs.items():
        path = os.path.join(OUT, name + ".stl")
        if force or not os.path.exists(path):
            fn().export(path)
        PARTS[name] = rgba
    for f in os.listdir(OUT):                       # drop meshes of parts that no longer exist
        if f.endswith(".stl") and f[:-4] not in defs:
            os.remove(os.path.join(OUT, f))
    return PARTS


def _q(*rots):
    """MuJoCo quaternion (w x y z) of extrinsic rotations given as (axis, degrees) applied in order."""
    r = Rot.identity()
    for ax, deg in rots:
        r = Rot.from_euler(ax, deg, degrees=True) * r
    x, y, z, w = r.as_quat()
    return (w, x, y, z)


SERVO_MESHES = ("ax12_case", "ax12_details", "ax12_label")


def manifest(electronics_xy=(0.0, 0.0)):
    """[(body, mesh, pos, quat, rgba)] for every visual geom."""
    import venom_model as vm
    rgba = build()
    I = (1, 0, 0, 0)
    out = []
    add = lambda body, mesh, pos, quat=I: out.append((body, mesh, tuple(pos), tuple(quat), rgba[mesh]))
    # trunk (frame origin on the yaw horns' top face; plates below it)
    add("trunk", "frame_base", (0, 0, vm.Z_BASE))
    add("trunk", "frame_top", (0, 0, vm.Z_TOP))
    ex, ey = electronics_xy
    for mname in ("controller", "controller_panel", "controller_leds", "controller_start"):
        add("trunk", mname, (ex, ey, vm.Z_TOP + vm.PLATE[2]))
    add("trunk", "battery", (ex, ey, vm.BATTERY_Z - BATT[2] / 2))
    for n in vm.LEG_NAMES:
        hx, hy, yaw = vm.LEG_MOUNT[n]
        q = _q(("x", 90), ("z", yaw))                        # horn up, body along the arm, inward
        for mname in SERVO_MESHES:
            add("trunk", mname, (hx, hy, vm.HIP_SERVO_TOP - AX_W / 2), q)
    # legs
    flip = _q(("z", 180))
    for n in vm.LEG_NAMES:
        add(f"hip_{n}", "yaw_horn", (0, 0, 0))
        add(f"hip_{n}", "hip_bracket", (0, 0, 0))
        add(f"hip_{n}", "ax12_horn", (vm.R1, 0, -vm.HIP_DROP_PHYS), flip)       # femur servo horn: fixed to the U
        for mname in SERVO_MESHES:                                         # femur servo: body runs out along the femur
            add(f"femur_{n}", mname, (0, 0, 0), flip)
        add(f"femur_{n}", "servo_link", (0, 0, 0))
        for mname in SERVO_MESHES:                                         # knee servo, back to back with it
            add(f"femur_{n}", mname, (vm.L_FEMUR, 0, 0))
        add(f"tibia_{n}", "ax12_horn", (0, 0, 0))
        add(f"tibia_{n}", "tibia_plate", (0, TIB_Y, 0))
        add(f"tibia_{n}", "tibia_plate", (0, -TIB_Y, 0))
        add(f"tibia_{n}", "foot_clamp", (vm.L_TIBIA - 0.001, 0, 0))   # tines cup the balloon: the valley touches its top
    return out


if __name__ == "__main__":
    build(force=True)
    for name in sorted(os.listdir(OUT)):
        m = trimesh.load(os.path.join(OUT, name))
        print(f"{name:22s} faces={len(m.faces):6d} watertight={m.is_watertight} vol={m.volume*1e9:8.0f} mm3 extents(mm)={np.round(m.extents*1000, 1)}")
