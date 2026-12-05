"""MuJoCo model of Venom (12-DOF sprawling quadruped), dimensioned from the CAD files.

Units SI (metres, kg); the robot code works in cm (CM converts).  Leg->corner assignment:
A=front-left, B=rear-left, C=rear-right, D=front-right.
  Evidence (not stated anywhere in the repo): of all 24 assignments, only this one and its mirror
  image make the coded creep gait (swing order A,C,D,B) statically stable - CoM margin +1.6 cm at
  the body centre vs -1.6 cm for the others, which tip over; it also keeps the trot diagonals
  (A+C, B+D) diagonal, and puts A,B on one PCA9685 board (kit2) and C,D on the other (kit1),
  i.e. one board per body side.  Left/right (vs its mirror) is a free choice: the robot walks the
  same, mirrored.

Sources: venom/sim/cad/cad_dims.json (extracted from model/cad/*.f3d by cad/extract_dims.py):
  * frame plates 15.4 x 16.13 cm, 3 mm thick.  The built robot (photos) adds an arm at each
    corner along the diagonal, with the hip servo lying on it, horn up at the tip: hips 22.5 x
    23.2 cm apart (cad/export_meshes.py FRAME_ARMS; photo estimate, ~23 cm measured off the side
    view against the 17 cm tibia plates).  The wide side is the front (confirmed by the team).
  * link lengths and hip drop come from the code's linkLength = [5.5, 0, 7.6, 16.3] cm.
  * servo mass/size/torque: servo_spec.py (Dynamixel AX-12A).
Photos of the real robot (Robotis Bioloid parts: AX-12A servos, CM-510 controller, Bioloid
brackets) give the frame arms, the diagonal legs, the hip U-bracket (offset R1) and the femur:
femur and knee servos bolted back to back (their horns 7.6 cm apart = the code's femur length).
Inertial geometry: model/meshes/*.stl, exported from the CAD part files by cad/export_meshes.py
(frame top/base/floor, tibia side plates, end-effector), plus boxes for servos and brackets.
Visual geometry (massless, detailed): visual_parts.py; check_clipping.py checks it never
interpenetrates while walking.  Their masses are
CAD volume x density (model/meshes/parts.json); MuJoCo takes their inertia from the meshes.  Each
tibia is two CAD side plates clamping the knee servo's horn and idler (the 8 mm horn hole is the
knee axis).  There is no assembly file, so how the parts stack is read off the photos.
ESTIMATES (no exact source): R1 (4.5 cm), leg angle (45 deg), plate stacking height, arm length /
width, floor-plate placement, controller size, battery size and mass, Bioloid bracket masses.
Check: in the commanded poses the coded creep keeps the whole-body CoM inside the 3-foot support
triangle before every swing (about +2 cm), as observed on the real robot; other leg layouts do
not.  In physics, the creep gait used to lift leg B straight after a body shift with no
sleep (every other swing has 0.1 s), so B left the ground before the body had shifted over
and the robot tipped onto the A-C diagonal and crabbed sideways.  The 0.1 s pause added there
fixes it: creep now walks straight with < 1 deg tilt.

LEG DIRECTION: from the photo in the README the legs radiate diagonally from the four corner arms
(X / spider layout), so each leg frame's x axis points ~45deg off the body axes along the
corner diagonal (yaw = +-45 front, +-135 rear).  45deg is read off a perspective photo - an estimate.

Per-leg frame used by kinematics.getInverse: x outward, y FORWARD, z up, origin at the hip-yaw
axis on top of the yaw horn (just above the top plate); the femur pivot sits 5.5 cm below it.
The trunk frame shares that origin height (plates below it, see Z_TOP / Z_BASE).  The gait code
treats +y as forward on every leg, so left/right legs are mirror images: right legs use the
leg-frame yaw as is, left legs use it with the yaw joint axis flipped (-z).
Joint angles follow getInverse: hip = yaw about +z; femur and knee angles are measured from the
radial axis towards +z (rotation about -y); the knee angle is relative to the femur and the
servo value is knee+90, so the joint angle is th3 - 90.
"""
import json, os
import numpy as np
from . import servo_spec as sv

CM = 0.01
_DIMS = json.load(open(os.path.join(os.path.dirname(__file__), "cad", "cad_dims.json")))

L_HIP_DROP, L_FEMUR, L_TIBIA = 0.055, 0.076, 0.163
# The code's l1 (L_HIP_DROP) is the drop from its leg-frame origin to the femur axis.  In the photos the femur
# servo sits near plate level, only ~3.5 cm below the hip horn, so the leg frame's origin is taken HIP_RISE
# above the horn face: the kinematics (angles, foot targets) are exactly the code's, and the model matches the
# photos.  The body then stands HIP_RISE lower for the same foot targets.
HIP_RISE = 0.020
HIP_DROP_PHYS = L_HIP_DROP - HIP_RISE            # horn face -> femur axis, as built
START_Z = 0.19 - HIP_RISE                        # trunk height when standing
# Radial offset hip-yaw axis -> femur axis. The code's IK assumes 0 (linkLength[1] = 0), but the
# photos show a Bioloid U-bracket between the hip-yaw horn and the femur servo.  The IK does not
# know about it, so on the real robot every foot lands R1 further out than commanded.
R1 = 0.045                   # m - photo estimate: the U bracket reaches past the arm tip, so the
                             # femur servo swings clear of the plates (3 cm would hit the base)
LEG_NAMES = ["A", "B", "C", "D"]
ASSETS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "model", "meshes")
# Hips at the tips of the corner arms (cad/export_meshes.py, photo estimate): 22.5 x 23.2 cm.
_FRAME = json.load(open(os.path.join(ASSETS, "frame.json")))
HIP_X = _FRAME["hip_x"]                          # fore-aft half-spacing
HIP_Y = _FRAME["hip_y"]                          # lateral half-spacing (the wide side)
LEG_MOUNT = {                                    # (hip x, hip y, leg-frame yaw deg)
    "A": (+HIP_X, +HIP_Y, +45), "B": (-HIP_X, +HIP_Y, +135),     # front-left, rear-left
    "C": (-HIP_X, -HIP_Y, -135), "D": (+HIP_X, -HIP_Y, -45),     # rear-right, front-right
}
PLATE = (_DIMS["frame_plate"]["x"] * CM, _DIMS["frame_plate"]["z"] * CM, _DIMS["frame_plate"]["thickness"] * CM)
_PARTS = json.load(open(os.path.join(ASSETS, "parts.json")))     # cad/export_meshes.py
PART_MASS = {k: v["mass_kg"] for k, v in _PARTS.items()}        # CAD volume x density
# Trunk frame: origin on the top face of the hip-yaw horns (the leg frames' origin), which poke
# up through the top plate; the hip U-brackets sit on them, just above the plate.
SANDWICH = sv.BODY[2]        # base plate underside -> top plate underside: 4 cm
Z_TOP = -(PLATE[2] + 0.0005)                 # top plate underside (horn face 0.5 mm proud of it)
Z_BASE = Z_TOP - SANDWICH                    # base plate underside
HIP_SERVO_TOP = Z_TOP - 0.0007               # hip servo horn face, just under the top plate
FLOOR_Z = Z_BASE + PLATE[2] + 0.012          # 'additional floor' plate: not in the photos; mass
                                             # only, between the plates (estimate)
# Electronics: CM-510 controller on the top plate (51.3 g, ROBOTIS e-manual; size from the photos),
# battery between the plates (size and mass estimates).
CONTROLLER = dict(size=(0.092, 0.062, 0.030), mass=0.0513)
BATTERY = dict(size=(0.070, 0.035, 0.020), mass=0.090)
BATTERY_Z = Z_BASE + PLATE[2] + 0.004 + BATTERY["size"][2] / 2
ELECTRONICS_MASS = CONTROLLER["mass"] + BATTERY["mass"]
# Bioloid plastic frames + screws per link (estimate): hip U-bracket, femur joiner plates
MASS_HIP_LINK, MASS_FEMUR_LINK = 0.015, 0.008
FOOT_R, FOOT_MASS = 0.012, 0.008
# Feet: a small rubber balloon over the end-effector ball (as on the robot) for grip.
#   * latex on a smooth floor: sliding mu ~1.5 (estimate; rubber on tile/table is ~1-2)
#   * the balloon squashes into a ~1-2 cm contact patch, so it resists twisting and rolling
#     far more than a hard ball: torsional / rolling friction raised accordingly
#   * soft contact: ~10 ms time constant, critically damped -> a few mm of squash under load
import os as _os
FOOT_MU = float(_os.environ.get("VENOM_FOOT_MU", "1.5"))     # sensitivity studies override the sliding friction (default: as built)
FOOT_FRICTION = f"{FOOT_MU:g} 0.03 0.003"
FOOT_SOLREF, FOOT_SOLIMP = "0.01 1", "0.8 0.95 0.004"
# Foot contacts are reported from 2 mm away (margin) but only push once touching (gap = margin):
# physics is unchanged, and the sim can count a foot as "down" on any surface (floor or ramp).
C_BALLOON = ".98 .82 .1 1"           # yellow, as on the robot
# Friction solver.  MuJoCo's default (pyramidal cone, impratio 1) makes friction soft: a foot
# under a steady sideways load creeps slowly even far below its friction limit (on a 10 deg ramp
# the feet slid ~43 cm downhill per minute, with mu = 1.5 against the 0.18 the slope needs).
# An elliptic cone with a high impratio makes friction stiff, and the noslip pass removes what
# creep is left, so planted feet stay put unless the friction limit is really exceeded.
CONTACT_OPTIONS = 'cone="elliptic" impratio="10" noslip_iterations="5"'
# AX-12A: the horn axis sits ~12 mm from one end of the 50 mm body (so two servos bolted back to
# back put their horns 76 mm apart: the code's 7.6 cm femur), and the body centre is 13 mm from
# the axis along its long side.  The horn axis is along the 32 mm side.
SERVO_AXIS_OFF = sv.BODY[0] / 2 - 0.012
TIBIA_GAP = 0.021   # tibia plate centres: either side of the knee horn/idler (visual_parts.TIB_Y)
END_EFFECTOR_LEN = 0.0454

# Two layers per body:
#   PHYS - simple hidden geoms (group 3) that carry the mass/inertia (boxes, and the CAD meshes
#          for plates and feet); only the foot spheres and the base plate collide.
#   VIS  - detailed meshes from visual_parts.py (group 1/2), massless and collision-free.
PHYS = 'contype="0" conaffinity="0" group="3"'
VIS = 'contype="0" conaffinity="0" group="1" mass="0"'


def is_left(n):
    return LEG_MOUNT[n][2] > 0


def leg_to_trunk(n, x, y, z):
    """Leg-frame point (x outward, y forward, z up; metres) -> trunk frame."""
    hx, hy, yaw = LEG_MOUNT[n]
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    y = -y if is_left(n) else y                  # left legs are mirrored (left-handed leg frame)
    return np.array([hx + c * x - s * y, hy + s * x + c * y, z + HIP_RISE])


def _box(pos, half, mass, euler=None):
    e = f' euler="0 0 {euler}"' if euler is not None else ""
    return (f'<geom type="box" pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}"{e} '
            f'size="{half[0]:.5f} {half[1]:.5f} {half[2]:.5f}" mass="{mass}" {PHYS}/>')


def _servo_box(x, z):
    """AX-12A lying along the link, horn axis (along y) at (x, ., z), body towards -x."""
    L, W, D = (d / 2 for d in sv.BODY)       # 50 long, 32 along the horn axis, 40 deep
    return _box((x - SERVO_AXIS_OFF, 0, z), (L, W, D), sv.MASS)


def _visuals(electronics_xy):
    """body name -> XML of its visual mesh geoms; plus the mesh asset XML."""
    from . import visual_parts as vp
    out, names = {}, set()
    for body, mesh, pos, quat, rgba in vp.manifest(electronics_xy):
        names.add(mesh)
        grp = 2 if mesh in ("ax12_details", "ax12_label", "controller_led") else 1
        vis = VIS.replace('group="1"', f'group="{grp}"')
        out.setdefault(body, []).append(
            f'<geom type="mesh" mesh="v_{mesh}" pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}" '
            f'quat="{quat[0]:.6f} {quat[1]:.6f} {quat[2]:.6f} {quat[3]:.6f}" '
            f'rgba="{rgba[0]} {rgba[1]} {rgba[2]} {rgba[3]}" {vis}/>')
    assets = "".join(f'\n    <mesh name="v_{m}" file="vis/{m}.stl"/>' for m in sorted(names))
    return {k: "\n      ".join(v) for k, v in out.items()}, assets


def _leg_xml(n, vis):
    hx, hy, yaw = LEG_MOUNT[n]
    yaw_axis = "0 0 -1" if is_left(n) else "0 0 1"
    ee_x = L_TIBIA - END_EFFECTOR_LEN
    # hip: yaw horn on top of the top plate -> U bracket out over the arm tip and down to the
    #      femur servo's horn / idler, R1 out and L_HIP_DROP down.
    # femur: femur servo + knee servo bolted back to back (both bodies on the femur link).
    # tibia: two CAD tibia plates clamp the knee horn/idler; CAD end-effector + balloon foot.
    tib = TIBIA_GAP
    return f"""
    <body name="hip_{n}" pos="{hx} {hy} 0" euler="0 0 {yaw}">
      <joint name="yaw_{n}" type="hinge" axis="{yaw_axis}" range="-90 90" damping="0.05" armature="{sv.ARMATURE}"/>
      {_box((R1 * 0.75, 0, -HIP_DROP_PHYS / 2), (0.016, 0.02, HIP_DROP_PHYS / 2), MASS_HIP_LINK)}
      {vis[f"hip_{n}"]}
      <body name="femur_{n}" pos="{R1} 0 {-HIP_DROP_PHYS}">
        <joint name="femur_{n}" type="hinge" axis="0 -1 0" range="-100 120" damping="0.05" armature="{sv.ARMATURE}"/>
        {_box((L_FEMUR / 2, 0, 0), (0.012, 0.018, 0.013), MASS_FEMUR_LINK)}
        {_box((SERVO_AXIS_OFF, 0, 0), (sv.BODY[0] / 2, sv.BODY[1] / 2, sv.BODY[2] / 2), sv.MASS)}
        {_servo_box(L_FEMUR, 0)}
        {vis[f"femur_{n}"]}
        <body name="tibia_{n}" pos="{L_FEMUR} 0 0">
          <joint name="knee_{n}" type="hinge" axis="0 -1 0" range="-150 60" damping="0.05" armature="{sv.ARMATURE}"/>
          <geom type="mesh" mesh="tibia_plate" pos="0 {tib} 0" mass="{PART_MASS['tibia_plate']}" {PHYS}/>
          <geom type="mesh" mesh="tibia_plate" pos="0 {-tib} 0" mass="{PART_MASS['tibia_plate']}" {PHYS}/>
          <geom type="mesh" mesh="end_effector" pos="{ee_x} 0 0" mass="{PART_MASS['end_effector']}" {PHYS}/>
          {vis[f"tibia_{n}"]}
          <geom name="foot_{n}" type="sphere" pos="{L_TIBIA} 0 0" size="{FOOT_R}" mass="{FOOT_MASS}"
                friction="{FOOT_FRICTION}" solref="{FOOT_SOLREF}" solimp="{FOOT_SOLIMP}" priority="1"
                condim="6" contype="1" conaffinity="1" margin="0.002" gap="0.002" rgba="{C_BALLOON}"/>
          <site name="tip_{n}" pos="{L_TIBIA} 0 0" size="0.004" group="4"/>
        </body>
      </body>
    </body>"""


def _hip_servo(n):
    """Hip-yaw servo between the plates on the corner arm: horn up at the tip, body running inward."""
    hx, hy, yaw = LEG_MOUNT[n]
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    L, W, D = (d / 2 for d in sv.BODY)
    return _box((hx - c * SERVO_AXIS_OFF, hy - s * SERVO_AXIS_OFF, HIP_SERVO_TOP - W), (L, D, W), sv.MASS, yaw)


ROUGH_RES = 0.01          # m per heightfield sample
ROUGH_WIDTH = 1.2         # m across (y) the rough patch


def rough_heights(amp, seed, length, width=ROUGH_WIDTH, res=ROUGH_RES):
    """Bumpy ground: random smooth mounds (radius 3-8 cm, height 30-100 % of amp metres) packed
    about one per 8 x 8 cm, faded to zero over the patch's first and last 8 cm and its
    sides, so it starts flush with the floor.  Rows run along y, columns along x."""
    rng = np.random.default_rng(seed)
    nx, ny = int(round(length / res)) + 1, int(round(width / res)) + 1
    x = np.linspace(0, length, nx)[None, :]; y = np.linspace(-width / 2, width / 2, ny)[:, None]
    h = np.zeros((ny, nx))
    for _ in range(int(length * width / 0.08 ** 2)):
        cx, cy = rng.uniform(0, length), rng.uniform(-width / 2, width / 2)
        r, a = rng.uniform(0.03, 0.08), rng.uniform(0.3, 1.0) * amp
        h = np.maximum(h, a * np.exp(-((x - cx) ** 2 + (y - cy) ** 2) / (2 * (r / 2) ** 2)))
    ramp = lambda d: np.clip(d / 0.08, 0, 1)
    h *= ramp(x) * ramp(length - x) * ramp(width / 2 - abs(y))
    return h


ROUGH_STYLES = ("bumps", "blocks", "stairs", "hill")


def blocks_heights(amp, seed, length, width=ROUGH_WIDTH, res=ROUGH_RES):
    """Rubble: an irregular grid of flat-topped blocks (6-14 cm sides) of random height
    0..amp, with sharp edges; the first 8 cm of the patch is flat."""
    rng = np.random.default_rng(seed)
    nx, ny = int(round(length / res)) + 1, int(round(width / res)) + 1
    def cuts(n):
        c = [0]
        while c[-1] < n:
            c.append(c[-1] + int(rng.integers(6, 15)))
        return c
    h = np.zeros((ny, nx))
    cx, cy = cuts(nx), cuts(ny)
    for i0, i1 in zip(cy, cy[1:]):
        for j0, j1 in zip(cx, cx[1:]):
            h[i0:i1, j0:j1] = rng.uniform(0, amp)
    h[:, :8] = 0
    return h


def stairs_heights(rise, length, width=ROUGH_WIDTH, res=ROUGH_RES, tread=0.25, flights=None):
    """Stairs up along +x: steps of `rise` m every `tread` m from 5 cm into the patch, and a
    flat landing for the last 40 cm."""
    nx, ny = int(round(length / res)) + 1, int(round(width / res)) + 1
    x = np.linspace(0, length, nx)
    n = np.clip(np.floor((x - 0.05) / tread) + 1, 0, None)
    n = np.minimum(n, np.floor((length - 0.40 - 0.05) / tread) + 1)
    return np.tile(n * rise, (ny, 1))


def terrain_heights(style, amp, seed, length, slope=0.0):
    """Height map (rows along y, columns along x) for a rough patch.  'hill' = smooth bumps of
    `amp` on a ramp of `slope` degrees that rises over the whole patch."""
    if style == "bumps":
        return rough_heights(amp, seed, length)
    if style == "blocks":
        return blocks_heights(amp, seed, length)
    if style == "stairs":
        return stairs_heights(amp, length)
    if style == "hill":
        h = rough_heights(amp, seed, length)
        x = np.linspace(0, length, h.shape[1])[None, :]
        return h + x * np.tan(np.radians(slope))
    raise ValueError(style)


GRAVEL_SIZE = 4.0          # m, square gravel field centred on the start


def gravel_heights(amp, seed, size=GRAVEL_SIZE, res=ROUGH_RES, pad=0.30):
    """Gravel and stones over a size x size field centred on the robot's start: a dense layer of
    pebbles (1.5-2.5 cm radius, 10-30 % of amp), stones (2.5-5 cm, 30-70 %) about one per
    10 x 10 cm, and rocks (6-12 cm, 80-100 %) about one per 35 x 35 cm, each a rounded
    half-ellipsoid at a random angle.  amp = the tallest rock (m).  A flat pad of radius `pad`
    around the start fades into the gravel, and the field's edges fade to the floor."""
    rng = np.random.default_rng(seed)
    n = int(round(size / res)) + 1
    c = np.linspace(-size / 2, size / 2, n)
    h = np.zeros((n, n))
    def stone(cx, cy, rx, ry, a, ang):
        r = max(rx, ry)
        i0, i1 = np.searchsorted(c, [cy - r, cy + r]); j0, j1 = np.searchsorted(c, [cx - r, cx + r])
        if i1 <= i0 or j1 <= j0:
            return
        dx = c[None, j0:j1] - cx; dy = c[i0:i1, None] - cy
        u = (dx * np.cos(ang) + dy * np.sin(ang)) / rx; v = (-dx * np.sin(ang) + dy * np.cos(ang)) / ry
        q = 1 - u * u - v * v
        np.maximum(h[i0:i1, j0:j1], a * np.sqrt(np.clip(q, 0, None)), out=h[i0:i1, j0:j1])
    area = size * size
    for count, rr, aa in ((area / 0.03 ** 2, (0.015, 0.025), (0.10, 0.30)),
                          (area / 0.10 ** 2, (0.025, 0.05), (0.30, 0.70)),
                          (area / 0.35 ** 2, (0.06, 0.12), (0.80, 1.00))):
        for _ in range(int(count)):
            r = rng.uniform(*rr)
            stone(rng.uniform(-size / 2, size / 2), rng.uniform(-size / 2, size / 2),
                  r, r * rng.uniform(0.6, 1.0), amp * rng.uniform(*aa), rng.uniform(0, np.pi))
    d = np.hypot(c[None, :], c[:, None])
    edge = np.minimum(size / 2 - np.abs(c)[None, :], size / 2 - np.abs(c)[:, None])
    h *= np.clip((d - pad) / 0.10, 0, 1) * np.clip(edge / 0.10, 0, 1)
    return h


def _rough_spec(terrain):
    """("rough", height m, seed, start_x, length[, style[, slope deg]])"""
    _, amp, seed, x0, length, *rest = terrain
    style = rest[0] if rest else "bumps"
    slope = rest[1] if len(rest) > 1 else 0.0
    return amp, seed, x0, length, style, slope


def _terrain_assets(terrain):
    if not terrain or terrain[0] not in ("rough", "gravel"):
        return ""
    if terrain[0] == "gravel":
        _, amp, seed = terrain
        h = gravel_heights(amp, seed)
        length = width = GRAVEL_SIZE
    else:
        amp, seed, x0, length, style, slope = _rough_spec(terrain)
        h = terrain_heights(style, amp, seed, length, slope)
        width = ROUGH_WIDTH
    # the patch sits 1 mm below the floor (its flat parts would z-fight with it): store h + 1 mm
    top = h.max() + 0.001
    elev = " ".join(f"{v:.4f}" for v in ((h + 0.001) / top).ravel())
    return (f'\n    <hfield name="rough" nrow="{h.shape[0]}" ncol="{h.shape[1]}" '
            f'size="{length / 2} {width / 2} {top:.5f} 0.01" elevation="{elev}"/>'
            '\n    <texture name="rough" type="2d" builtin="checker" rgb1=".58 .55 .5" rgb2=".5 .47 .42" width="256" height="256"/>'
            f'\n    <material name="rough" texture="rough" texrepeat="{length * 8:g} {width * 8:g}" reflectance=".02"/>')


def _terrain_xml(terrain):
    """Optional terrain, ahead of the robot along +x (the walking direction):
      ("ramp", slope_deg, start_x m, length m): a ramp up, then a flat top 1 m long
      ("rough", height m, seed, start_x m, length m[, style[, slope deg]]): a heightfield
          patch ROUGH_WIDTH wide; style (terrain_heights) = bumps (smooth mounds, the
          default) | blocks (sharp-edged rubble) | stairs (height = step rise) | hill
          (bumps on a ramp of `slope` deg)
      ("gravel", tallest rock m, seed): a GRAVEL_SIZE square field of gravel, stones and
          rocks all round the start (gravel_heights), to drive around on."""
    if not terrain:
        return ""
    if terrain[0] == "gravel":
        return ('\n    <geom name="rough" type="hfield" hfield="rough" pos="0 0 -0.001" '
                'friction="1 .005 .0001" contype="1" conaffinity="1" material="rough"/>')
    if terrain[0] == "rough":
        amp, seed, x0, length, style, slope = _rough_spec(terrain)
        return (f'\n    <geom name="rough" type="hfield" hfield="rough" pos="{x0 + length / 2:.4f} 0 -0.001" '
                'friction="1 .005 .0001" contype="1" conaffinity="1" material="rough"/>')
    kind, deg, x0, length = terrain
    assert kind == "ramp"
    a = np.radians(deg); u = np.array([np.cos(a), 0, np.sin(a)]); nrm = np.array([-np.sin(a), 0, np.cos(a)])
    th = 0.05                                             # slab half-thickness
    c = np.array([x0, 0, 0]) + u * length / 2 - nrm * th
    top = length * np.sin(a); x1 = x0 + length * np.cos(a)
    attrs = 'friction="1 .005 .0001" contype="1" conaffinity="1" material="ramp"'
    return (f'\n    <geom name="ramp" type="box" pos="{c[0]:.5f} 0 {c[2]:.5f}" euler="0 {-deg} 0" '
            f'size="{length/2} 3 {th}" {attrs}/>'
            f'\n    <geom name="ramp_top" type="box" pos="{x1 + 0.5:.5f} 0 {top - th:.5f}" '
            f'size="0.5 3 {th}" {attrs}/>')


def make_xml(start_height=START_Z, electronics_xy=(0.0, 0.0), terrain=None, meshdir=ASSETS, payload_kg=0.0):
    """MJCF of the robot on the floor (+ terrain).  meshdir: where the STLs are (export_model.py
    writes a copy with a relative one)."""
    vis, vis_assets = _visuals(electronics_xy)
    legs = "".join(_leg_xml(n, vis) for n in LEG_NAMES)
    acts = "".join(
        f'<position name="{j}_{n}" joint="{j}_{n}" kp="{sv.KP}" kv="{sv.KV}" '
        f'forcerange="-{sv.STALL_TORQUE} {sv.STALL_TORQUE}"/>\n    '
        for n in LEG_NAMES for j in ("yaw", "femur", "knee"))
    px, py, pt = PLATE
    hip_servos = "\n      ".join(_hip_servo(n) for n in LEG_NAMES)
    ex, ey = electronics_xy
    cs, bs = CONTROLLER["size"], BATTERY["size"]
    # virtual payload: a box above the controller (the Jetson, a second battery and the mast), mass only
    payload_geom = (f'<geom name="payload" type="box" pos="{ex} {ey} {Z_TOP + pt + cs[2] + 0.03}" size="0.045 0.035 0.03" '
                    f'mass="{payload_kg}" contype="0" conaffinity="0" group="3"/>') if payload_kg else ""
    return f"""<mujoco model="venom">
  <compiler meshdir="{meshdir}"/>
  <option timestep="0.002" gravity="0 0 -9.81" {CONTACT_OPTIONS}/>
  <visual>
    <global offwidth="1920" offheight="1080"/>
    <quality shadowsize="4096" offsamples="8"/>
    <headlight ambient=".3 .3 .3" diffuse=".3 .3 .3" specular=".1 .1 .1"/>
    <map znear="0.005"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1=".78 .84 .9" rgb2=".32 .38 .46" width="256" height="256"/>
    <texture name="grid" type="2d" builtin="checker" rgb1=".52 .55 .58" rgb2=".44 .47 .5" width="512" height="512" mark="edge" markrgb=".6 .62 .65"/>
    <material name="grid" texture="grid" texrepeat="20 20" reflectance=".03"/>
    <texture name="ramp" type="2d" builtin="checker" rgb1=".62 .55 .45" rgb2=".55 .48 .38" width="256" height="256"/>
    <material name="ramp" texture="ramp" texrepeat="8 8" texuniform="true" reflectance=".02"/>
    <mesh name="frame_top" file="frame_top.stl"/>
    <mesh name="frame_base" file="frame_base.stl"/>
    <mesh name="frame_floor" file="frame_floor.stl"/>
    <mesh name="tibia_plate" file="tibia_plate.stl"/>
    <mesh name="end_effector" file="end_effector.stl"/>{vis_assets}{_terrain_assets(terrain)}
  </asset>
  <worldbody>
    <light pos="0.6 -0.4 1.6" dir="-0.35 0.25 -1" diffuse=".6 .6 .58" castshadow="true"/>
    <light pos="-0.8 0.6 1.2" dir="0.5 -0.4 -1" diffuse=".25 .25 .28" castshadow="false"/>
    <geom name="floor" type="plane" size="5 5 .1" material="grid" friction="1 .005 .0001" contype="1" conaffinity="1"/>{_terrain_xml(terrain)}
    <body name="trunk" pos="0 0 {start_height}">
      <freejoint name="root"/>
      <geom name="plate_base" type="box" pos="0 0 {Z_BASE + pt/2}" size="{px/2} {py/2} {pt/2}" mass="0" group="3" contype="1" conaffinity="1"/>
      <geom type="mesh" mesh="frame_base" pos="0 0 {Z_BASE}" mass="{PART_MASS['frame_base']}" {PHYS}/>
      <geom type="mesh" mesh="frame_top" pos="0 0 {Z_TOP}" mass="{PART_MASS['frame_top']}" {PHYS}/>
      <!-- additional floor plate: mass only (placement unknown, not in the photos) -->
      <geom type="mesh" mesh="frame_floor" pos="0 0 {FLOOR_Z}" mass="{PART_MASS['frame_floor']}" {PHYS}/>
      <geom name="controller" type="box" pos="{ex} {ey} {Z_TOP + pt + cs[2]/2}" size="{cs[0]/2} {cs[1]/2} {cs[2]/2}" mass="{CONTROLLER['mass']}" {PHYS}/>
      {payload_geom}
      <geom name="battery" type="box" pos="{ex} {ey} {BATTERY_Z}" size="{bs[0]/2} {bs[1]/2} {bs[2]/2}" mass="{BATTERY['mass']}" {PHYS}/>
      {hip_servos}
      {vis["trunk"]}
      <site name="imu" pos="0 0 {(Z_BASE + Z_TOP)/2}"/>{legs}
    </body>
  </worldbody>
  <actuator>
    {acts}
  </actuator>
</mujoco>"""


def load(start_height=START_Z, electronics_xy=(0.0, 0.0), terrain=None, payload_kg=0.0):
    import mujoco
    return mujoco.MjModel.from_xml_string(make_xml(start_height, electronics_xy, terrain, payload_kg=payload_kg))


if __name__ == "__main__":
    import sys
    out = sys.argv[1] if len(sys.argv) > 1 else "venom.xml"
    open(out, "w").write(make_xml()); print("wrote", out)
