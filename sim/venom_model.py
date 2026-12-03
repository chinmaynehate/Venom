"""MuJoCo model of Venom (12-DOF sprawling quadruped), dimensioned from the CAD files.

Units SI (metres, kg); the robot code works in cm (CM converts).  Leg->corner assignment:
A=front-left, B=rear-left, C=rear-right, D=front-right.
  Evidence (not stated anywhere in the repo): of all 24 assignments, only this one and its mirror
  image make the coded creep gait (swing order A,C,D,B) statically stable - CoM margin +1.6 cm at
  the body centre vs -1.6 cm for the others, which tip over; it also keeps the trot diagonals
  (A+C, B+D) diagonal, and puts A,B on one PCA9685 board (kit2) and C,D on the other (kit1),
  i.e. one board per body side.  Left/right (vs its mirror) is a free choice: the robot walks the
  same, mirrored.

Sources: sim/cad/cad_dims.json (extracted from CAD Files/*.f3d by cad/extract_dims.py):
  * frame plates 15.4 x 16.13 cm, 3 mm thick; the four 8 mm hip-shaft holes sit at the plate
    corners -> hip rectangle 10.16 x 10.89 cm about the plate centre.  The wide side is the
    front (confirmed by the team): the 16.13 cm plate edge / 10.89 cm hip spacing run left-right,
    15.4 cm / 10.16 cm front-to-back.
  * link lengths and hip drop come from the code's linkLength = [5.5, 0, 7.6, 16.3] cm.
  * servo mass/size/torque: servo_spec.py (Dynamixel AX-12A).
Photos of the real robot (Robotis Bioloid parts: AX-12A servos, CM-530 controller, F-frame
brackets) confirm the X frame, the diagonal legs and the hip-yaw -> femur bracket offset R1.
Visual + inertial geometry: sim/assets/*.stl, exported from the CAD part files by
cad/export_meshes.py (frame top/base/floor, tibia side plates, end-effector).  Their masses are
CAD volume x density (sim/assets/parts.json); MuJoCo takes their inertia from the meshes.  The CAD
frame plates are square but the photos show them cut to an X, so export_meshes.py applies that
cut.  Each tibia is two CAD side plates clamping the knee servo's horn and idler (the 8 mm horn
hole is the knee axis).  The hip servo sits between the plates at each arm tip; the femur servo
hangs under the hip bracket (its 5 cm body ~ the code's 5.5 cm hip drop); the knee servo body
rides on the femur.  There is no assembly file, so how the parts stack is read off the photos.
ESTIMATES (no exact source): R1 (3 cm), leg angle (45 deg), plate stacking height, X-cut widths,
floor-plate height, controller / battery size and mass, Bioloid bracket masses.
Check: in the commanded poses the coded creep keeps the whole-body CoM inside the 3-foot support
triangle before every swing (about +2 cm), as observed on the real robot; other leg layouts do
not.  In physics, Quadruped.Creep() used to lift leg B straight after a stanceBackward() with no
sleep (every other swing has 0.1 s), so B left the ground before the body had shifted over
and the robot tipped onto the A-C diagonal and crabbed sideways.  The 0.1 s pause added there
fixes it: creep now walks straight with < 1 deg tilt.

LEG DIRECTION: from the photo in the README the legs radiate diagonally from the four corner arms
(X / spider layout), so each leg frame's x axis points ~45deg off the body axes along the
corner diagonal (yaw = +-45 front, +-135 rear).  45deg is read off a perspective photo - an estimate.

Per-leg frame used by kinematics.getInverse: x outward, y FORWARD, z up, origin at the hip-yaw
axis at the underside of the base plate; the femur pivot sits 5.5 cm below it.  The gait code
treats +y as forward on every leg, so left/right legs are mirror images: right legs use the
leg-frame yaw as is, left legs use it with the yaw joint axis flipped (-z).
Joint angles follow getInverse: hip = yaw about +z; femur and knee angles are measured from the
radial axis towards +z (rotation about -y); the knee angle is relative to the femur and the
servo value is knee+90, so the joint angle is th3 - 90.
"""
import json, os
import numpy as np
import servo_spec as sv

CM = 0.01
_DIMS = json.load(open(os.path.join(os.path.dirname(__file__), "cad", "cad_dims.json")))

L_HIP_DROP, L_FEMUR, L_TIBIA = 0.055, 0.076, 0.163
# Radial offset hip-yaw axis -> femur axis. The code's IK assumes 0 (linkLength[1] = 0), but the
# photos show a Bioloid F-bracket between the hip-yaw horn and the femur servo.  The IK does not
# know about it, so on the real robot every foot lands R1 further out than commanded.
R1 = 0.03                    # m - photo estimate
LEG_NAMES = ["A", "B", "C", "D"]
HIP_X = _DIMS["hip_span"]["x"] / 2 * CM          # fore-aft half-spacing (plate x, 10.16 cm)
HIP_Y = _DIMS["hip_span"]["z"] / 2 * CM          # lateral half-spacing (plate z, the wide side)
LEG_MOUNT = {                                    # (hip x, hip y, leg-frame yaw deg)
    "A": (+HIP_X, +HIP_Y, +45), "B": (-HIP_X, +HIP_Y, +135),     # front-left, rear-left
    "C": (-HIP_X, -HIP_Y, -135), "D": (+HIP_X, -HIP_Y, -45),     # rear-right, front-right
}
PLATE = (_DIMS["frame_plate"]["x"] * CM, _DIMS["frame_plate"]["z"] * CM, _DIMS["frame_plate"]["thickness"] * CM)
ASSETS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")
_PARTS = json.load(open(os.path.join(ASSETS, "parts.json")))     # cad/export_meshes.py
PART_MASS = {k: v["mass_kg"] for k, v in _PARTS.items()}        # CAD volume x density
SANDWICH = sv.BODY[2]        # base plate underside z=0, top plate at z = 4 cm (hip servo + horn)
FLOOR_Z = -0.03              # 'additional floor' plate below the base - estimate
# Electronics (estimates): CM-530 controller on the top plate, battery between the plates.
CONTROLLER = dict(size=(0.066, 0.052, 0.030), mass=0.060)
BATTERY = dict(size=(0.070, 0.035, 0.020), mass=0.090)
ELECTRONICS_MASS = CONTROLLER["mass"] + BATTERY["mass"]
# Bioloid aluminium/plastic F-frames + screws per link (estimate: ~5-6 g per frame)
MASS_HIP_LINK, MASS_FEMUR_LINK = 0.015, 0.020
FOOT_R, FOOT_MASS = 0.012, 0.008
# Feet: a small rubber balloon over the end-effector ball (as on the robot) for grip.
#   * latex on a smooth floor: sliding mu ~1.5 (estimate; rubber on tile/table is ~1-2)
#   * the balloon squashes into a ~1-2 cm contact patch, so it resists twisting and rolling
#     far more than a hard ball: torsional / rolling friction raised accordingly
#   * soft contact: ~10 ms time constant, critically damped -> a few mm of squash under load
FOOT_FRICTION = "1.5 0.03 0.003"
FOOT_SOLREF, FOOT_SOLIMP = "0.01 1", "0.8 0.95 0.004"
C_BALLOON = ".95 .55 .2 1"
# AX-12A: the horn axis sits ~11.5 mm from one end of the 50 mm body, so the body centre is
# 13.5 mm from the axis along its long side.  The horn axis is along the 32 mm side.
SERVO_AXIS_OFF = sv.BODY[0] / 2 - 0.0115
TIBIA_GAP = sv.BODY[1] / 2 + 0.0035   # tibia plates either side of the knee servo + horn/idler
END_EFFECTOR_LEN = 0.0454

C_ACRYLIC, C_SERVO, C_BRACKET = ".94 .94 .91 1", ".07 .07 .08 1", ".70 .72 .75 1"
C_HORN, C_PLA, C_FOOT, C_CTRL = ".55 .56 .58 1", ".86 .16 .14 1", ".96 .95 .9 1", ".72 .74 .76 1"
VIS = 'contype="0" conaffinity="0" group="1"'


def is_left(n):
    return LEG_MOUNT[n][2] > 0


def leg_to_trunk(n, x, y, z):
    """Leg-frame point (x outward, y forward, z up; metres) -> trunk frame."""
    hx, hy, yaw = LEG_MOUNT[n]
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    y = -y if is_left(n) else y                  # left legs are mirrored (left-handed leg frame)
    return np.array([hx + c * x - s * y, hy + s * x + c * y, z])


def _servo(pos, long_axis="x", mass=True):
    """AX-12A body box; horn axis along local y unless long_axis says otherwise."""
    L, W, D = (d / 2 for d in sv.BODY)       # 50 long, 32 along the horn axis, 40 deep
    size = {"x": (L, W, D), "z": (D, W, L), "hip": (L, D, W)}[long_axis]
    m = f'mass="{sv.MASS}"' if mass else 'mass="0"'
    return f'<geom type="box" pos="{pos}" size="{size[0]} {size[1]} {size[2]}" {m} rgba="{C_SERVO}" {VIS}/>'


def _horns(x, z, gap, axis="y"):
    """Horn + idler discs on both sides of a servo whose axis passes through (x, ., z)."""
    return "".join(
        f'<geom type="cylinder" fromto="{x} {sy*gap} {z} {x} {sy*(gap+0.003)} {z}" size="0.011" '
        f'mass="0" rgba="{C_HORN}" {VIS}/>' for sy in (1, -1))


def _bracket(p0, p1, gap, mass):
    """Bioloid F-frame: two side plates at y=+-gap joining p0 -> p1 (x, z), split mass."""
    return "".join(
        f'<geom type="box" fromto="{p0[0]} {sy*gap} {p0[1]} {p1[0]} {sy*gap} {p1[1]}" '
        f'size="0.009 0.0012" mass="{mass/2}" rgba="{C_BRACKET}" {VIS}/>' for sy in (1, -1))


def _leg_xml(n):
    hx, hy, yaw = LEG_MOUNT[n]
    yaw_axis = "0 0 -1" if is_left(n) else "0 0 1"
    g = sv.BODY[1] / 2 + 0.002                       # bracket plates just outside the servo sides
    tib = TIBIA_GAP
    ee_x = L_TIBIA - END_EFFECTOR_LEN
    # hip: yaw horn under the base plate -> F-frame -> femur servo hanging vertically, its horn
    #      axis (femur pivot) R1 out and L_HIP_DROP down.  The 5.5 cm drop is ~ the servo length.
    # femur: horn -> two F-frames -> knee servo body (on the femur), axis at L_FEMUR.
    # tibia: two CAD tibia plates clamp the knee horn/idler; CAD end-effector + ball foot.
    return f"""
    <body name="hip_{n}" pos="{hx} {hy} 0" euler="0 0 {yaw}">
      <joint name="yaw_{n}" type="hinge" axis="{yaw_axis}" range="-90 90" damping="0.05" armature="{sv.ARMATURE}"/>
      <geom type="cylinder" fromto="0 0 0 0 0 -0.004" size="0.011" mass="0" rgba="{C_HORN}" {VIS}/>
      <geom type="box" pos="{R1/2} 0 -0.005" size="{R1/2 + 0.012} {g} 0.0012" mass="{MASS_HIP_LINK/3}" rgba="{C_BRACKET}" {VIS}/>
      {_bracket((R1, -0.005), (R1, -L_HIP_DROP), g, 2 * MASS_HIP_LINK / 3)}
      {_servo(f"{R1} 0 {-L_HIP_DROP + SERVO_AXIS_OFF}", "z")}
      <body name="femur_{n}" pos="{R1} 0 {-L_HIP_DROP}">
        <joint name="femur_{n}" type="hinge" axis="0 -1 0" range="-100 120" damping="0.05" armature="{sv.ARMATURE}"/>
        {_horns(0, 0, sv.BODY[1] / 2)}
        {_bracket((0, 0), (L_FEMUR - SERVO_AXIS_OFF - 0.02, 0), g + 0.003, MASS_FEMUR_LINK)}
        {_servo(f"{L_FEMUR - SERVO_AXIS_OFF} 0 0", "x")}
        <body name="tibia_{n}" pos="{L_FEMUR} 0 0">
          <joint name="knee_{n}" type="hinge" axis="0 -1 0" range="-150 60" damping="0.05" armature="{sv.ARMATURE}"/>
          {_horns(0, 0, sv.BODY[1] / 2)}
          <geom type="mesh" mesh="tibia_plate" pos="0 {tib} 0" mass="{PART_MASS['tibia_plate']}" rgba="{C_ACRYLIC}" {VIS}/>
          <geom type="mesh" mesh="tibia_plate" pos="0 {-tib} 0" mass="{PART_MASS['tibia_plate']}" rgba="{C_ACRYLIC}" {VIS}/>
          <geom type="mesh" mesh="end_effector" pos="{ee_x} 0 0" mass="{PART_MASS['end_effector']}" rgba="{C_PLA}" {VIS}/>
          <geom name="foot_{n}" type="sphere" pos="{L_TIBIA} 0 0" size="{FOOT_R}" mass="{FOOT_MASS}"
                friction="{FOOT_FRICTION}" solref="{FOOT_SOLREF}" solimp="{FOOT_SOLIMP}" priority="1"
                condim="6" contype="1" conaffinity="1" rgba="{C_BALLOON}"/>
          <site name="tip_{n}" pos="{L_TIBIA} 0 0" size="0.004" group="4"/>
        </body>
      </body>
    </body>"""


def _hip_servo(n):
    """Hip-yaw servo sandwiched between the plates at the arm tip, body running inward."""
    hx, hy, yaw = LEG_MOUNT[n]
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    cx, cy = hx - c * SERVO_AXIS_OFF, hy - s * SERVO_AXIS_OFF
    L, W, D = (d / 2 for d in sv.BODY)
    return (f'<geom type="box" pos="{cx:.5f} {cy:.5f} {PLATE[2] + W}" euler="0 0 {yaw}" '
            f'size="{L} {D} {W}" mass="{sv.MASS}" rgba="{C_SERVO}" {VIS}/>')


def make_xml(start_height=0.19, electronics_xy=(0.0, 0.0)):
    legs = "".join(_leg_xml(n) for n in LEG_NAMES)
    acts = "".join(
        f'<position name="{j}_{n}" joint="{j}_{n}" kp="{sv.KP}" kv="{sv.KV}" '
        f'forcerange="-{sv.STALL_TORQUE} {sv.STALL_TORQUE}"/>\n    '
        for n in LEG_NAMES for j in ("yaw", "femur", "knee"))
    px, py, pt = PLATE
    hip_servos = "\n      ".join(_hip_servo(n) for n in LEG_NAMES)
    ex, ey = electronics_xy
    cs, bs = CONTROLLER["size"], BATTERY["size"]
    return f"""<mujoco model="venom">
  <compiler meshdir="{ASSETS}"/>
  <option timestep="0.002" gravity="0 0 -9.81"/>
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
    <mesh name="frame_top" file="frame_top.stl"/>
    <mesh name="frame_base" file="frame_base.stl"/>
    <mesh name="frame_floor" file="frame_floor.stl"/>
    <mesh name="tibia_plate" file="tibia_plate.stl"/>
    <mesh name="end_effector" file="end_effector.stl"/>
  </asset>
  <worldbody>
    <light pos="0.6 -0.4 1.6" dir="-0.35 0.25 -1" diffuse=".6 .6 .58" castshadow="true"/>
    <light pos="-0.8 0.6 1.2" dir="0.5 -0.4 -1" diffuse=".25 .25 .28" castshadow="false"/>
    <geom name="floor" type="plane" size="5 5 .1" material="grid" friction="1 .005 .0001" contype="1" conaffinity="1"/>
    <body name="trunk" pos="0 0 {start_height}">
      <freejoint name="root"/>
      <geom name="plate_base" type="box" pos="0 0 {pt/2}" size="{px/2} {py/2} {pt/2}" mass="0" group="3" contype="1" conaffinity="1"/>
      <geom type="mesh" mesh="frame_base" mass="{PART_MASS['frame_base']}" rgba="{C_ACRYLIC}" {VIS}/>
      <geom type="mesh" mesh="frame_top" pos="0 0 {SANDWICH}" mass="{PART_MASS['frame_top']}" rgba="{C_ACRYLIC}" {VIS}/>
      <geom type="mesh" mesh="frame_floor" pos="0 0 {FLOOR_Z}" mass="{PART_MASS['frame_floor']}" rgba=".9 .9 .88 .85" {VIS}/>
      <geom name="controller" type="box" pos="{ex} {ey} {SANDWICH + pt + cs[2]/2}" size="{cs[0]/2} {cs[1]/2} {cs[2]/2}" mass="{CONTROLLER['mass']}" rgba="{C_CTRL}" {VIS}/>
      <geom name="battery" type="box" pos="{ex} {ey} {pt + bs[2]/2 + 0.004}" size="{bs[0]/2} {bs[1]/2} {bs[2]/2}" mass="{BATTERY['mass']}" rgba=".2 .25 .6 1" {VIS}/>
      {hip_servos}
      <site name="imu" pos="0 0 {SANDWICH/2}"/>{legs}
    </body>
  </worldbody>
  <actuator>
    {acts}
  </actuator>
</mujoco>"""


def load(start_height=0.19, electronics_xy=(0.0, 0.0)):
    import mujoco
    return mujoco.MjModel.from_xml_string(make_xml(start_height, electronics_xy))


if __name__ == "__main__":
    import sys
    out = sys.argv[1] if len(sys.argv) > 1 else "venom.xml"
    open(out, "w").write(make_xml()); print("wrote", out)
