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
    corners -> hip rectangle 10.16 x 10.89 cm about the plate centre.  (Which plate axis is
    fore-aft cannot be read from the part file: 10.89 cm is assumed fore-aft.)
  * link lengths and hip drop come from the code's linkLength = [5.5, 0, 7.6, 16.3] cm.
  * servo mass/size/torque: servo_spec.py (Dynamixel AX-12A).
Photos of the real robot (Robotis Bioloid parts: AX-12A servos, CM-530 controller, F-frame
brackets) confirm the X frame, the diagonal legs and the hip-yaw -> femur bracket offset R1.
ESTIMATES (no exact source): R1 (3 cm), leg angle (45 deg), plate stacking height, controller /
battery mass, link structure masses.
Check: with this geometry the coded creep keeps the CoM inside the 3-foot support triangle for
the whole cycle (+2.5 cm margin), as observed on the real robot; other leg layouts do not.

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
HIP_X = _DIMS["hip_span"]["z"] / 2 * CM          # fore-aft half-spacing (assumed plate z)
HIP_Y = _DIMS["hip_span"]["x"] / 2 * CM          # lateral half-spacing
LEG_MOUNT = {                                    # (hip x, hip y, leg-frame yaw deg)
    "A": (+HIP_X, +HIP_Y, +45), "B": (-HIP_X, +HIP_Y, +135),     # front-left, rear-left
    "C": (-HIP_X, -HIP_Y, -135), "D": (+HIP_X, -HIP_Y, -45),     # rear-right, front-right
}
PLATE = (_DIMS["frame_plate"]["z"] * CM, _DIMS["frame_plate"]["x"] * CM, _DIMS["frame_plate"]["thickness"] * CM)
PLATE_MASS = 0.057           # kg per plate: 3 mm acrylic (1.18 g/cm3) at ~65% fill - estimate
SANDWICH = sv.BODY[2]        # base plate underside z=0, top plate at z = servo height (assumed)
ELECTRONICS_MASS = 0.15      # kg CM-530 controller (+ small LiPo; tethered in the photos) - estimate
MASS_HIP_LINK, MASS_FEMUR_LINK, MASS_TIBIA = 0.020, 0.030, 0.035   # structure only, servos added separately
FOOT_R = 0.012


def is_left(n):
    return LEG_MOUNT[n][2] > 0


def leg_to_trunk(n, x, y, z):
    """Leg-frame point (x outward, y forward, z up; metres) -> trunk frame."""
    hx, hy, yaw = LEG_MOUNT[n]
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    y = -y if is_left(n) else y                  # left legs are mirrored (left-handed leg frame)
    return np.array([hx + c * x - s * y, hy + s * x + c * y, z])


def _servo_geom(pos, rgba=".12 .12 .14 1"):
    a, b, c = (d / 2 for d in sv.BODY)
    return (f'<geom type="box" pos="{pos}" size="{a} {b} {c}" mass="{sv.MASS}" '
            f'rgba="{rgba}" contype="0" conaffinity="0"/>')


def _leg_xml(n):
    hx, hy, yaw = LEG_MOUNT[n]
    yaw_axis = "0 0 -1" if is_left(n) else "0 0 1"
    # servo bodies: the femur servo rides on the hip bracket at the femur pivot, the knee servo on the femur
    return f"""
    <body name="hip_{n}" pos="{hx} {hy} 0" euler="0 0 {yaw}">
      <geom type="capsule" fromto="0 0 0 {R1} 0 {-L_HIP_DROP}" size="0.008" mass="{MASS_HIP_LINK}" rgba=".7 .7 .75 1" contype="0" conaffinity="0"/>
      {_servo_geom(f"{R1} 0 {-L_HIP_DROP}")}
      <joint name="yaw_{n}" type="hinge" axis="{yaw_axis}" range="-90 90" damping="0.05" armature="{sv.ARMATURE}"/>
      <body name="femur_{n}" pos="{R1} 0 {-L_HIP_DROP}">
        <joint name="femur_{n}" type="hinge" axis="0 -1 0" range="-100 120" damping="0.05" armature="{sv.ARMATURE}"/>
        <geom type="capsule" fromto="0 0 0 {L_FEMUR} 0 0" size="0.007" mass="{MASS_FEMUR_LINK}" rgba=".8 .5 .2 1" contype="0" conaffinity="0"/>
        {_servo_geom(f"{L_FEMUR} 0 0")}
        <body name="tibia_{n}" pos="{L_FEMUR} 0 0">
          <joint name="knee_{n}" type="hinge" axis="0 -1 0" range="-150 60" damping="0.05" armature="{sv.ARMATURE}"/>
          <geom type="capsule" fromto="0 0 0 {L_TIBIA} 0 0" size="0.008" mass="{MASS_TIBIA}" rgba=".3 .3 .3 1" contype="0" conaffinity="0"/>
          <geom name="foot_{n}" type="sphere" pos="{L_TIBIA} 0 0" size="{FOOT_R}" mass="0.01"
                friction="1.2 0.02 0.002" contype="1" conaffinity="1" rgba="1 .2 .2 1"/>
          <site name="tip_{n}" pos="{L_TIBIA} 0 0" size="0.004"/>
        </body>
      </body>
    </body>"""


def make_xml(start_height=0.19, electronics_xy=(0.0, 0.0)):
    legs = "".join(_leg_xml(n) for n in LEG_NAMES)
    acts = "".join(
        f'<position name="{j}_{n}" joint="{j}_{n}" kp="{sv.KP}" kv="{sv.KV}" '
        f'forcerange="-{sv.STALL_TORQUE} {sv.STALL_TORQUE}"/>\n    '
        for n in LEG_NAMES for j in ("yaw", "femur", "knee"))
    px, py, pt = PLATE
    hip_servos = "\n      ".join(
        _servo_geom(f"{LEG_MOUNT[n][0]} {LEG_MOUNT[n][1]} {SANDWICH/2}") for n in LEG_NAMES)
    return f"""<mujoco model="venom">
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1=".6 .75 .9" rgb2=".1 .15 .25" width="64" height="64"/>
    <texture name="grid" type="2d" builtin="checker" rgb1=".25 .3 .35" rgb2=".18 .22 .27" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="12 12" reflectance=".1"/>
  </asset>
  <worldbody>
    <light pos="0 0 2" dir="0 0 -1" diffuse=".8 .8 .8"/>
    <geom name="floor" type="plane" size="5 5 .1" material="grid" friction="1 .005 .0001" contype="1" conaffinity="1"/>
    <body name="trunk" pos="0 0 {start_height}">
      <freejoint name="root"/>
      <geom name="plate_base" type="box" pos="0 0 {pt/2}" size="{px/2} {py/2} {pt/2}" mass="{PLATE_MASS}" rgba=".15 .45 .75 .9" contype="1" conaffinity="1"/>
      <geom name="plate_top" type="box" pos="0 0 {SANDWICH+pt/2}" size="{px/2} {py/2} {pt/2}" mass="{PLATE_MASS}" rgba=".15 .45 .75 .9" contype="0" conaffinity="0"/>
      <geom name="plate_floor" type="box" pos="0 0 {-0.03}" size="{px/2} {py/2} {pt/2}" mass="{PLATE_MASS}" rgba=".15 .45 .75 .5" contype="0" conaffinity="0"/>
      <geom name="electronics" type="box" pos="{electronics_xy[0]} {electronics_xy[1]} {SANDWICH/2}" size="0.04 0.04 0.012" mass="{ELECTRONICS_MASS}" rgba=".2 .7 .3 1" contype="0" conaffinity="0"/>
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
