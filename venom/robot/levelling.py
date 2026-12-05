"""Slope levelling: keep the body level on an incline."""
import math
from .constants import A, B, C, D


def level_body(q):
    """Give each leg its own stance height so the body stays level.  The IMU's remaining pitch /
    roll is added to the correction (an integral controller: GAIN of the error per call), and each
    leg's z follows the ground height under its foot: z = -x*tan(pitch) + y*tan(roll) for a foot
    at (x, y) from the centre.  The legs can only get longer than Z_TOP (see LevelConfig), so the
    shortest leg stays at Z_TOP and the others lengthen, down to Z_BOTTOM; past that the body is
    levelled as far as the legs reach.  The step lift stays STEP_HEIGHT above each leg's own
    stance.  Generator: ends with a pause for the legs to move."""
    lv = q.cfg.level
    _, pitch, roll = q.hw.imu_read()
    clamp = lambda v: max(-lv.max_angle, min(lv.max_angle, v))
    q.levelPitch = clamp(q.levelPitch + lv.gain*lv.pitch_sign*pitch)
    q.levelRoll = clamp(q.levelRoll + lv.gain*lv.roll_sign*roll)
    tp, tr = math.tan(math.radians(q.levelPitch)), math.tan(math.radians(q.levelRoll))
    dz = [-lv.foot_x[n]*tp + lv.foot_y[n]*tr for n in (A, B, C, D)]
    spread = max(dz) - min(dz)
    if spread > lv.z_top - lv.z_bottom:
        # beyond what the legs can reach: scale the correction back to the reachable tilt, and
        # keep that (anti wind-up, so it reacts at once when the slope eases or reverses)
        f = (lv.z_top - lv.z_bottom)/spread
        tp, tr, dz = tp*f, tr*f, [v*f for v in dz]
        q.levelPitch, q.levelRoll = math.degrees(math.atan(tp)), math.degrees(math.atan(tr))
    top = max(dz)
    for n in (A, B, C, D):
        z = max(lv.z_bottom, lv.z_top + dz[n] - top)
        q.Legs[n].z = z
        q.Legs[n].Z_STEP_UP_HEIGHT = z + lv.step_height
        q.Legs[n].setLegPos(q.cfg.creep.default_x, q.footY[n], z)
    yield 0.3
