"""Servo calibration: the one place that turns an IK angle into what the servo is told, and back.

The inverse kinematics gives each joint an angle (deg).  The servo board takes 0-180:

    raw = ik_angle * direction + fixed          direction (+1 / -1) and fixed (set point) per servo, constants.py

The robot's servo driver (drivers/pwm_servo.py) and the simulation (venom/sim/physics.py) both use
these functions, so they cannot drift apart.  In the sim's model the joints sit at

    joint = ik_angle + JOINT_OFFSET[joint index]        (yaw, femur, knee)

because kinematics.getInverse adds 90 deg to the knee angle.
"""
import math

RAW_MIN, RAW_MAX = 0, 180
JOINT_OFFSET = (0, 0, -90)      # deg: IK angle -> model joint angle, per joint (TOP, MIDDLE, BOTTOM)


def ik_to_raw(angle, direction, fixed):
    """Servo angle (deg) that puts the joint at the IK angle."""
    return (angle * direction) + fixed


def raw_to_ik(raw, direction, fixed):
    """The IK angle (deg) a servo angle stands for: the inverse of ik_to_raw (direction is +-1)."""
    return (raw - fixed) * direction


def clamp_raw(raw):
    """(raw limited to the servo's travel, True if it had to be limited)."""
    if raw >= RAW_MAX:
        return RAW_MAX, True
    if raw <= RAW_MIN:
        return RAW_MIN, True
    return raw, False


def ik_to_joint_deg(angles):
    """IK angles (deg) of one leg's (yaw, femur, knee) -> the model's joint angles (deg)."""
    return [a + o for a, o in zip(angles, JOINT_OFFSET)]


def raw_to_joint_rad(raw, direction, fixed, joint):
    """The model's joint angle (rad) for a servo angle written to joint `joint` (TOP, MIDDLE, BOTTOM)."""
    return math.radians(raw_to_ik(raw, direction, fixed) + JOINT_OFFSET[joint])
