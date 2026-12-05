"""Jacobian joint-velocity control: an experiment from Feb 2019 (not used by the gaits).

Restored from commits 448062c..5b5b601 (src/Quadruped/Core/interpolation.py, deleted in bab887b).
Idea: move a foot along a cubic path in Cartesian space and command each servo a *speed* so that
all three joints arrive together, instead of every servo running at full speed to its goal.

    joint_velocity = J^+ . foot_velocity        J^+ = (J^T J)^-1 J^T   (6x3 Jacobian -> pseudo-inverse)

Differences from the original, one marked FIX below:
  * standalone (numpy only, imports the current IK from src/Quadruped)
  * the Jacobian is evaluated at the *kinematic* knee angle (IK output minus its +90 deg servo offset)
  * no hardware calls; the demo is a numerical self-check

Run:  python3 experiments/jacobian/jacobian_velocity.py
"""
import os
import sys

import numpy as np
from numpy.linalg import inv

_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "Quadruped")
sys.path.insert(0, _SRC)
sys.path.insert(0, os.path.join(_SRC, "Core"))
import constants as k          # noqa: E402  linkLength
import kinematics as ik        # noqa: E402  closed-form leg IK

VELOCITY_MAP_CONST = 0.01162   # rad/s per Dynamixel velocity unit (0.111 rpm)
KNEE_OFFSET_DEG = 90.0         # ik.getInverse adds this to the knee angle (servo zero)


def cubic_path(p0, p1, v0, v1, T):
    """Cubic through p0 -> p1 with end velocities v0, v1 in time T. Returns (pos(t), vel(t))."""
    p0, p1, v0, v1 = (np.asarray(a, float) for a in (p0, p1, v0, v1))
    B = 3.0 * (p1 - p0 - v0 * T) / T**2 - (v1 - v0) / T
    A = (v1 - v0) / (3.0 * T**2) - 2.0 * B / (3.0 * T)
    return (lambda t: A * t**3 + B * t**2 + v0 * t + p0,
            lambda t: 3 * A * t**2 + 2 * B * t + v0)


def jacobian(x, y, z, fix_offset=True):
    """6x3 Jacobian [linear; angular] at foot position (x, y, z), or None if unreachable.

    The linear 3x3 block is d(foot)/d(joint angles) in cm/rad.
    fix_offset=False reproduces the original behaviour (wrong, see README).
    """
    t1, t2, t3, ok = ik.getInverse(x, y, z)
    if not ok:
        return None
    if fix_offset:                                   # FIX: undo the servo offset before using it as a link angle
        t3 -= KNEE_OFFSET_DEG
    _, a1, a2, a3 = k.linkLength
    s1, c1 = np.sin(np.radians(t1)), np.cos(np.radians(t1))
    s2, c2 = np.sin(np.radians(t2)), np.cos(np.radians(t2))
    s23, c23 = np.sin(np.radians(t2 + t3)), np.cos(np.radians(t2 + t3))
    return np.array([
        [-s1 * (a3 * c23 + a2 * c2 + a1), -c1 * (a3 * s23 + a2 * s2), -a3 * c1 * s23],
        [ c1 * (a3 * c23 + a2 * c2 + a1), -s1 * (a3 * s23 + a2 * s2), -a3 * s1 * s23],
        [0,                                a3 * c23 + a2 * c2,          a3 * c23],
        [-s1 * c23, -c1 * s23, -c1 * s23],
        [ c1 * c23, -s1 * s23, -s1 * s23],
        [0,          c23,       c23],
    ])


def jacobian_pinv(x, y, z, fix_offset=True):
    """Left pseudo-inverse (J^T J)^-1 J^T, or None if unreachable / singular."""
    J = jacobian(x, y, z, fix_offset)
    if J is None:
        return None
    try:
        return inv(J.T @ J) @ J.T
    except np.linalg.LinAlgError:                    # full leg extension etc.
        return None


def joint_velocities(pos, foot_vel):
    """Servo speed commands for a foot at `pos` moving at `foot_vel` (cm/s, 6-vector or 3-vector).

    Returns (v_top, v_mid, v_bot) as integer Dynamixel velocity units (>= 1; 0 would mean
    "no speed limit" on the servo; the servo caps at 1023), or None if the pose is unreachable.
    """
    Jp = jacobian_pinv(*pos[:3])
    if Jp is None:
        return None
    v = np.zeros(6)
    v[:len(foot_vel)] = foot_vel
    dq = (Jp @ v) / VELOCITY_MAP_CONST               # rad/s -> servo units
    return tuple(max(1, int(abs(c))) for c in dq)


def _self_check():
    """Compare the analytic Jacobian with a finite-difference of the IK."""
    p = np.array([8.0, 7.0, -16.0])
    e = 1e-5

    def q(pt):
        return np.radians(ik.getInverse(*pt)[:3])

    dq_dp = np.column_stack([(q(p + e * np.eye(3)[i]) - q(p - e * np.eye(3)[i])) / (2 * e) for i in range(3)])
    J_true = inv(dq_dp)                              # d(foot)/d(joint), numerically
    for fix in (False, True):
        err = np.abs(jacobian(*p, fix_offset=fix)[:3] - J_true).max()
        print(f"fix_offset={fix!s:5}  max |J - J_numeric| = {err:.3e}")

    pos, vel = cubic_path([8, 7, -16], [8, -4, -16], [0, 0, 0], [0, 0, 0], T=1.0)
    for t in (0.1, 0.5, 0.9):
        print(f"t={t:.1f}  foot={np.round(pos(t), 2)}  servo speeds={joint_velocities(pos(t), vel(t))}")


if __name__ == "__main__":
    _self_check()
