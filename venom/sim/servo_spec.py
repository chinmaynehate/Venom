"""Servo model: Robotis Dynamixel AX-12A (README: "12x Dynamixel AX-12A or better"; the robot
reuses Bioloid kit parts, confirmed by photos).

Datasheet figures (secondary listings agree; official e-manual page was not reachable):
  stall torque 1.5 N*m (15.3 kg*cm) @ 12 V, no-load 59 rpm @ 12 V, mass 54.6 g,
  size 32 x 50 x 40 mm, resolution 0.29 deg, gear ratio 254:1, range 300 deg.
Control-loop gains / reflected inertia are modelling choices, not datasheet values.
NOTE: the repo's Python drives PWM servos through PCA9685 (ServoKit); the sim ignores that
transport and only uses the servo *dynamics*, which is what the Dynamixel choice sets.
"""
import math
import numpy as np

NAME = "Dynamixel AX-12A"
STALL_TORQUE = 1.5                              # N*m @ 12 V
NO_LOAD_SPEED = 59 * 2 * math.pi / 60           # rad/s (59 rpm = 354 deg/s)
BODY = (0.050, 0.032, 0.040)                    # m (datasheet 32 x 50 x 40; long axis along the link)
MASS = 0.0546                                   # kg
RESOLUTION = math.radians(0.29)
KP = 15.0                                       # N*m/rad: full torque at ~6 deg error (P-gain of the servo's loop)
KV = 0.35                                       # N*m*s/rad
ARMATURE = 0.005                                # kg*m^2 reflected rotor inertia (254:1 gearbox)


def torque_limit(omega):
    """DC-motor torque-speed line: stall torque at rest, falling to ~0 at no-load speed."""
    return STALL_TORQUE * np.clip(1.0 - np.abs(omega) / NO_LOAD_SPEED, 0.05, 1.0)
