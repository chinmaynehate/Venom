"""Gait and control parameters, as frozen dataclasses.

A RobotConfig is a value: it is never edited in place.  To change a parameter make a new one,

    cfg = RobotConfig().replace("creep", default_z=-19)        # a taller stance
    venom = Quadruped(servoId, hw=hw, cfg=cfg)                  # or: venom.cfg = cfg

so runs (and RL episodes) cannot leak settings into each other.  Lengths are cm, times s,
angles deg.  What the robot *is* (servo ids, calibration, link lengths) is in constants.py.
"""
from dataclasses import dataclass, field, replace as _replace
from typing import Tuple


@dataclass(frozen=True)
class CreepConfig:
    default_x: float = 9        # was 7: wider stance, more margin (tuned in sim/)
    default_z: float = -17      # was -18: keeps the femur servos off their 0/180 limit
    y_max: float = 5
    y_min: float = -2
    turn_factor: float = 0.5    # CREEP_TURN_LEFT/RIGHT: inner legs take (1-0.5) of the stride
    max_turn_factor: float = 0.6  # sharper creep turns tip over in sim (0.75: CoM out 1.5% of the time)

    @property
    def y_mean(self):
        return (self.y_min + self.y_max)/2

    @property
    def total_shift(self):
        """How far the body moves forward per body shift (the feet push back by this much)."""
        return (self.y_max - self.y_min)/2


@dataclass(frozen=True)
class TrotConfig:
    default_x: float = 11       # was 7: wider stance rocks less (tuned in sim/)
    default_z: float = -17      # was -18
    y_max: float = 5
    y_min: float = -2
    step_up_z: float = -15      # was -12: 2 cm foot lift; no femur servo clamping
    delay: float = 0.25         # was 0.2: s per third of a half cycle


@dataclass(frozen=True)
class SpotRotateConfig:
    """Spot rotate (turn on the spot); stance height / width as in CreepConfig.  Each foot
    travels y_min..y_max along the turn.  The left legs' y runs the other way, and leg A's yaw
    servo has only ~20 deg of travel towards -y (FixedPoint 20), so the stride is 5 cm rather
    than the creep's 7 to keep every yaw servo off its stop."""
    y_max: float = 2.5
    y_min: float = -2.5


@dataclass(frozen=True)
class CreepSideConfig:
    """Sideways creep (crab walk): each foot travels y_min..y_max along its own y axis, in the
    sense that pushes the body sideways.  Leg A's y runs to -y_max in one direction, and its yaw
    servo has only ~20 deg towards -y, so the stride is 5 cm like the spot rotate's."""
    y_max: float = 2.5
    y_min: float = -2.5


@dataclass(frozen=True)
class LevelConfig:
    """Slope levelling: stance height per leg from the IMU, so the body stays level on an
    incline.  Applied at the start of each cycle when Quadruped.slopeLevelling is True."""
    gain: float = 0.8           # fraction of the measured tilt corrected per cycle (integral)
    max_angle: float = 20       # deg, cap on the correction (anti wind-up)
    # Leg z range.  Shorter than -17 and leg D's femur servo hits its stop while the foot is
    # lifted 3 cm; past -23 the leg is close to straight (IK still ok at -23, no clamps).  So
    # levelling only lengthens the downhill legs: the shortest leg stays at z_top.
    z_top: float = -17
    z_bottom: float = -23
    step_height: float = 3      # lift above each leg's own stance height
    # Feet relative to the body centre: hips at (+-11.2, +-11.6), feet 9 cm further out along
    # the diagonal.  Order A (front left), B (rear left), C (rear right), D (front right).
    foot_x: Tuple[float, ...] = (17.6, -17.6, -17.6, 17.6)
    foot_y: Tuple[float, ...] = (18.0, 18.0, -18.0, -18.0)
    # IMU convention: pitch > 0 = nose down, roll > 0 = left side up.  Flip a sign if the
    # robot's IMU is mounted differently.
    pitch_sign: int = 1
    roll_sign: int = 1


@dataclass(frozen=True)
class TouchDownConfig:
    """CREEP_DYN's touch-down search: the foot is lowered until the stepping leg's corner of the
    body rises (cm, from the IMU)."""
    drop_max: float = -22           # lowest the foot goes (z)
    drop_increment: float = 0.2     # cm per check
    drop_delay: float = 0.05        # s per check (was 0.1: the search now starts at the lift height, 2 cm higher)
    settle: float = 0.15            # s: wait after the swing, before the reference IMU reading
    start: float = 0.2              # corner rise taken as the start of contact (~3x the averaged IMU noise)
    rise: float = 0.35              # corner rise that confirms the touch-down (~0.8 deg of tilt)
    confirm: int = 2                # checks in a row above `rise`
    baseline_reads: int = 6         # IMU readings averaged for the reference (12.5 ms apart)
    reads: int = 3                  # IMU readings averaged per check, spread over drop_delay
    clearance: float = 1.5          # hold_body_height: each stance leg at least this far below its lift height
    hold_gain: float = 0.5          # hold_body_height: fraction of the height error corrected per placement
    preload: float = 0.2            # foot stays this far below the start of contact, to carry weight


@dataclass(frozen=True)
class LegConfig:
    lift_z: float = -14             # foot height while swinging (was -13: 3 cm creep lift, tuned in sim/)
    step_delay: float = 0.2         # s per lift / swing / drop (was 0.25)


@dataclass(frozen=True)
class RobotConfig:
    creep: CreepConfig = field(default_factory=CreepConfig)
    trot: TrotConfig = field(default_factory=TrotConfig)
    spot_rotate: SpotRotateConfig = field(default_factory=SpotRotateConfig)
    creep_side: CreepSideConfig = field(default_factory=CreepSideConfig)
    level: LevelConfig = field(default_factory=LevelConfig)
    touchdown: TouchDownConfig = field(default_factory=TouchDownConfig)
    leg: LegConfig = field(default_factory=LegConfig)

    def replace(self, section, **changes):
        """A copy with these fields of one section changed: cfg.replace("creep", default_z=-19)."""
        return _replace(self, **{section: _replace(getattr(self, section), **changes)})
