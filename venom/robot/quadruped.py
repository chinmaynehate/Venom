"""Venom: the robot, its legs, and one gait cycle at a time.

    quadruped.py     this file: setup, the creep stance, mode -> gait, walk() / walkOnce()
    leg.py           one leg: IK onto three servos, lift / swing / drop
    gaits/           creep, trot, spot rotate, sideways creep (generators)
    touchdown.py     CREEP_DYN's IMU touch-down search
    levelling.py     slope levelling
    hardware.py      servo boards, IMU and clock behind one object (RealHardware, or the sim's)
    runner.py        drive(): plays a gait generator against a clock
"""
import logging
import numpy as np
from .drivers import pwm_servo as servo
from .constants import (A, B, C, D, CREEP, TROT, TROT_BACK, CREEP_DYN, SPOT_ROTATE_LEFT, SPOT_ROTATE_RIGHT,
                        CREEP_TURN_LEFT, CREEP_TURN_RIGHT, CREEP_SIDE_LEFT, CREEP_SIDE_RIGHT)
from .config import RobotConfig
from .hardware import RealHardware
from .runner import drive
from .leg import Leg
from .levelling import level_body
from .gaits.creep import creep, creep_turn
from .gaits.trot import trot
from .gaits.quarter_push import spot_rotate, creep_side

log = logging.getLogger("venom.robot")


class Quadruped:
    def __init__(self, servoIndexes=None, hw=None, cfg=None):
        # hw: servo boards, IMU and clock (hardware.py); the robot's own by default
        # cfg: gait parameters (config.py)
        self.hw = hw if hw is not None else RealHardware()
        servo.init()                                # Open Port and Set Baud Rate
        self.Legs = [Leg(), Leg(), Leg(), Leg()]    # indexed A, B, C, D
        for leg in self.Legs:
            leg.hw = self.hw
        self.cfg = cfg if cfg is not None else RobotConfig()
        if servoIndexes is not None:
            self.setID(servoIndexes)
        self.setDefaults()

    @property
    def cfg(self):
        return self._cfg

    @cfg.setter
    def cfg(self, cfg):
        # a RobotConfig is a value: set a new one (cfg.replace(...)) to change a parameter.  Legs
        # already standing keep their heights until the next go2CreepStartPosition().
        self._cfg = cfg
        for n, leg in enumerate(self.Legs):
            leg.cfg = cfg
            leg.footX, leg.footY = cfg.level.foot_x[n], cfg.level.foot_y[n]    # foot position, for the touch-down feedback

    def setDefaults(self):
        """The robot's run-time state, as at power-up."""
        for leg in self.Legs:
            leg.Z_STEP_UP_HEIGHT = self.cfg.leg.lift_z
        # where each foot is along its y axis (cm), set by go2CreepStartPosition and kept up to
        # date by every gait: they all start from it
        self.footY = [0.0, 0.0, 0.0, 0.0]
        # spot rotate: set by the first cycle of a turn in one direction, None otherwise
        self.spotRotateDirection = None
        self.spotRotateTheta = None     # each foot's offset along the turn (cm)
        self.spotRotateOrder = None     # the order the legs step in
        # slope levelling: True = level_body() before each creep / side / spot cycle
        self.slopeLevelling = False
        self.levelPitch = 0.0           # current body correction (deg), built up from the IMU
        self.levelRoll = 0.0

    @property
    def stats(self):
        """Counters since reset_stats(): servo writes limited to the servo's travel, and foot
        targets out of the IK's reach.  A sim or an RL environment reads these (a clamp is a
        move the real servo would not make)."""
        return {"servo_clamps": sum(j.clamps for leg in self.Legs for j in leg.joints),
                "ik_failures": sum(leg.ik_failures for leg in self.Legs)}

    def reset_stats(self):
        for leg in self.Legs:
            leg.ik_failures = 0
            for j in leg.joints:
                j.clamps = 0

    def reset(self):
        """Back to the power-up state, standing in the creep stance: run-time state, counters and
        all (slopeLevelling off).  The robot object is reusable across episodes."""
        self.setDefaults()
        self.reset_stats()
        self.go2CreepStartPosition()

    # --- low-level control: no gait, the caller (a policy) chooses the targets ---
    # These bypass the gaits' bookkeeping (footY, stance heights): call go2CreepStartPosition()
    # before going back to a gait.

    def set_joint_targets(self, angles):
        """Command every joint: angles[leg][joint] in degrees, legs A, B, C, D and joints
        (hip yaw, femur, knee) as the IK gives them (see calibration.JOINT_OFFSET for the model's
        convention).  Limited to the servos' travel; a limited write counts in stats["servo_clamps"]."""
        angles = np.asarray(angles, dtype=float).reshape(4, 3)
        for n in (A, B, C, D):
            for j in range(3):
                self.Legs[n].joints[j].writeAngle(float(angles[n, j]))

    def set_foot_targets(self, feet):
        """Command every foot: feet[leg] = (x, y, z) in cm in the leg's frame (the frame the gaits
        use), through the inverse kinematics.  A target out of reach leaves that leg where it was
        and counts in stats["ik_failures"].  Returns the four reachable flags."""
        feet = np.asarray(feet, dtype=float).reshape(4, 3)
        return [self.Legs[n].setLegPos(*map(float, feet[n])) for n in (A, B, C, D)]

    def commanded_angles(self):
        """The last angle (deg, IK convention) each joint was commanded, shape (4, 3).  The robot's
        servos have no position feedback, so this is what a policy can know of its own joints."""
        return np.array([[j.last_angle if j.last_angle is not None else 0.0 for j in leg.joints] for leg in self.Legs])

    def setID(self, ID):
        for i in range(4):
            self.Legs[i].setIDs(ID[i*3:i*3+3])

    def setParams(self, dirParams, fixedPtsParams):
        for i in range(4):
            self.Legs[i].setParams(dirParams[i*3:i*3+3], fixedPtsParams[i*3:i*3+3])
        self.Legs[A].setKit(self.hw.kit2)       # the boards open on first use
        self.Legs[B].setKit(self.hw.kit2)
        self.Legs[C].setKit(self.hw.kit1)
        self.Legs[D].setKit(self.hw.kit1)

    # --- the creep stance ---

    def go2CreepStartPosition(self):
        """Stand in the creep stance: the feet at the start of their range, at the creep's height."""
        c = self.cfg.creep
        self.spotRotateDirection = None       # feet back in the creep stance (spot_rotate re-reads them)
        self.footY = [c.y_min, -c.y_min, -c.y_mean, c.y_mean]
        for n in (A, B, C, D):
            self.Legs[n].setLegPos(c.default_x, self.footY[n], c.default_z)
        for n in (A, B, C, D):
            self.Legs[n].z = c.default_z

    def shiftBody(self, scale):
        """Move the body forward over the planted feet: every foot pushes back by the creep's
        shift, times scale[n] for leg n (< 1 on the inside of a turn)."""
        shift = self.cfg.creep.total_shift
        for n in (A, B, C, D):
            self.footY[n] -= shift*scale[n]
        for n in (A, B, C, D):
            self.Legs[n].setLegPos(self.cfg.creep.default_x, self.footY[n], self.Legs[n].z)

    # --- running gaits ---

    def walk(self, Mode, diffFactor=None):
        self.go2CreepStartPosition()
        while True:
            if not self.walkOnce(Mode, diffFactor=diffFactor):
                quit()

    def walkOnce(self, Mode, command=None, diffFactor=None):
        """One gait cycle of Mode, run to the end (blocking).  Returns False if Mode is not a gait."""
        return drive(self.cycle(Mode, diffFactor=diffFactor), self.hw.sleep)

    def cycle(self, Mode, diffFactor=None):
        """One gait cycle of Mode as a generator: it moves the servos and yields the seconds to
        wait after each move (runner.drive() or a sim's own stepper does the waiting).  Returns
        False if Mode is not a gait.  The gaits themselves (gaits/) are generators too."""
        if self.slopeLevelling and Mode not in (TROT, TROT_BACK, CREEP_DYN):
            yield from level_body(self)
        turn = self.cfg.creep.turn_factor if diffFactor is None else abs(diffFactor)
        gaits = {
            CREEP:             lambda: creep(self, diffFactor),
            TROT:              lambda: trot(self, diffFactor),
            TROT_BACK:         lambda: trot(self, diffFactor, direction=-1),
            CREEP_DYN:         lambda: creep(self, diffFactor, feedback=True),
            CREEP_TURN_LEFT:   lambda: creep_turn(self, -turn),
            CREEP_TURN_RIGHT:  lambda: creep_turn(self, turn),
            SPOT_ROTATE_LEFT:  lambda: spot_rotate(self, 1),
            SPOT_ROTATE_RIGHT: lambda: spot_rotate(self, -1),
            CREEP_SIDE_LEFT:   lambda: creep_side(self, 1),
            CREEP_SIDE_RIGHT:  lambda: creep_side(self, -1),
        }
        if Mode not in gaits:
            log.warning("Mode %s is not a gait", Mode)
            return False
        yield from gaits[Mode]()
        return True
