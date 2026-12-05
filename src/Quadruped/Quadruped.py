"""Venom: the robot, its legs, and one gait cycle at a time.

    Quadruped.py     this file: setup, the creep stance, mode -> gait, walk() / walkOnce()
    leg.py           one leg: IK onto three servos, lift / swing / drop
    gaits/           creep, trot, spot rotate, sideways creep (generators)
    touchdown.py     CREEP_DYN's IMU touch-down search
    levelling.py     slope levelling
    hardware.py      servo boards, IMU and clock behind one object (RealHardware, or the sim's)
    runner.py        drive(): plays a gait generator against a clock
"""
import sys, os
_HERE = os.path.dirname(os.path.abspath(__file__))     # imports work from any working directory
for _p in (_HERE, os.path.join(_HERE, "Core"), os.path.join(_HERE, "unit_Tests")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import pwmServo as servo
from constants import (A, B, C, D, CREEP, TROT, TROT_BACK, CREEP_DYN, SPOT_ROTATE_LEFT, SPOT_ROTATE_RIGHT,
                       CREEP_TURN_LEFT, CREEP_TURN_RIGHT, CREEP_SIDE_LEFT, CREEP_SIDE_RIGHT,
                       Creep, Trot, SpotRotate, CreepSide, SlopeLevel)
from hardware import RealHardware
from runner import drive
from leg import Leg
from levelling import level_body
from gaits.creep import creep, creep_turn
from gaits.trot import trot
from gaits.quarter_push import spot_rotate, creep_side


class Quadruped:
    def __init__(self, servoIndexes=None, hw=None):
        # hw: servo boards, IMU and clock (hardware.py); the robot's own by default
        self.hw = hw if hw is not None else RealHardware()
        servo.init()                                # Open Port and Set Baud Rate
        self.Legs = [Leg(), Leg(), Leg(), Leg()]    # indexed A, B, C, D
        for leg in self.Legs:
            leg.hw = self.hw
        lv = SlopeLevel()
        for n in (A, B, C, D):          # foot position, for the touch-down feedback
            self.Legs[n].footX, self.Legs[n].footY = lv.FOOT_X[n], lv.FOOT_Y[n]
        if servoIndexes is not None:
            self.setID(servoIndexes)
        self.setDefaults()

    def setDefaults(self):
        # the gait parameters (constants.py)
        self.creep = Creep()
        self.trot = Trot()
        self.spotRotate = SpotRotate()
        self.creepSide = CreepSide()
        self.slopeLevel = SlopeLevel()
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
        c = self.creep
        self.spotRotateDirection = None       # feet back in the creep stance (spot_rotate re-reads them)
        self.footY = [c.Y_MIN, -c.Y_MIN, -c.Y_MEAN, c.Y_MEAN]
        for n in (A, B, C, D):
            self.Legs[n].setLegPos(c.DEFAULT_X, self.footY[n], c.DEFAULT_Z)
        for n in (A, B, C, D):
            self.Legs[n].z = c.DEFAULT_Z

    def shiftBody(self, scale):
        """Move the body forward over the planted feet: every foot pushes back by the creep's
        shift, times scale[n] for leg n (< 1 on the inside of a turn)."""
        shift = self.creep.totalShiftSize
        for n in (A, B, C, D):
            self.footY[n] -= shift*scale[n]
        for n in (A, B, C, D):
            self.Legs[n].setLegPos(self.creep.DEFAULT_X, self.footY[n], self.Legs[n].z)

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
        turn = self.creep.TURN_FACTOR if diffFactor is None else abs(diffFactor)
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
            print("Walking Mode is Not Specified")
            return False
        yield from gaits[Mode]()
        return True


if __name__ == "__main__":
    import IMU
    from constants import servoId, dirVector, FixedPoints
    IMU.start()
    venom = Quadruped(servoId)
    venom.setParams(dirVector, FixedPoints)
    venom.go2CreepStartPosition()
    input("Press Enter")
    venom.walk(CREEP_DYN)
