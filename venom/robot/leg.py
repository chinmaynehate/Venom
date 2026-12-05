"""One leg: inverse kinematics onto its three servos, and the lift / swing / drop moves."""
import logging
from .drivers import pwm_servo as servo, gpio
from . import kinematics as ik
from .constants import TOP, MIDDLE, BOTTOM
from .touchdown import TouchDown

log = logging.getLogger("venom.leg")


class Leg:
    def __init__(self, ID=None, cfg=None):
        self.joints = [servo.pwmServo(), servo.pwmServo(), servo.pwmServo()]
        if ID is not None:
            self.setIDs(ID)

        self.cfg = cfg                  # RobotConfig: set by Quadruped
        self.Z_STEP_UP_HEIGHT = -14     # foot height while swinging; starts at cfg.leg.lift_z, levelling changes it
        self.hw = None                  # set by Quadruped: the IMU and the clock
        self.ik_failures = 0            # setLegPos targets the leg cannot reach
        self.BUMP_STATUS = False
        self.bumpPin = None

    def setIDs(self, ID):
        for joint in (TOP, MIDDLE, BOTTOM):
            self.joints[joint].setIndex(ID[joint])

    def setParams(self, dirParams, fixedPointParams):
        for joint in (TOP, MIDDLE, BOTTOM):
            self.joints[joint].setParams(dirParams[joint], fixedPointParams[joint])
        self.doOnce = True

    def setKit(self, kit):
        for x in self.joints:
            x.setKit(kit)
            x.setPWM(500, 2500)

    def setBumpPin(self, pin):
        self.bPin = pin
        gpio.setInput(pin)

    def setLegPos(self, x, y, z):
        """Move the foot to (x, y, z) in the leg's frame (cm); the servos get the IK angles.
        Returns False (and writes nothing) if the target is out of reach."""
        t1, t2, t3, isPossible = ik.getInverse(x, y, z)

        if isPossible:
            if self.doOnce:             # remember the first position
                self.doOnce = False
                self.x = x
                self.y = y
                self.z = z

            self.joints[TOP].writeAngle(t1)
            self.joints[MIDDLE].writeAngle(t2)
            self.joints[BOTTOM].writeAngle(t3)
            return True
        else:
            self.ik_failures += 1
            log.warning("Inverse kinematics: (%s, %s, %s) is out of reach", x, y, z)
            return False

    # --- one step = lift, swing, drop; each is a generator that yields the time the servos need ---

    def lift(self, from_y):
        """Pick the foot up at from_y."""
        self.setLegPos(self.x, from_y, self.Z_STEP_UP_HEIGHT)
        yield self.cfg.leg.step_delay

    def swing(self, to_y):
        """Move the lifted foot over to to_y."""
        self.setLegPos(self.x, to_y, self.Z_STEP_UP_HEIGHT)
        yield self.cfg.leg.step_delay
        self.y = to_y

    def drop(self, to_y, z):
        """Put the foot down at height z."""
        self.setLegPos(self.x, to_y, z)
        yield self.cfg.leg.step_delay

    def step(self, from_y, to_y):
        """A step along y: lift, swing, drop to the leg's stance height."""
        yield from self.lift(from_y)
        yield from self.swing(to_y)
        yield from self.drop(to_y, self.z)

    def step_with_touchdown(self, from_y, to_y):
        """A step that finds the ground: the stance height is where the foot touches down
        (touchdown.TouchDown), not a fixed one."""
        yield from self.lift(from_y)
        yield from self.swing(to_y)
        self.z = yield from TouchDown(self).search(to_y)
        yield from self.drop(to_y, self.z)
