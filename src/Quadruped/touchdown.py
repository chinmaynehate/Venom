"""Touch-down search for CREEP_DYN: find where the ground is under a foot, using the IMU."""
import math
from constants import (SlopeLevel, dropDownMax, dropDownIncrements, dropDownDelay, touchDownSettle,
                       touchDownStart, touchDownRise, touchDownConfirm, touchDownBaselineReads,
                       touchDownReads, touchDownPreload)


class TouchDown:
    """The foot is lowered from the lift height in small steps until the IMU shows this leg's own
    corner of the body rising: the foot has met the ground and started to carry weight.  The rise
    of a corner at (footX, footY) from the body centre is  -footX*d(pitch) + footY*d(roll)
    (pitch > 0 nose down, roll > 0 left side up; signs as SlopeLevel), so a body sagging towards
    the lifted leg, or tilt from another leg settling, does not count as a touch-down.  The rise
    has to show on touchDownConfirm checks in a row; the reference and each check are averages of
    several IMU readings (noise).  The foot then stays touchDownPreload below where the
    touch-down started, so it carries its share of the weight.

    The methods are generators (they wait for the IMU between readings)."""

    def __init__(self, leg):
        self.leg = leg
        self.lv = SlopeLevel()
        self.p0 = self.r0 = 0.0         # reference pitch / roll, before the foot is lowered

    def mean_pitch_roll(self, n, spacing):
        """Mean IMU pitch / roll over n readings, spacing s apart (the IMU updates at ~80 Hz)."""
        p = r = 0.0
        for i in range(n):
            if i:
                yield spacing
            _, pi, ri = self.leg.hw.imu_read()
            p += pi
            r += ri
        return p/n, r/n

    def corner_rise(self):
        """Rise (cm) of this leg's corner since the reference, averaged over the readings taken
        during one dropDownDelay."""
        p, r = yield from self.mean_pitch_roll(touchDownReads, dropDownDelay/touchDownReads)
        dp = math.radians(self.lv.PITCH_SIGN*(p - self.p0))
        dr = math.radians(self.lv.ROLL_SIGN*(r - self.r0))
        return -self.leg.footX*dp + self.leg.footY*dr

    def search(self, to_y):
        """Lower the foot over y = to_y from the lift height until it touches down.  Returns the
        stance z to drop to."""
        leg = self.leg
        yield touchDownSettle           # let the body settle on the other 3 legs first
        self.p0, self.r0 = yield from self.mean_pitch_roll(touchDownBaselineReads, 0.0125)  # averaged: one reading is noisy
        z = leg.Z_STEP_UP_HEIGHT
        touch_z = None                  # where the rise that confirms contact started
        confirm = 0
        rise = yield from self.corner_rise()
        while True:
            print("Corner rise:", rise, " , currentZ:", z)
            if rise <= touchDownStart:
                touch_z = None                              # (noise) not in contact yet
            elif touch_z is None:
                touch_z = z + dropDownIncrements
            if rise > touchDownRise:
                confirm += 1
                if confirm >= touchDownConfirm:
                    break
            else:
                confirm = 0
            if z <= dropDownMax:        # bound: no ground found within reach, stop lowering
                break
            z -= dropDownIncrements
            leg.setLegPos(leg.x, to_y, z)
            rise = yield from self.corner_rise()            # takes dropDownDelay
        if touch_z is not None:
            z = max(z, touch_z - touchDownPreload)
        return z
