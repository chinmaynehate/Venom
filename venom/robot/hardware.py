"""What the gait code needs from the outside world, in one place.

Quadruped takes a `hw` object with four members:

    hw.kit1, hw.kit2    the two PCA9685 servo boards (adafruit ServoKit API: kit.servo[ch].angle = deg);
                        kit1 (0x40) drives legs C and D, kit2 (0x41) legs A and B
    hw.imu_read()       -> (yaw, pitch, roll) in degrees
    hw.sleep(dt)        let dt seconds pass: wait on the robot, step the physics in the sim

Gaits never sleep or read the IMU themselves.  They are generators that `yield dt` wherever the
servos need dt seconds to move (see runner.py), and read the IMU through hw.  RealHardware is
the robot; venom/sim/hardware.py has SimHardware for MuJoCo.
"""
import time


class RealHardware:
    """The robot: servo boards on I2C, the RTIMULib thread in drivers/imu.py, real time."""

    def __init__(self):
        self._kits = None

    def _open(self):
        from . import constants
        constants.initHardware()                 # opens the I2C bus and both boards, once
        self._kits = (constants.kit1, constants.kit2)

    @property
    def kit1(self):
        if self._kits is None:
            self._open()
        return self._kits[0]

    @property
    def kit2(self):
        if self._kits is None:
            self._open()
        return self._kits[1]

    def imu_read(self):
        from .drivers import imu
        return imu.read()

    def sleep(self, dt):
        time.sleep(dt)
