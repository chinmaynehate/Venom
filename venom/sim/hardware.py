"""The robot's hardware interface (venom/robot/hardware.py) on the simulator: two fake servo
boards whose writes become actuator targets, the IMU model, and a clock that steps the physics.
Nothing is patched: Quadruped is simply given a SimHardware."""
import contextlib, io


class _Servo:
    def __init__(self, kit, ch): self.kit, self.ch, self._a = kit, ch, None
    def set_pulse_width_range(self, lo, hi): pass
    @property
    def angle(self): return self._a
    @angle.setter
    def angle(self, v): self._a = v; self.kit.world._on_write(self.kit, self.ch, v)


class FakeServoKit:
    """A PCA9685 board: `kit.servo[ch].angle = deg` drives a MuJoCo actuator through the world."""
    def __init__(self, world, channels=16, address=0x40):
        self.world, self.address = world, address
        self.servo = [_Servo(self, c) for c in range(channels)]


class SimHardware:
    """The hardware interface (venom/robot/hardware.py) on MuJoCo: two fake servo boards whose
    writes become actuator targets, the IMU model, and a clock that steps the physics."""

    def __init__(self, world):
        self.world = world
        self.kit1 = FakeServoKit(world, address=0x40)       # legs C, D
        self.kit2 = FakeServoKit(world, address=0x41)       # legs A, B

    def imu_read(self):
        return self.world.imu_read()

    def sleep(self, dt):
        self.world.advance(dt)


def make_robot(world):
    """The unmodified Quadruped on this world's simulated hardware, set up and bound to the
    servo mapping.  Returns (venom, constants)."""
    with contextlib.redirect_stdout(io.StringIO()):
        from venom.robot import constants as k
        from venom.robot.quadruped import Quadruped
    venom = Quadruped(k.servoId, hw=SimHardware(world))
    venom.setParams(k.dirVector, k.FixedPoints)
    world.bind(venom)
    return venom, k
