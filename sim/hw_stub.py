"""Stub the Raspberry Pi / Jetson hardware modules so the project's own kinematics
and Quadruped's default RealHardware can be exercised on a laptop (no motion, no sim). Call install() first."""
import sys, os, types

SRC = os.path.join(os.path.dirname(__file__), "..", "src", "Quadruped")


def install():
    class _Servo:
        angle = None
        def set_pulse_width_range(self, lo, hi): pass
    class _ServoKit:
        def __init__(self, **kw): self.servo = [_Servo() for _ in range(16)]
    for name in ("board", "busio", "adafruit_servokit"):
        sys.modules.setdefault(name, types.ModuleType(name))
    sys.modules["board"].SCL_1 = sys.modules["board"].SDA_1 = 0
    sys.modules["busio"].I2C = lambda *a, **k: None
    sys.modules["adafruit_servokit"].ServoKit = _ServoKit
    for p in (SRC, os.path.join(SRC, "Core")):
        p = os.path.abspath(p)
        if p not in sys.path:
            sys.path.insert(0, p)
