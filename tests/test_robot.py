"""Unit tests for the robot code: no simulator, no hardware."""
import dataclasses, sys, types

import pytest

from venom.robot import calibration, constants as k, kinematics as ik
from venom.robot.config import RobotConfig
from venom.robot.quadruped import Quadruped
from venom.robot.runner import drive


class FakeServo:
    angle = None
    def set_pulse_width_range(self, lo, hi): pass


class FakeKit:
    def __init__(self, address): self.address, self.servo = address, [FakeServo() for _ in range(16)]


class FakeHardware:
    """Boards that remember what they were told, an IMU that reads level, a clock that counts."""
    def __init__(self):
        self.kit1, self.kit2, self.now = FakeKit(0x40), FakeKit(0x41), 0.0
    def imu_read(self): return (0.0, 0.0, 0.0)
    def sleep(self, dt): self.now += dt


def make(cfg=None):
    hw = FakeHardware()
    q = Quadruped(k.servoId, hw=hw, cfg=cfg)
    q.setParams(k.dirVector, k.FixedPoints)
    q.go2CreepStartPosition()
    return q, hw


# --- calibration ---

@pytest.mark.parametrize("direction", [1, -1])
def test_calibration_round_trip(direction):
    for angle in (-37.5, 0.0, 12.25, 80.0):
        raw = calibration.ik_to_raw(angle, direction, 95)
        assert calibration.raw_to_ik(raw, direction, 95) == pytest.approx(angle)


def test_clamp_raw():
    assert calibration.clamp_raw(90) == (90, False)
    assert calibration.clamp_raw(181) == (180, True)
    assert calibration.clamp_raw(-3) == (0, True)


def test_every_servo_is_in_range_in_the_creep_stance():
    q, hw = make()
    for kit in (hw.kit1, hw.kit2):
        for s in kit.servo:
            assert s.angle is None or 0 < s.angle < 180
    assert q.stats == {"servo_clamps": 0, "ik_failures": 0}


# --- kinematics ---

def test_inverse_kinematics_reaches_the_creep_stance():
    c = RobotConfig().creep
    *_, ok = ik.getInverse(c.default_x, c.y_min, c.default_z)
    assert ok


def test_unreachable_target_is_counted_not_raised():
    q, _ = make()
    q.Legs[0].setLegPos(100, 100, -100)
    assert q.stats["ik_failures"] == 1


# --- config ---

def test_config_is_frozen_and_replace_copies():
    cfg = RobotConfig()
    with pytest.raises(dataclasses.FrozenInstanceError):
        cfg.creep.default_z = -19
    tall = cfg.replace("creep", default_z=-19)
    assert tall.creep.default_z == -19 and cfg.creep.default_z == -17
    assert tall.trot == cfg.trot


def test_changing_the_config_changes_the_stance():
    q, hw = make()
    q.cfg = q.cfg.replace("creep", default_z=-19)
    q.go2CreepStartPosition()
    assert all(leg.z == -19 for leg in q.Legs)


# --- gaits as generators ---

ALL_MODES = [k.CREEP, k.TROT, k.TROT_BACK, k.CREEP_DYN, k.CREEP_TURN_LEFT, k.CREEP_TURN_RIGHT,
             k.SPOT_ROTATE_LEFT, k.SPOT_ROTATE_RIGHT, k.CREEP_SIDE_LEFT, k.CREEP_SIDE_RIGHT]


@pytest.mark.parametrize("mode", ALL_MODES)
def test_a_gait_yields_positive_waits_and_returns_true(mode):
    q, hw = make()
    gait, waits = q.cycle(mode), []
    try:
        while True:
            waits.append(next(gait))
    except StopIteration as done:
        assert done.value is True
    assert waits and all(isinstance(w, float) and w > 0 for w in waits)


@pytest.mark.parametrize("mode", ALL_MODES)
def test_walk_once_sleeps_exactly_what_the_gait_yields(mode):
    q, hw = make()
    expect = sum(q.cycle(mode))                 # a second robot would differ; the same one repeats the cycle
    q2, hw2 = make()
    q2.walkOnce(mode)
    assert hw2.now == pytest.approx(expect)


def test_unknown_mode_returns_false():
    q, _ = make()
    assert q.walkOnce(99) is False


def test_drive_returns_the_generators_value():
    def g():
        yield 0.1
        yield 0.2
        return "done"
    slept = []
    assert drive(g(), slept.append) == "done" and slept == [0.1, 0.2]


# --- the real-robot path (boards stubbed) ---

def test_real_hardware_opens_the_boards_on_first_use(monkeypatch):
    opened = []
    board, busio, kit = (types.ModuleType(n) for n in ("board", "busio", "adafruit_servokit"))
    board.SCL_1 = board.SDA_1 = 0
    busio.I2C = lambda *a: None
    kit.ServoKit = lambda **kw: opened.append(kw["address"]) or FakeKit(kw["address"])
    for name, mod in (("board", board), ("busio", busio), ("adafruit_servokit", kit)):
        monkeypatch.setitem(sys.modules, name, mod)
    monkeypatch.setattr(k, "kit1", None)
    monkeypatch.setattr(k, "kit2", None)
    slept = []
    monkeypatch.setattr("time.sleep", slept.append)
    q = Quadruped(k.servoId)                    # default hardware: the robot's
    assert opened == []                         # nothing opened yet
    q.setParams(k.dirVector, k.FixedPoints)
    assert sorted(opened) == [0x40, 0x41]
    q.go2CreepStartPosition()
    assert q.walkOnce(k.CREEP) and sum(slept) == pytest.approx(3.0)


# --- low-level control, reset, stepper ---

def test_set_joint_targets_goes_through_calibration():
    q, hw = make()
    q.set_joint_targets([[0, 0, 0]] * 4)
    for n, kit in ((0, hw.kit2), (1, hw.kit2), (2, hw.kit1), (3, hw.kit1)):
        for j in range(3):
            idx = k.servoId[n*3 + j]
            want, _ = calibration.clamp_raw(calibration.ik_to_raw(0, k.dirVector[n*3 + j], k.FixedPoints[n*3 + j]))
            assert kit.servo[idx].angle == want
    assert (q.commanded_angles() == 0).all()


def test_joint_targets_past_the_servo_travel_are_limited_and_counted():
    q, hw = make()
    q.reset_stats()
    q.set_joint_targets([[500, 0, 0]] + [[0, 0, 0]] * 3)
    assert q.stats["servo_clamps"] == 1
    assert hw.kit2.servo[k.servoId[0]].angle in (0, 180)


def test_set_foot_targets_reports_unreachable_legs():
    q, _ = make()
    c = q.cfg.creep
    flags = q.set_foot_targets([(c.default_x, c.y_min, c.default_z)] * 3 + [(100, 100, -100)])
    assert flags == [True, True, True, False] and q.stats["ik_failures"] == 1


def test_reset_restores_the_power_up_state():
    q, hw = make()
    q.walkOnce(k.CREEP_SIDE_LEFT)
    q.slopeLevelling, q.levelPitch = True, 5.0
    q.Legs[0].Z_STEP_UP_HEIGHT = -9
    q.Legs[0].setLegPos(100, 100, -100)
    q.reset()
    fresh, _ = make()
    assert q.footY == fresh.footY and q.slopeLevelling is False and q.levelPitch == 0.0
    assert q.Legs[0].Z_STEP_UP_HEIGHT == fresh.Legs[0].Z_STEP_UP_HEIGHT
    assert q.stats == {"servo_clamps": 0, "ik_failures": 0}
    assert q.spotRotateDirection is None


def test_stepper_spends_exactly_the_time_it_is_given_across_cycles():
    from venom.robot.runner import Stepper
    q, hw = make()
    cycle_time = sum(q.cycle(k.TROT))
    q2, hw2 = make()
    stepper = Stepper(lambda: q2.cycle(k.TROT))
    for _ in range(300):
        stepper.run_for(0.02, hw2.sleep)
    assert hw2.now == pytest.approx(6.0)
    assert 6.0 / cycle_time > 3          # it went through several cycles
