"""The sim against its recorded behaviour: golden traces for every gait (sim/golden/)."""
import os, sys
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sim"))
pytest.importorskip("mujoco")
import golden


@pytest.mark.parametrize("name", list(golden.SCENARIOS))
def test_golden_trace(name):
    import json
    with open(os.path.join(golden.GOLDEN, name + ".json")) as f:
        recorded = json.load(f)
    differences = golden.compare(golden.run(name, golden.SCENARIOS[name]), recorded, loose=1000.0)
    assert not differences, differences


# --- the physics, headless ---

def _world(**kw):
    from venom import sim
    world = sim.Physics(**kw)                     # no metrics, no rendering
    venom, k = sim.make_robot(world)
    venom.go2CreepStartPosition()
    world.snap_to_ctrl()
    world.advance(0.3)
    return world, venom, k


def test_physics_alone_walks():
    world, venom, k = _world(imu="ideal")
    x0 = world.trunk_pose()[0][0]
    for _ in range(3):
        venom.walkOnce(k.CREEP)
    assert world.trunk_pose()[0][0] - x0 > 0.03


def test_reset_gives_the_same_episode_twice():
    world, venom, k = _world()
    def episode(seed):
        world.reset(seed=seed)
        venom.reset()
        world.snap_to_ctrl()
        world.advance(0.3)
        for mode in (k.CREEP_DYN, k.TROT):
            venom.walkOnce(mode)
        return world.d.qpos.copy(), world.d.time
    a, b, c = episode(3), episode(3), episode(4)
    assert (a[0] == b[0]).all() and a[1] == b[1]
    assert not (a[0] == c[0]).all()               # another seed: other IMU noise, other touch-downs


def test_low_level_foot_targets_hold_the_stance():
    import numpy as np
    world, venom, k = _world(imu="ideal")
    c = venom.cfg.creep
    feet = np.array([(c.default_x, y, c.default_z) for y in venom.footY])
    h0 = world.trunk_pose()[0][2]
    for _ in range(100):                          # 2 s at 50 Hz
        venom.set_foot_targets(feet)
        world.advance(0.02)
    pose, _, roll, pitch = world.trunk_pose()
    assert abs(pose[2] - h0) < 0.01 and abs(roll) < 2 and abs(pitch) < 2


def test_actuation_delay_postpones_the_servo_move():
    def first_move_time(delay):
        world, venom, k = _world(imu="ideal")
        world.actuation_delay = delay
        before = world.d.ctrl.copy()
        venom.set_joint_targets(venom.commanded_angles() + 20)
        t0 = world.d.time
        while (world.d.ctrl == before).all():
            world.advance(world.dt)
        return world.d.time - t0
    assert first_move_time(0.0) < 0.005
    assert 0.04 <= first_move_time(0.05) < 0.06


@pytest.mark.parametrize("quality", ["fast", "faster"])
def test_fast_presets_walk_like_the_accurate_one_on_flat_ground(quality):
    def walk(q):
        world, venom, k = _world(imu="ideal", quality=q)
        x0 = world.trunk_pose()[0]
        for _ in range(3):
            venom.walkOnce(k.TROT)
        for _ in range(2):
            venom.walkOnce(k.CREEP)
        return (world.trunk_pose()[0] - x0)[:2]
    ref, got = walk("accurate"), walk(quality)
    assert abs(got[0] - ref[0]) < 0.05 * abs(ref[0]) and abs(got[1] - ref[1]) < 0.05
