"""Sanity tests for the barebone model. Run: .venv/bin/python sim/test_model.py [--render out.png]"""
import sys, math, io, contextlib
import numpy as np
import mujoco
import hw_stub, venom_model as vm

hw_stub.install()
with contextlib.redirect_stdout(io.StringIO()):
    import kinematics as ik            # the project's real IK

def leg_joint_angles(x, y, z):
    """cm leg-frame target -> (yaw, femur, knee) in radians, via the real getInverse."""
    t1, t2, t3, ok = ik.getInverse(x, y, z)
    assert ok, f"IK failed for {(x, y, z)}"
    return math.radians(t1), math.radians(t2), math.radians(t3 - 90)

def set_pose(m, d, targets):
    """targets: dict leg -> (x,y,z) cm. Sets qpos directly (kinematic check)."""
    for n, p in targets.items():
        for j, a in zip(("yaw", "femur", "knee"), leg_joint_angles(*p)):
            d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{j}_{n}")]] = a

def expected_tip_in_trunk(n, p):
    """Where the foot physically lands: the IK target pushed out radially by the bracket offset R1
    that the code's IK does not model."""
    x, y, z = (v * vm.CM for v in p)
    k = 1 + vm.R1 / math.hypot(x, y)
    return vm.leg_to_trunk(n, x * k, y * k, z)

def test_kinematics(m):
    d = mujoco.MjData(m)
    worst = 0
    for p in [(7, -2, -18), (7, 5, -18), (7, 1.5, -12), (13.9, 0, -19.1), (9, -3, -15)]:
        mujoco.mj_resetData(m, d)
        d.qpos[:3] = 0; d.qpos[3:7] = [1, 0, 0, 0]
        set_pose(m, d, {n: p for n in vm.LEG_NAMES})
        mujoco.mj_forward(m, d)
        for n in vm.LEG_NAMES:
            got = d.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"tip_{n}")]
            err = np.abs(got - expected_tip_in_trunk(n, p)).max()
            worst = max(worst, err)
    print(f"[kinematics] worst foot-tip error vs IK target (+R1 radial offset): {worst*1000:.4f} mm")
    assert worst < 1e-4

def test_ik_range(m):
    """The robot's IK against the model over the leg's whole workspace (1 cm grid): wherever
    getInverse says a target is reachable, the model's foot lands on it.  Unreachable targets
    must be reported as such, not return bad angles."""
    d = mujoco.MjData(m)
    worst, n_ok, n_all = 0.0, 0, 0
    for x in range(3, 18):
        for y in range(-8, 10):
            for z in range(-26, -8):
                n_all += 1
                if not ik.getInverse(x, y, z)[3]:
                    continue
                n_ok += 1
                mujoco.mj_resetData(m, d)
                d.qpos[:3] = 0; d.qpos[3:7] = [1, 0, 0, 0]
                set_pose(m, d, {n: (x, y, z) for n in vm.LEG_NAMES})
                mujoco.mj_kinematics(m, d)
                for n in vm.LEG_NAMES:
                    got = d.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"tip_{n}")]
                    worst = max(worst, np.abs(got - expected_tip_in_trunk(n, (x, y, z))).max())
    print(f"[ik range] {n_ok}/{n_all} grid targets reachable; worst foot error {worst*1000:.4f} mm")
    assert n_ok > 0.8 * n_all and worst < 1e-4


def test_gait_servo_range():
    """Every foot position the gaits command (stance and lifted, both ends of each leg's own
    stride) is reachable and within its servo's 0-180 deg travel, for the current constants."""
    import constants as k
    c, t, sr, cs, lv = k.Creep(), k.Trot(), k.SpotRotate(), k.CreepSide(), k.SlopeLevel()
    from Quadruped import Leg                            # importable without hardware
    lift = Leg().Z_STEP_UP_HEIGHT                        # creep / spot rotate / sideways foot lift
    ends = lambda lo, hi: {0: (lo, hi), 3: (lo, hi), 1: (-hi, -lo), 2: (-hi, -lo)}   # A,D / B,C mirrored
    cases = [("creep", c.DEFAULT_X, ends(c.Y_MIN, c.Y_MAX), (c.DEFAULT_Z, lift)),
             ("creep tall", c.DEFAULT_X, ends(c.Y_MIN, c.Y_MAX), (-19, lift)),
             ("trot", t.DEFAULT_X, ends(t.Y_MIN, t.Y_MAX), (t.DEFAULT_Z, t.Z_STEP_UP_HEIGHT)),
             ("levelling", c.DEFAULT_X, ends(c.Y_MIN, c.Y_MAX),
              (lv.Z_BOTTOM, lv.Z_BOTTOM + lv.STEP_HEIGHT, lv.Z_TOP, lv.Z_TOP + lv.STEP_HEIGHT)),
             ("spot rotate", c.DEFAULT_X, {n: (-sr.Y_MAX, sr.Y_MAX) for n in range(4)}, (c.DEFAULT_Z, lift)),
             ("sideways", c.DEFAULT_X, {n: (-cs.Y_MAX, cs.Y_MAX) for n in range(4)}, (c.DEFAULT_Z, lift))]
    bad = []
    for name, x, yr, zs in cases:
        for leg in range(4):
            for y in yr[leg]:
                for z in zs:
                    t1, t2, t3, ok = ik.getInverse(x, y, z)
                    raw = [a * k.dirVector[leg*3 + j] + k.FixedPoints[leg*3 + j] for j, a in enumerate((t1, t2, t3))]
                    if not ok or not all(0 < r < 180 for r in raw):
                        bad.append(f"{name} leg {'ABCD'[leg]} at {(x, y, z)}: " + ("unreachable" if not ok else
                                   f"servo angles {[round(float(r), 1) for r in raw]}"))
    print(f"[gait servo range] {len(cases)} gaits checked" + (": " + "; ".join(bad) if bad else ", all within 0-180 deg"))
    assert not bad


def test_stand(m, render=None):
    d = mujoco.MjData(m)
    pose = {"A": (7, -2, -18), "B": (7, 2, -18), "C": (7, -1.5, -18), "D": (7, 1.5, -18)}  # ~go2CreepStartPosition
    ctrl = np.zeros(m.nu)
    for n, p in pose.items():
        for j, a in zip(("yaw", "femur", "knee"), leg_joint_angles(*p)):
            ctrl[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{j}_{n}")] = a
    d.ctrl[:] = ctrl
    set_pose(m, d, pose); d.qpos[2] = 0.20
    log = []
    for i in range(int(3.0 / m.opt.timestep)):
        mujoco.mj_step(m, d)
        if i % 500 == 0: log.append((d.time, d.qpos[2]))
    h = d.qpos[2]
    w, x, y, z = d.qpos[3:7]
    roll = math.degrees(math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)))
    pitch = math.degrees(math.asin(max(-1, min(1, 2*(w*y-z*x)))))
    contacts = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, c.geom2 if c.geom1 == 0 else c.geom1)
                for c in d.contact[:d.ncon] if 0 in (c.geom1, c.geom2)}
    print(f"[stand] after 3s: height={h*100:.1f} cm roll={roll:.1f} pitch={pitch:.1f} "
          f"drift={np.hypot(*d.qpos[:2])*100:.1f} cm feet on floor={sorted(contacts)}")
    assert 0.12 < h < 0.22 and abs(roll) < 10 and abs(pitch) < 10
    assert {"foot_A", "foot_B", "foot_C", "foot_D"} <= contacts, "not standing on all 4 feet"
    if render:
        with mujoco.Renderer(m, 720, 1280) as r:
            cam = mujoco.MjvCamera(); cam.lookat[:] = [0, 0, 0.08]; cam.distance = 0.9; cam.azimuth = 135; cam.elevation = -20
            r.update_scene(d, cam)
            from PIL import Image; Image.fromarray(r.render()).save(render); print("[render] saved", render)
    return d

def test_exports(m):
    """model/ (sim/export_model.py) matches the sim's model: MJCF, URDF and the stand keyframe."""
    import os
    M = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "model")
    stale = "model/ is out of date with venom_model.py: rerun sim/export_model.py"
    mj = mujoco.MjModel.from_xml_path(os.path.join(M, "venom.xml"))
    floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")       # only in the sim's scene
    robot_geoms = [g for g in range(m.ngeom) if g != floor]
    assert (mj.nbody, mj.njnt, mj.ngeom) == (m.nbody, m.njnt, len(robot_geoms)), stale
    for a in ("body_pos", "body_quat", "body_mass", "body_ipos", "body_inertia", "jnt_range"):
        assert np.allclose(getattr(mj, a), getattr(m, a), atol=1e-6), f"{a}: {stale}"
    for a in ("geom_pos", "geom_size", "geom_rgba"):
        assert np.allclose(getattr(mj, a), getattr(m, a)[robot_geoms], atol=1e-6), f"{a}: {stale}"
    # URDF, loaded by MuJoCo's own URDF parser: same mass and the same foot positions
    urdf = open(os.path.join(M, "venom.urdf")).read().replace('<robot name="venom">',
        '<robot name="venom"><mujoco><compiler meshdir="%s" strippath="false" discardvisual="false" '
        'fusestatic="false" balanceinertia="false"/></mujoco>' % os.path.abspath(M), 1)
    ur = mujoco.MjModel.from_xml_string(urdf)
    assert abs(ur.body_mass.sum() - m.body_subtreemass[1]) < 1e-5, f"URDF mass: {stale}"
    dm, du = mujoco.MjData(m), mujoco.MjData(ur)
    rng = np.random.default_rng(0)
    worst = 0.0
    for _ in range(20):
        dm.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
        for n in vm.LEG_NAMES:
            for j in ("yaw", "femur", "knee"):
                jm = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{j}_{n}")
                q = rng.uniform(*m.jnt_range[jm])
                dm.qpos[m.jnt_qposadr[jm]] = q
                du.qpos[ur.jnt_qposadr[mujoco.mj_name2id(ur, mujoco.mjtObj.mjOBJ_JOINT, f"{j}_{n}")]] = q
        mujoco.mj_forward(m, dm); mujoco.mj_forward(ur, du)
        for n in vm.LEG_NAMES:
            a = dm.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"tip_{n}")]
            b = du.xpos[mujoco.mj_name2id(ur, mujoco.mjtObj.mjOBJ_BODY, f"foot_{n}")]
            worst = max(worst, float(np.abs(a - b).max()))
    assert worst < 1e-5, f"URDF foot tips off by {worst*1000:.3f} mm: {stale}"
    # scene.xml: the robot stands still from the "stand" keyframe
    sc = mujoco.MjModel.from_xml_path(os.path.join(M, "scene.xml"))
    d = mujoco.MjData(sc)
    mujoco.mj_resetDataKeyframe(sc, d, 0)
    z0 = d.qpos[2]
    while d.time < 1.0:
        mujoco.mj_step(sc, d)
    assert abs(d.qpos[2] - z0) < 0.005, f"stand keyframe sagged {abs(d.qpos[2] - z0)*100:.1f} cm"
    print(f"exports: MJCF matches, URDF mass {ur.body_mass.sum():.3f} kg, foot tips within {worst*1e6:.1f} um; "
          f"stand holds at {d.qpos[2]*100:.1f} cm")


if __name__ == "__main__":
    m = vm.load()
    print(f"model: {m.nbody} bodies, {m.njnt} joints, {m.nu} actuators, mass {m.body_subtreemass[1]:.2f} kg")
    test_kinematics(m)
    test_ik_range(m)
    test_gait_servo_range()
    test_stand(m, render=sys.argv[sys.argv.index("--render")+1] if "--render" in sys.argv else None)
    test_exports(m)
    print("ALL OK")
