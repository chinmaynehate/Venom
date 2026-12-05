"""Golden traces: pin down what the robot code does, so it can be refactored safely.

Each scenario drives the gait code in the sim (flat ground, or a ramp / bumps for the IMU
feedback gaits) and records every servo write with its sim timestamp, every IMU read, and the
outcome (pose, distance, peak tilt, servo clamps).  The traces in sim/golden/ were recorded from
the original blocking Quadruped.py (time.sleep patched to advance the sim); the refactored
code (gaits as generators driven by a runner) has to reproduce them.

  .venv/bin/python sim/golden.py            # check every scenario against sim/golden/*.json
  .venv/bin/python sim/golden.py --record   # (re)record them: only when behaviour changes on purpose
  .venv/bin/python sim/golden.py -k trot    # only scenarios whose name contains this

Tolerances: times 1 us, servo angles 1e-6 deg, pose 1e-6 m / deg.  The sim is deterministic on a
machine (the IMU noise is seeded); another CPU or MuJoCo build can differ in the last digits,
which the --loose factor (default 1) widens: --loose 1000 for a cross-machine check.
"""
import argparse, contextlib, io, json, math, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import venom.sim as vsim
from sim_window import FAMILY, mode_ids, needs_creep_stance

GOLDEN = os.path.join(HERE, "golden")
FAMILY = {**FAMILY, "creep_dyn": "creep"}
ALL_GAITS = ["creep", "trot", "trot_back", "creep_dyn", "creep_turn_left", "creep_turn_right",
             "spot_rotate_left", "spot_rotate_right", "side_left", "side_right"]

# name -> dict(steps=[(gait, cycles)], terrain, level, slope)
SCENARIOS = {}
for g in ALL_GAITS:
    SCENARIOS[f"gait_{g}"] = dict(steps=[(g, 2 if g == "creep_dyn" else 3)])
SCENARIOS["switch_mix"] = dict(steps=[("creep", 1), ("trot", 2), ("spot_rotate_left", 1), ("side_right", 1),
                                      ("creep_turn_left", 1), ("trot_back", 1), ("creep_dyn", 1),
                                      ("spot_rotate_right", 1), ("side_left", 1), ("creep_turn_right", 1)])
SCENARIOS["level_slope15"] = dict(steps=[("creep", 3), ("side_left", 1), ("spot_rotate_left", 1)], slope=15, level=True)
SCENARIOS["dyn_bumps"] = dict(steps=[("creep_dyn", 2)], terrain=("rough", 0.02, 1, 0.25, 2.0, "bumps", 10.0))


def run(name, sc):
    """Run one scenario; returns the trace dict."""
    slope = sc.get("slope")
    terrain, start_z, start_pitch = sc.get("terrain"), vsim.vm.START_Z, 0.0
    if slope:                                              # start on a ramp, as run_gait.py --on-slope
        length = 1.0 + 0.30 / math.cos(math.radians(slope))
        terrain = ("ramp", slope, -0.30, length)
        start_z += 0.30 * math.tan(math.radians(slope))
        start_pitch = slope
    world = vsim.SimWorld(terrain=terrain, quality="accurate")
    writes, imu_reads = [], []
    real_write, real_imu = world._on_write, world.imu_read
    def on_write(kit, ch, raw):
        writes.append([round(world.d.time, 6), kit.address, ch, round(raw, 6)])
        real_write(kit, ch, raw)
    def imu_read():
        imu_reads.append(round(world.d.time, 6))
        return real_imu()
    world._on_write, world.imu_read = on_write, imu_read
    out = io.StringIO()
    venom, k = vsim.make_robot(world)
    modes = {**mode_ids(k), "creep_dyn": k.CREEP_DYN}
    venom.slopeLevelling = bool(sc.get("level"))
    venom.go2CreepStartPosition()
    world.snap_to_ctrl(start_z, start_pitch)
    world.advance(0.5)
    p0, yaw0, *_ = world.trunk_pose()
    t0 = world.d.time
    world.max_tilt = 0.0
    family, cycles = "creep", 0
    with contextlib.redirect_stdout(out):
        for gait, n in sc["steps"]:
            if needs_creep_stance(family, FAMILY[gait]):
                venom.go2CreepStartPosition(); world.advance(0.4)
            family = FAMILY[gait]
            for _ in range(n):
                venom.walkOnce(modes[gait]); cycles += 1
    p1, yaw1, roll, pitch = world.trunk_pose()
    return {"name": name, "cycles": cycles,
            "result": {"sim_time": world.d.time - t0, "x": float(p1[0] - p0[0]), "y": float(p1[1] - p0[1]),
                       "z": float(p1[2]), "yaw": yaw1 - yaw0, "roll": roll, "pitch": pitch,
                       "peak_tilt": world.max_tilt, "clamps": venom.stats["servo_clamps"],
                       "unmapped_writes": world.warnings, "writes": len(writes), "imu_reads": len(imu_reads)},
            "writes": writes, "imu_reads": imu_reads}


def compare(new, old, loose=1.0):
    """List of differences between two traces (empty = match)."""
    bad = []
    tol_t, tol_a, tol_p = 1e-6 * loose, 1e-6 * loose, 1e-6 * loose
    for key, tol in (("sim_time", tol_t), ("x", tol_p), ("y", tol_p), ("z", tol_p), ("yaw", 1e-4 * loose),
                     ("roll", 1e-4 * loose), ("pitch", 1e-4 * loose), ("peak_tilt", 1e-4 * loose)):
        if abs(new["result"][key] - old["result"][key]) > tol:
            bad.append(f"{key}: {new['result'][key]:.6f} vs golden {old['result'][key]:.6f}")
    for key in ("clamps", "unmapped_writes", "writes", "imu_reads"):
        if new["result"][key] != old["result"][key]:
            bad.append(f"{key}: {new['result'][key]} vs golden {old['result'][key]}")
    if len(new["writes"]) == len(old["writes"]):
        for i, (a, b) in enumerate(zip(new["writes"], old["writes"])):
            if a[1] != b[1] or a[2] != b[2] or abs(a[0] - b[0]) > tol_t or abs(a[3] - b[3]) > tol_a:
                bad.append(f"servo write #{i}: {a} vs golden {b}")
                break
    if len(new["imu_reads"]) == len(old["imu_reads"]):
        for i, (a, b) in enumerate(zip(new["imu_reads"], old["imu_reads"])):
            if abs(a - b) > tol_t:
                bad.append(f"IMU read #{i} at {a} vs golden {b}")
                break
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", action="store_true", help="write the traces (overwrites sim/golden/)")
    ap.add_argument("-k", help="only scenarios whose name contains this")
    ap.add_argument("--loose", type=float, default=1.0, help="widen the tolerances by this factor")
    a = ap.parse_args()
    os.makedirs(GOLDEN, exist_ok=True)
    failed = []
    for name, sc in SCENARIOS.items():
        if a.k and a.k not in name:
            continue
        t = time.time()
        tr = run(name, sc)
        path = os.path.join(GOLDEN, name + ".json")
        r = tr["result"]
        line = f"{name:22s} {tr['cycles']:2d} cycles, {r['sim_time']:6.1f} s sim, {r['writes']:5d} writes, {r['imu_reads']:5d} IMU reads"
        if a.record:
            with open(path, "w") as f:
                json.dump(tr, f, separators=(",", ":"))
            print(f"recorded {line}  ({time.time() - t:.0f} s)")
            continue
        if not os.path.exists(path):
            failed.append(f"{name}: no golden trace (run with --record)"); print("MISSING ", line); continue
        with open(path) as f:
            bad = compare(tr, json.load(f), a.loose)
        print(("ok      " if not bad else "DIFFERS ") + line + f"  ({time.time() - t:.0f} s)")
        for b in bad:
            print("   ", b)
        if bad:
            failed.append(name)
    if not a.record:
        print("ALL OK" if not failed else f"FAILED: {', '.join(failed)}")
        sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
