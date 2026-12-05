"""Regression tests for the sim demos: each runs headless and its results are checked.

  .venv/bin/python sim/test_demos.py               # all cases, in parallel; exit code 1 on a failure
  .venv/bin/python sim/test_demos.py -k creep_dyn  # only the cases whose name contains this
  .venv/bin/python sim/test_demos.py --list        # list the cases
  .venv/bin/python -m pytest sim/test_demos.py -n auto   # the same cases under pytest (+ pytest-xdist)

Every case runs a demo script (run_gait.py, demo.py, teleop.py --script, test_model.py) as its
own process with --summary, and checks the JSON it writes:
  * it reaches its goal (or, for the open-loop gaits on rough ground, passes close to it);
  * no servo clamps, no writes to unmapped servos, no fall (peak tilt below a bound);
  * it is not much slower than it was when the bounds were set (time / distance budgets,
    with ~30-50 % margin over the measured values, so physics noise does not trip them).
The physics is deterministic on one machine; another CPU or MuJoCo version can shift the
numbers a little, which the margins allow for.  If a change makes a demo legitimately faster
or slower, re-measure and update the bounds here.
"""
import argparse, json, os, subprocess, sys, tempfile, time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
PY = sys.executable


def gait(name, *args, status=("reached",), max_time=None, max_miss=None, max_tilt=20.0):
    """A run_gait.py case: goal status in `status`, goal reached within max_time s (sim)."""
    return dict(name=name, script="run_gait.py", args=list(args), kind="gait", status=status, max_time=max_time,
                max_miss=max_miss, max_tilt=max_tilt)


def demo(name, *args, goals=1, max_time=None, max_tilt=25.0, max_miss=None):
    """A demo.py case (autonomous walk to the goal(s))."""
    return dict(name=name, script="demo.py", args=["--headless", *args], kind="demo", goals=goals,
                max_time=max_time, max_tilt=max_tilt, max_miss=max_miss)


CASES = [
    # --- each gait on flat ground, to its default goal ---
    gait("creep", "--gait", "creep", max_time=60),
    gait("trot", "--gait", "trot", "--reach", "0.15", max_time=20),   # drifts ~8 cm sideways over the metre
    gait("trot_back", "--gait", "trot_back", max_time=20),
    gait("creep_turn_left", "--gait", "creep_turn_left", max_time=70),
    gait("creep_turn_right", "--gait", "creep_turn_right", max_time=70),
    gait("spot_rotate_left", "--gait", "spot_rotate_left", status=("facing",), max_time=40),
    gait("spot_rotate_right", "--gait", "spot_rotate_right", status=("facing",), max_time=40),
    gait("side_left", "--gait", "side_left", max_time=40),
    gait("side_right", "--gait", "side_right", max_time=40),
    gait("creep_dyn", "--gait", "creep_dyn", max_time=140),
    # --- slopes ---
    gait("slope10_creep", "--gait", "creep", "--slope", "10", "--on-slope", max_time=60, max_tilt=25),
    gait("slope10_creep_dyn", "--gait", "creep_dyn", "--slope", "10", "--on-slope",
         status=("reached", "passed"), max_time=130, max_miss=25, max_tilt=25),
    gait("slope15_levelling", "--gait", "creep", "--slope", "15", "--on-slope", "--level", max_time=60),
    # --- rough ground (open loop: passing close to the goal counts) ---
    gait("bumps5_creep", "--gait", "creep", "--rough", "5", status=("reached", "passed"), max_time=90, max_miss=25),
    gait("stairs4_tall_creep", "--gait", "creep", "--terrain", "stairs", "--rough", "4", "--stance", "-19",
         status=("reached", "passed"), max_time=95, max_miss=30),
    # CREEP_DYN touch-down search: distance in a fixed time (it veers, so no goal)
    gait("bumps5_creep_dyn_120s", "--gait", "creep_dyn", "--rough", "5", "--no-goal", "--seconds", "120",
         status=(None,)),
    gait("gravel6_creep_dyn_120s", "--gait", "creep_dyn", "--terrain", "gravel", "--rough", "6", "--stance", "-19",
         "--no-goal", "--seconds", "120", status=(None,)),
    # --- autonomous demo (steering + stall recovery) ---
    demo("demo_gravel8", max_time=220),
    demo("demo_flat_waypoints", "--terrain", "flat", "--goal", "1.0,-0.6", "--goal", "0,0", goals=2, max_time=220),
    demo("demo_flat_odometry", "--terrain", "flat", "--odometry", max_time=120, max_miss=25),
    # --- keyboard driving, scripted keys ---
    dict(name="teleop_script", script="teleop.py", args=["--script", "w:8,wd:8,q:6,a:6,s:5"], kind="teleop",
         gaits={"creep", "creep_turn_right", "spot_rotate_left", "side_left", "trot_back"}, min_cycles=10),
    # --- the model itself (kinematics, standing) ---
    dict(name="model", script="test_model.py", args=[], kind="plain"),
    # --- every switch between two gaits, with the sims' switching rules: no servo clamps ---
    dict(name="transitions", script="test_transitions.py", args=[], kind="plain"),
    # --- servo-write and IMU-read traces of every gait, against the recorded ones (sim/golden/) ---
    dict(name="golden", script="golden.py", args=[], kind="plain"),
]

# Distances measured for the CREEP_DYN timed runs (cm); a case fails below 70 % of these.
MEASURED_DIST = {"bumps5_creep_dyn_120s": 87, "gravel6_creep_dyn_120s": 101}


def run_case(case, tmp):
    out = os.path.join(tmp, case["name"] + ".json")
    cmd = [PY, os.path.join(HERE, case["script"]), *case["args"]]
    if case["kind"] != "plain":
        cmd += ["--summary", out]
    t = time.time()
    p = subprocess.run(cmd, capture_output=True, text=True, cwd=os.path.dirname(HERE))
    wall = time.time() - t
    if p.returncode != 0:
        return [f"exit code {p.returncode}: {(p.stderr or p.stdout).strip().splitlines()[-1:]}"], {}, wall
    if case["kind"] == "plain":
        return ([] if "ALL OK" in p.stdout else ["no 'ALL OK' in its output"]), {}, wall
    with open(out) as f:
        r = json.load(f)
    return check(case, r), r, wall


def check(case, r):
    bad = []
    if r.get("servo_clamps", 0):
        bad.append(f"{r['servo_clamps']} servo clamps")
    if r.get("unmapped_servo_writes", 0):
        bad.append(f"{r['unmapped_servo_writes']} writes to unmapped servos")
    if case.get("max_tilt") is not None and r["peak_tilt_deg"] > case["max_tilt"]:
        bad.append(f"peak tilt {r['peak_tilt_deg']:.1f} > {case['max_tilt']} deg")
    k = case["kind"]
    if k == "gait":
        if r["goal_status"] not in case["status"]:
            bad.append(f"goal {r['goal_status']} (want {' / '.join(map(str, case['status']))})")
        elif r["goal_time"] is not None and case["max_time"] and r["goal_time"] > case["max_time"]:
            bad.append(f"goal after {r['goal_time']:.0f} s > {case['max_time']} s")
        if case.get("max_miss") and r["goal_miss_cm"] is not None and r["goal_miss_cm"] > case["max_miss"]:
            bad.append(f"missed the goal by {r['goal_miss_cm']:.0f} > {case['max_miss']} cm")
        want = MEASURED_DIST.get(case["name"])
        if want and r["dist_cm"] < 0.7 * want:
            bad.append(f"moved {r['dist_cm']:.0f} cm < 70 % of {want} cm")
    elif k == "demo":
        if r["goals_reached"] < case["goals"]:
            bad.append(f"reached {r['goals_reached']} / {case['goals']} goals")
        elif case["max_time"] and r["goal_times"][-1] > case["max_time"]:
            bad.append(f"last goal after {r['goal_times'][-1]:.0f} s > {case['max_time']} s")
        if case.get("max_miss") and r["end_miss_cm"] > case["max_miss"]:
            bad.append(f"ended {r['end_miss_cm']:.0f} cm from the goal > {case['max_miss']} cm")
    elif k == "teleop":
        if r["cycles"] < case["min_cycles"]:
            bad.append(f"{r['cycles']} gait cycles < {case['min_cycles']}")
        missing = case["gaits"] - set(r["gaits"])
        if missing:
            bad.append("gaits never ran: " + ", ".join(sorted(missing)))
    return bad


def brief(case, r):
    if case["kind"] == "gait":
        s = f"{r['goal_status']}" + (f" at {r['goal_time']:.0f} s" if r.get("goal_time") else "")
        if r.get("goal_miss_cm") is not None:
            s += f", {r['goal_miss_cm']:.0f} cm off"
        return s + f"; moved {r['dist_cm']:.0f} cm, tilt {r['peak_tilt_deg']:.0f} deg"
    if case["kind"] == "demo":
        return (f"{r['goals_reached']}/{len(r['goals'])} goals" +
                (f", last at {r['goal_times'][-1]:.0f} s" if r["goal_times"] else "") +
                f", ends {r['end_miss_cm']:.0f} cm off, tilt {r['peak_tilt_deg']:.0f} deg")
    if case["kind"] == "teleop":
        return f"{r['cycles']} cycles, {len(set(r['gaits']))} gaits"
    return ""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-k", help="only the cases whose name contains this")
    ap.add_argument("-j", type=int, default=max(1, (os.cpu_count() or 2) - 1), help="parallel runs")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    cases = [c for c in CASES if not a.k or a.k in c["name"]]
    if a.list:
        for c in cases:
            print(f"{c['name']:26s} {c['script']} {' '.join(c['args'])}")
        return
    t0 = time.time()
    fails = 0
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(a.j) as pool:
        futures = {c["name"]: pool.submit(run_case, c, tmp) for c in cases}
        for c in cases:
            bad, r, wall = futures[c["name"]].result()
            fails += bool(bad)
            print(f"{'FAIL' if bad else 'ok  '} {c['name']:26s} {wall:5.0f} s  " +
                  ("; ".join(bad) if bad else brief(c, r)), flush=True)
    print(f"\n{len(cases) - fails} passed, {fails} failed in {time.time() - t0:.0f} s")
    sys.exit(1 if fails else 0)


# pytest: one test per case (pytest-xdist's -n auto runs them in parallel)
try:
    import pytest

    @pytest.mark.parametrize("case", CASES, ids=[c["name"] for c in CASES])
    def test_demo(case, tmp_path):
        bad, r, _ = run_case(case, str(tmp_path))
        assert not bad, "; ".join(bad)
except ImportError:
    pass


if __name__ == "__main__":
    main()
