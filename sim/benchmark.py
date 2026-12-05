"""Per-scenario numbers for the web page's "Quantified results" table.

  .venv/bin/python sim/benchmark.py            # runs every scenario headless, writes sim/benchmark.json
  .venv/bin/python sim/benchmark.py --html     # also prints the table rows for simulation.html in venom-web

Flat ground, ramps and stairs are deterministic (one run each); gravel is re-drawn from five seeds.
Success = the goal is reached before the time limit with the body never tilting past 45 deg.
"""
import argparse, json, math, os, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__)); PY = sys.executable
FALL_DEG = 45.0
RG = lambda *a: ["run_gait.py", "--gait", "creep", *a]
SCEN = [
    ("Flat ground", "Creep, stock", [RG()]),
    ("Gravel 8 cm", "IMU heading + side-step", [["demo.py", "--headless", "--seed", str(s)] for s in range(1, 6)]),
    ("10° slope", "Stock", [RG("--slope", "10", "--on-slope", "--seconds", "150")]),
    ("10° slope", "Slope levelling", [RG("--slope", "10", "--on-slope", "--level", "--seconds", "150")]),
    ("15° ramp", "Stock", [RG("--slope", "15", "--on-slope", "--seconds", "150")]),
    ("15° ramp", "Slope levelling", [RG("--slope", "15", "--on-slope", "--level", "--seconds", "150")]),
    ("4 cm stairs", "Normal stance", [RG("--terrain", "stairs", "--rough", "4", "--seconds", "150")]),
    ("4 cm stairs", "Tall stance, 5 cm lift", [RG("--terrain", "stairs", "--rough", "4", "--stance", "-19", "--seconds", "150")]),
]


def one(args):
    with tempfile.TemporaryDirectory() as t:
        out = os.path.join(t, "r.json")
        p = subprocess.run([PY, os.path.join(HERE, args[0]), *args[1:], "--summary", out], capture_output=True, text=True, cwd=os.path.dirname(HERE))
        if p.returncode: raise SystemExit(f"{args}: {p.stderr[-300:]}")
        r = json.load(open(out))
    if args[0] == "demo.py":
        goal = math.hypot(*r["goals"][0]); ok = r["goals_reached"] == len(r["goals"]); tm = r["goal_times"][-1] if ok else None
        return dict(ok=ok and r["peak_tilt_deg"] < FALL_DEG, time=tm, speed=goal / tm * 100 if tm else None, tilt=r["peak_tilt_deg"],
                    stall=not ok, clamps=r["servo_clamps"])
    ok = r["goal_status"] == "reached"; tm = r["goal_time"]
    gd = math.hypot(*r["goal"]) * 100 if r.get("goal") else r["dist_cm"]
    return dict(ok=ok and r["peak_tilt_deg"] < FALL_DEG, time=tm if ok else None, speed=(gd / tm) if (ok and tm) else r["dist_cm"] / r["sim_time"],
                tilt=r["peak_tilt_deg"], stall=not ok, clamps=r["servo_clamps"])


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--html", action="store_true"); a = ap.parse_args()
    jobs = [(i, c) for i, (_, _, cs) in enumerate(SCEN) for c in cs]
    with ThreadPoolExecutor(os.cpu_count()) as ex:
        res = list(ex.map(lambda j: (j[0], one(j[1])), jobs))
    rows = []
    for i, (sc, ctl, _) in enumerate(SCEN):
        rs = [r for k, r in res if k == i]; n = len(rs); okn = sum(r["ok"] for r in rs)
        ts = [r["time"] for r in rs if r["time"] is not None]
        rows.append(dict(scenario=sc, controller=ctl, runs=n, success=okn, time_mean=sum(ts) / len(ts) if ts else None,
                         time_min=min(ts) if ts else None, time_max=max(ts) if ts else None,
                         speed=sum(r["speed"] for r in rs if r["speed"]) / n, tilt_max=max(r["tilt"] for r in rs),
                         stalls=sum(r["stall"] for r in rs), clamps=sum(r["clamps"] for r in rs)))
    json.dump(rows, open(os.path.join(HERE, "benchmark.json"), "w"), indent=1)
    for r in rows: print(r)


if __name__ == "__main__": main()
