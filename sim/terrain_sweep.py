"""Terrain limits for the web page's Terrain navigation section: slope angle, stair height, rubble, gravel.

  .venv/bin/python sim/terrain_sweep.py        # headless, parallel, writes sim/terrain_sweep.json (about 2-4 min)
"""
import json, math, os, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__)); PY = sys.executable
G = lambda *a: ["run_gait.py", *a]
JOBS = []   # (group, label, argv)
for ang in (5, 10, 15, 20, 25):
    JOBS.append(("slope", f"{ang}|stock", G("--gait", "creep", "--slope", str(ang), "--on-slope", "--seconds", "150")))
    JOBS.append(("slope", f"{ang}|level", G("--gait", "creep", "--slope", str(ang), "--on-slope", "--level", "--seconds", "150")))
for h in (2, 3, 4, 5, 6, 7):
    JOBS.append(("stairs", f"{h}|normal", G("--gait", "creep", "--terrain", "stairs", "--rough", str(h), "--seconds", "150")))
    JOBS.append(("stairs", f"{h}|tall", G("--gait", "creep", "--terrain", "stairs", "--rough", str(h), "--stance", "-19", "--seconds", "150")))
for gname in ("creep", "creep_dyn"):
    JOBS.append(("bumps", f"5|{gname}", G("--gait", gname, "--rough", "5", "--no-goal", "--seconds", "120")))
    JOBS.append(("blocks", f"4|{gname}", G("--gait", gname, "--terrain", "blocks", "--rough", "4", "--stance", "-19", "--no-goal", "--seconds", "120")))
    JOBS.append(("hill", f"10|{gname}", G("--gait", gname, "--terrain", "hill", "--rough", "5", "--hill-slope", "10", "--no-goal", "--seconds", "120")))
for h in (4, 6, 8, 10):
    for seed in (1, 2, 3):
        JOBS.append(("gravel", f"{h}|{seed}", ["demo.py", "--headless", "--rough", str(h), "--seed", str(seed), "--max-seconds", "600"]))


def run(job):
    g, lab, argv = job
    with tempfile.TemporaryDirectory() as t:
        out = os.path.join(t, "r.json")
        p = subprocess.run([PY, os.path.join(HERE, argv[0]), *argv[1:], "--summary", out], capture_output=True, text=True, cwd=os.path.dirname(HERE))
        if p.returncode: return dict(group=g, label=lab, error=p.stderr[-200:])
        return dict(group=g, label=lab, **json.load(open(out)))


if __name__ == "__main__":
    with ThreadPoolExecutor(os.cpu_count()) as ex: res = list(ex.map(run, JOBS))
    json.dump(res, open(os.path.join(HERE, "terrain_sweep.json"), "w"), indent=1)
    for r in res:
        print(r["group"], r["label"], {k: (round(v, 1) if isinstance(v, float) else v) for k, v in r.items() if k in ("goal_status", "goal_time", "dist_cm", "peak_tilt_deg", "servo_clamps", "goals_reached", "goal_times", "error", "end_miss_cm")})
