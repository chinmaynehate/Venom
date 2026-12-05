"""Do the headline results survive wrong parameters?  Re-runs three of them while the two least certain
numbers in the model are varied: foot friction (sliding mu, an estimate) and the IMU noise (datasheet-level).

  .venv/bin/python sim/sensitivity.py            # headless, parallel, writes sim/sensitivity.json (a few minutes)

  * 15 deg ramp, stock creep vs slope levelling: peak body tilt.  Levelling reads the IMU, so each cell is run
    with 20 different IMU noise seeds; the stock gait never reads it, so it is run once per friction value.
  * stairs: the stock stance on 4 cm steps and the tall stance on 5 cm steps (the IMU is not used: one run each).
  * 8 cm gravel, autonomous walk: 10 random rock layouts per cell; each layout also gets its own IMU noise seed.
The overrides are the VENOM_FOOT_MU / VENOM_IMU_NOISE / VENOM_IMU_SEED environment variables (venom_model, hw_sim).
"""
import json, math, os, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
import statistics as st

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE); PY = sys.executable
MUS = (0.4, 0.8, 1.5, 2.0)          # 0.4 = a bare ball; 1.5 = as built
NOISE = (1, 2)                       # x the default IMU noise and bias
RAMP_SEEDS, GRAVEL_SEEDS = range(1, 21), range(1, 11)


def run(job):
    env = dict(os.environ, VENOM_FOOT_MU=str(job["mu"]), VENOM_IMU_NOISE=str(job["noise"]), VENOM_IMU_SEED=str(job["seed"]))
    with tempfile.TemporaryDirectory() as t:
        out = os.path.join(t, "r.json")
        p = subprocess.run([PY, os.path.join(HERE, job["argv"][0]), *job["argv"][1:], "--summary", out], capture_output=True, text=True, cwd=ROOT, env=env)
        if p.returncode: return dict(job, error=p.stderr[-200:])
        r = json.load(open(out))
    if job["argv"][0] == "demo.py":
        ok = r["goals_reached"] == len(r["goals"])
        return dict(job, ok=ok, time=r["goal_times"][-1] if ok else None, tilt=r["peak_tilt_deg"], clamps=r["servo_clamps"])
    return dict(job, ok=r["goal_status"] in ("reached", "passed"), time=r["goal_time"], tilt=r["peak_tilt_deg"], clamps=r["servo_clamps"])


def jobs():
    G = lambda *a: ["run_gait.py", "--gait", "creep", *a]
    for mu in MUS:
        yield dict(case="ramp15_stock", mu=mu, noise=1, seed=1, argv=G("--slope", "15", "--on-slope", "--seconds", "150"))
        yield dict(case="stairs4_normal", mu=mu, noise=1, seed=1, argv=G("--terrain", "stairs", "--rough", "4", "--seconds", "150"))
        yield dict(case="stairs5_tall", mu=mu, noise=1, seed=1, argv=G("--terrain", "stairs", "--rough", "5", "--stance", "-19", "--seconds", "150"))
        for nz in NOISE:
            for s in RAMP_SEEDS:
                yield dict(case="ramp15_level", mu=mu, noise=nz, seed=s, argv=G("--slope", "15", "--on-slope", "--level", "--seconds", "150"))
            for s in GRAVEL_SEEDS:
                yield dict(case="gravel8", mu=mu, noise=nz, seed=s, argv=["demo.py", "--headless", "--rough", "8", "--seed", str(s), "--max-seconds", "600"])


def summarise(res):
    cells = {}
    for r in res: cells.setdefault((r["case"], r["mu"], r["noise"]), []).append(r)
    rows = []
    for (case, mu, nz), rs in sorted(cells.items()):
        ok = [r for r in rs if "error" not in r]; ts = [r["time"] for r in ok if r.get("time")]
        rows.append(dict(case=case, mu=mu, noise=nz, runs=len(rs), errors=len(rs) - len(ok), success=sum(bool(r["ok"]) for r in ok),
                         tilt_median=st.median([r["tilt"] for r in ok]) if ok else None, tilt_max=max([r["tilt"] for r in ok], default=None),
                         tilt_min=min([r["tilt"] for r in ok], default=None), time_median=st.median(ts) if ts else None, clamps=sum(r["clamps"] for r in ok)))
    return rows


if __name__ == "__main__":
    J = list(jobs()); print(len(J), "runs", flush=True)
    with ThreadPoolExecutor(os.cpu_count()) as ex: res = list(ex.map(run, J))
    json.dump(dict(runs=res, cells=summarise(res)), open(os.path.join(HERE, "sensitivity.json"), "w"), indent=1)
    for r in summarise(res): print({k: (round(v, 1) if isinstance(v, float) else v) for k, v in r.items()})
