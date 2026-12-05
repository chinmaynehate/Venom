#!/usr/bin/env python3
"""Cross-check the JavaScript port of getInverse (ik.js in venom-web) against the repo's Python original.

1. Builds a few thousand test targets: uniform random, hugging the outer (|l2+l3|) and inner (|l3-l2|)
   reach boundaries down to 1e-12 relative, hugging the servo clamp (raw 0 / 180) of every joint of
   every leg, plus special cases (x=y=0, -0.0, z=0, the gait's own set-points).
2. Runs venom/robot/kinematics.getInverse on all of them.  The second solution (th12/th13)
   is read by running the same function source with only its return statement widened.
3. Writes verify/testvectors.json and replays it through the JS port with node (check_js.mjs).

Usage:  python3 site-tools/verify/crosscheck.py        (needs numpy and node; no hardware)
Result is printed and written to site-tools/verify/result.txt.  Exit code 1 on any mismatch.
"""
import inspect, json, math, os, random, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
WEB = os.path.abspath(os.environ.get("VENOM_WEB") or os.path.join(ROOT, "..", "venom-web"))
sys.path[:0] = [ROOT]
import numpy as np
from venom.robot import constants as k
from venom.robot import kinematics as kin

TOL = 1e-6          # degrees
SEED = 20260101
rng = random.Random(SEED)
L1, L01, L2, L3 = k.linkLength
INNER, OUTER = abs(L3 - L2), L3 + L2

# second solution: same source, return statement widened (asserted, so a repo change fails loudly)
src = inspect.getsource(kin.getInverse)
assert src.count("return th1,th02,th03,True") == 1 and src.count("return 0,0,0,False") == 1
src = src.replace("return th1,th02,th03,True", "return th1,th02,th03,True,th12,th13") \
         .replace("return 0,0,0,False", "return 0,0,0,False,0,0")
ns = dict(vars(kin)); exec(src, ns); both = ns["getInverse"]


def target(R, phi_deg, psi_deg):
    """Point at distance R from the femur axis, plane elevation psi, hip yaw phi (leg frame)."""
    rho = R * math.cos(math.radians(psi_deg)); zz = R * math.sin(math.radians(psi_deg))
    return rho * math.cos(math.radians(phi_deg)), rho * math.sin(math.radians(phi_deg)), zz - L1


vec = []
def add(cat, x, y, z): vec.append((cat, x, y, z))

# 1. uniform over a box bigger than the workspace
for _ in range(1000):
    add("uniform", rng.uniform(-8, 26), rng.uniform(-18, 18), rng.uniform(-32, 8))

# 2/3. hugging the boundaries
for name, R0 in (("outer", OUTER), ("inner", INNER)):
    for _ in range(500):
        d = rng.choice([0.0, 1e-12, -1e-12, 1e-9, -1e-9, 1e-6, -1e-6, 1e-3, -1e-3, 1e-2, -1e-2]) * (1 + rng.random())
        add(f"near_{name}", *target(R0 * (1 + d), rng.uniform(-100, 100), rng.uniform(-100, 70)))

# 4. hugging the servo clamp: bisect where raw crosses 0 / 180, for every joint of every leg
def raw(leg, j, x, y, z):
    r = kin.getInverse(x, y, z)
    if not r[3]: return None
    return r[j] * k.dirVector[leg * 3 + j] + k.FixedPoints[leg * 3 + j]
n_clamp = 0
for leg in range(4):
    for j in range(3):
        for _ in range(40):
            phi, psi = rng.uniform(-60, 60), rng.uniform(-80, 60)
            pts = [(R, raw(leg, j, *target(R, phi, psi))) for R in np.linspace(INNER + 0.01, OUTER - 0.01, 120)]
            for (R0, v0), (R1, v1) in zip(pts, pts[1:]):
                for lim in (0, 180):
                    if v0 is None or v1 is None or (v0 - lim) * (v1 - lim) > 0: continue
                    lo, hi = R0, R1
                    for _ in range(60):
                        mid = (lo + hi) / 2; vm_ = raw(leg, j, *target(mid, phi, psi))
                        if vm_ is None: break
                        if (vm_ - lim) * (v0 - lim) > 0: lo = mid
                        else: hi = mid
                    for e in (0, 1e-6, -1e-6):
                        add("near_servo_clamp", *target(lo + e, phi, psi)); n_clamp += 1
# 5. special cases and the gait's own set-points
from venom.robot.config import RobotConfig
cfg = RobotConfig()
c, t, lv = cfg.creep, cfg.trot, cfg.leg
special = [(0, 0, -17), (0.0, -0.0, -17), (-5, 0.0, -17), (-5, -0.0, -17), (9, 0, -5.5), (9, 0, 0), (0, 0, 0),
           (1e-9, 0, -17), (OUTER, 0, -L1), (-OUTER, 0, -L1), (0, OUTER, -L1), (13.9, 0, -19.1)]
for z in (c.default_z, lv.lift_z, -14, t.step_up_z, cfg.touchdown.drop_max):
    for x in (c.default_x, t.default_x):
        for y in np.linspace(-6, 6, 25): special.append((x, float(y), z))
for p in special: add("special", *p)

def disc_of(x, y, z):
    """A^2+B^2-D^2 of the quadratic under the square root (same formulas as the source). Only used to
    classify how ill-conditioned a target is (the angles go like sqrt(disc)); never as a reference."""
    zz = z + L1; th = math.atan2(y, x); rho = x * math.cos(th) + y * math.sin(th)
    A, B = -zz, L01 - rho
    D = (2 * L01 * rho + L3 ** 2 - L2 ** 2 - L01 ** 2 - zz ** 2 - rho ** 2) / (2 * L2)
    return A * A + B * B - D * D


recs = []
for cat, x, y, z in vec:
    r = both(x, y, z)
    ok = bool(r[3])
    rec = dict(cat=cat, x=x, y=y, z=z, ok=ok, disc=disc_of(x, y, z))
    if ok:
        rec.update(th1=float(r[0]), th2=float(r[1]), th3=float(r[2]), th12=float(r[4]), th13=float(r[5]))
    recs.append(rec)

# sanity: the widened copy must agree with the real function
for rec in recs:
    ref = kin.getInverse(rec["x"], rec["y"], rec["z"])
    assert bool(ref[3]) == rec["ok"] and (not rec["ok"] or (float(ref[1]) == rec["th2"] and float(ref[2]) == rec["th3"]))

path = os.path.join(HERE, "testvectors.json")
with open(path, "w") as f:
    json.dump({"tolerance_deg": TOL, "seed": SEED, "source": "venom/robot/kinematics.py getInverse",
               "link_lengths_cm": list(k.linkLength), "vectors": recs}, f)
n_ok = sum(r["ok"] for r in recs)
print(f"{len(recs)} vectors ({n_ok} reachable, {len(recs) - n_ok} not; {n_clamp} at servo clamps) -> {path}")

p = subprocess.run(["node", os.path.join(HERE, "check_js.mjs"), path], env={**os.environ, "VENOM_WEB": WEB}, capture_output=True, text=True)
report = f"python getInverse vs venom-web/ik.js, seed {SEED}, tolerance {TOL} deg\n{p.stdout}{p.stderr}\n" \
         f"RESULT: {'PASS' if p.returncode == 0 else 'FAIL'}\n"
print(report)
open(os.path.join(HERE, "result.txt"), "w").write(report)
sys.exit(p.returncode)
