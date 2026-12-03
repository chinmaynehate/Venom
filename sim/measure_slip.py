"""Measure foot slip: how far each foot slides along the ground while it is planted.

A foot counts as planted while it is within 1 mm of the floor or ramp.  For every
continuous stance, the foot centre's travel along the ground surface is summed; the downhill part
(along -x, the ramp climbs +x) is reported separately.  A gripping foot only rolls a little (the
foot sphere rolls as the leg pivots over it), so stance slip should be a few mm at most.

  .venv/bin/python sim/measure_slip.py --slope 10 --seconds 60
  .venv/bin/python sim/measure_slip.py --gait creep_dyn --slope 10 --seconds 90
"""
import argparse, contextlib, io, os, sys
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(__file__))
import hw_sim
import venom_model as vm


def run(gait, slope, seconds, slope_start=0.35, slope_length=1.0):
    terrain = ("ramp", slope, slope_start, slope_length) if slope else None
    world = hw_sim.SimWorld(terrain=terrain)
    m, d = world.m, world.d
    feet = world._foot_geoms
    ground = {g for g in range(m.ngeom) if m.geom_bodyid[g] == 0}
    stance = {g: None for g in feet}                   # g -> last planted position
    slide = {g: [] for g in feet}                       # per stance: [total, downhill]
    other = set()                                       # non-foot geoms touching the ground
    track = world._track_support

    def hook():
        track()
        touching = set()
        for i in range(d.ncon):
            c = d.contact[i]
            if c.dist > 0.001:
                continue
            g1, g2 = c.geom1, c.geom2
            if g1 in ground or g2 in ground:
                g = g2 if g1 in ground else g1
                if g in feet:
                    touching.add(g)
                else:
                    other.add(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}")
        for g in feet:
            p = d.geom_xpos[g].copy()
            if g in touching:
                if stance[g] is None:
                    stance[g] = p; slide[g].append([0.0, 0.0])
                else:
                    dp = p - stance[g]
                    slide[g][-1][0] += np.linalg.norm(dp)
                    slide[g][-1][1] += -dp[0]           # downhill = -x
                    stance[g] = p
            else:
                stance[g] = None
    world._track_support = hook

    with hw_sim.install(world):
        with contextlib.redirect_stdout(io.StringIO()):
            import constants as k
            from Quadruped import Quadruped
        mode = {"creep": k.CREEP, "creep_dyn": k.CREEP_DYN, "trot": k.TROT}[gait]
        venom = Quadruped(k.servoId)
        venom.setParams(k.dirVector, k.FixedPoints)
        world.bind(venom)
        venom.go2CreepStartPosition()
        world.snap_to_ctrl()
        world.advance(1.0)
        for g in feet:
            slide[g].clear(); stance[g] = None
        com0 = d.subtree_com[world._trunk].copy()
        world.t_limit = d.time + seconds
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                while True:
                    venom.walkOnce(mode)
        except hw_sim.StopSim:
            pass
    com1 = d.subtree_com[world._trunk]
    return slide, other, com1 - com0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gait", default="creep")
    ap.add_argument("--slope", type=float, default=10.0)
    ap.add_argument("--seconds", type=float, default=60.0)
    a = ap.parse_args()
    slide, other, dcom = run(a.gait, a.slope, a.seconds)
    print(f"[{a.gait}, slope {a.slope:g} deg, {a.seconds:g} s] CoM moved dx={dcom[0]*100:+.1f} cm "
          f"dz={dcom[2]*100:+.1f} cm")
    tot = dn = 0.0
    for g, name in zip(slide, vm.LEG_NAMES):
        s = np.array(slide[g]) if slide[g] else np.zeros((1, 2))
        tot += s[:, 0].sum(); dn += s[:, 1].sum()
        print(f"  foot {name}: {len(slide[g]):3d} stances, slid {s[:, 0].sum()*100:6.1f} cm total "
              f"({s[:, 1].sum()*100:+6.1f} cm downhill), worst stance {s[:, 0].max()*1000:5.1f} mm")
    print(f"  all feet: {tot*100:.1f} cm slid, {dn*100:+.1f} cm of it downhill")
    print("  other parts touching the ground:", ", ".join(sorted(other)) or "none")


if __name__ == "__main__":
    main()
