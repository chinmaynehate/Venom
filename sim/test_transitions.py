"""Every switch between two gaits (two cycles of one, then two of the other, from the creep
stance, on flat ground), with the switching rules the sims use (sim_window.needs_creep_stance):
no servo may be driven to its stop.  Run: .venv/bin/python sim/test_transitions.py"""
import contextlib, io, itertools, os, sys
sys.path.insert(0, os.path.dirname(__file__))
import venom.sim as vsim
from sim_window import FAMILY, mode_ids, needs_creep_stance

GAITS = ["creep", "creep_turn_left", "creep_turn_right", "spot_rotate_left", "spot_rotate_right",
         "side_left", "side_right", "trot", "trot_back", "creep_dyn"]
FAMILY = {**FAMILY, "creep_dyn": "creep"}


def clamps_for(first, then):
    world = vsim.SimWorld(imu="ideal")
    venom, k = vsim.make_robot(world)
    modes = {**mode_ids(k), "creep_dyn": k.CREEP_DYN}
    venom.go2CreepStartPosition(); world.snap_to_ctrl(); world.advance(0.3)
    family = "creep"
    venom.reset_stats()
    for g in (first, first, then, then):
        if needs_creep_stance(family, FAMILY[g]):
            venom.go2CreepStartPosition(); world.advance(0.4)
        family = FAMILY[g]
        venom.walkOnce(modes[g])
    return venom.stats["servo_clamps"]


if __name__ == "__main__":
    bad = []
    for a, b in itertools.product(GAITS, GAITS):
        c = clamps_for(a, b)
        if c:
            bad.append(f"{a} -> {b}: {c} servo clamps")
    print(f"[transitions] {len(GAITS) ** 2} gait switches" + (":\n  " + "\n  ".join(bad) if bad else ", no servo clamps"))
    if bad:
        sys.exit(1)
    print("ALL OK")
