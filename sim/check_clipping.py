"""Check the visual meshes for interpenetration while the robot walks its real gaits.

Replays each gait (same code path as run_gait.py), samples the pose every --every seconds and,
for every pair of visual mesh geoms on different bodies, intersects the two meshes (manifold3d).
Pairs that merely touch (a horn on a servo face) give ~0 volume; anything above --tol mm^3 is
reported as clipping, with the worst sample time.  Also reports visual geoms below the floor.

  .venv/bin/python sim/check_clipping.py                       # all gaits incl. spot rotate
  .venv/bin/python sim/check_clipping.py --gait creep --seconds 6
"""
import argparse, contextlib, io, os, sys
from collections import defaultdict
import numpy as np
import mujoco
import manifold3d as mf
sys.path.insert(0, os.path.dirname(__file__))
import hw_sim


def record(gait, seconds, every):
    """Run a gait in physics; return the list of qpos samples."""
    world = hw_sim.SimWorld()
    samples, n_every = [], max(1, int(round(every / world.dt / 5)))
    track = world._track_support
    def hook():
        track()
        if len(world.support_margins) % n_every == 0:
            samples.append(world.d.qpos.copy())
    world._track_support = hook
    with hw_sim.install(world):
        with contextlib.redirect_stdout(io.StringIO()):
            import constants as k
            from Quadruped import Quadruped
        venom = Quadruped(k.servoId)
        venom.setParams(k.dirVector, k.FixedPoints)
        world.bind(venom)
        venom.go2CreepStartPosition()
        world.snap_to_ctrl()
        world.advance(0.5)
        world.t_limit = world.d.time + seconds
        mode = {"creep": k.CREEP, "trot": k.TROT, "trot_back": k.TROT_BACK,
                "spot_rotate_left": k.SPOT_ROTATE_LEFT, "spot_rotate_right": k.SPOT_ROTATE_RIGHT,
                "creep_turn_left": k.CREEP_TURN_LEFT, "creep_turn_right": k.CREEP_TURN_RIGHT,
                "side_left": k.CREEP_SIDE_LEFT, "side_right": k.CREEP_SIDE_RIGHT}[gait]
        try:
            while True:
                venom.walkOnce(mode)
        except hw_sim.StopSim:
            pass
    return world.m, samples


def visual_geoms(m):
    """[(geom id, body id, name, local Manifold, local verts)] for every visual mesh geom."""
    out = []
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] not in (1, 2):
            continue
        k = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]].astype(np.float64)
        f = m.mesh_face[m.mesh_faceadr[k]:m.mesh_faceadr[k] + m.mesh_facenum[k]]
        man = mf.Manifold(mf.Mesh(vert_properties=v.astype(np.float32), tri_verts=f.astype(np.uint32)))
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, k)
        if man.status() != mf.Error.NoError or man.volume() <= 0:
            raise ValueError(f"visual mesh {name} is not a closed, outward-facing solid")
        label = f"{mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])}/{name}"
        k = sum(o[2].split("#")[0] == label for o in out)      # same mesh twice on a body: number them
        out.append((g, m.geom_bodyid[g], f"{label}#{k + 1}" if k else label, man, v))
    return out


def check(m, samples, tol_mm3=1.0):
    d = mujoco.MjData(m)
    geoms = visual_geoms(m)
    worst = defaultdict(lambda: (0.0, None))           # pair -> (volume mm^3, sample index)
    below = defaultdict(float)
    for si, q in enumerate(samples):
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        placed = []
        for g, b, name, man, v in geoms:
            R, p = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g]
            w = v @ R.T + p
            below[name] = min(below[name], w[:, 2].min())
            placed.append((b, name, man, R, p, w.min(0), w.max(0)))
        for i in range(len(placed)):
            bi, ni, mi, Ri, pi, lo_i, hi_i = placed[i]
            for j in range(i + 1, len(placed)):
                bj, nj, mj, Rj, pj, lo_j, hi_j = placed[j]
                if bi == bj or np.any(lo_i > hi_j) or np.any(lo_j > hi_i):
                    continue
                a = mi.transform(np.c_[Ri, pi]); c = mj.transform(np.c_[Rj, pj])
                vol = (a ^ c).volume() * 1e9                   # mm^3
                key = tuple(sorted((ni, nj)))
                if vol > worst[key][0]:
                    worst[key] = (vol, si)
    hits = sorted(((v, k, si) for k, (v, si) in worst.items() if v > tol_mm3), reverse=True)
    sunk = {k: z for k, z in below.items() if z < -0.0005}
    return hits, sunk


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gait", nargs="*", default=["creep", "trot", "trot_back", "spot_rotate_left", "spot_rotate_right",
                                         "creep_turn_left", "creep_turn_right", "side_left", "side_right"])
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--every", type=float, default=0.05)
    ap.add_argument("--tol", type=float, default=1.0, help="mm^3 of overlap that counts as clipping")
    a = ap.parse_args()
    bad = 0
    for gait in a.gait:
        m, samples = record(gait, a.seconds, a.every)
        hits, sunk = check(m, samples, a.tol)
        print(f"[{gait}] {len(samples)} poses: {len(hits)} clipping pairs, {len(sunk)} parts below the floor")
        for vol, (p, q), si in hits[:25]:
            print(f"   {vol:8.1f} mm^3  {p}  x  {q}   (worst at t={si * a.every:.2f}s)")
        for k, z in sunk.items():
            print(f"   below floor: {k} min z = {z*1000:.1f} mm")
        bad += len(hits) + len(sunk)
    print("NO CLIPPING" if not bad else f"{bad} problems")
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
