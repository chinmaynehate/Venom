"""Extract the dimensions the simulation needs from model/cad/*.f3d -> cad/cad_dims.json.
Run:  .venv/bin/python venom/sim/cad/extract_dims.py      (units: cm, Fusion internal)"""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import smb_reader as r

CAD = os.path.join(os.path.dirname(__file__), "..", "..", "..", "model", "cad")


def biggest_body(path):
    return max(r.load_breps(path).values(), key=len)


def bbox(b):
    v = r.vertices(b); return v.min(0), v.max(0)


def main():
    top = biggest_body(os.path.join(CAD, "frame top.f3d"))
    lo, hi = bbox(top)
    size = hi - lo                                   # plate lies in the CAD x-z plane, y = thickness
    holes = [(p[0], p[2], rad) for p, n, rad in r.circles(top) if abs(p[1] - hi[1]) < 1e-3 and rad > 0.38]
    pts = np.array(sorted({(round(x, 2), round(z, 2)) for x, z, _ in holes}))
    assert len(pts) == 4, f"expected 4 hip-shaft holes (r=4mm), got {len(pts)}"
    centre = pts.mean(0)
    tib = bbox(biggest_body(os.path.join(CAD, "Tibia side plate.f3d")))
    eff = bbox(biggest_body(os.path.join(CAD, "end-effector.f3d")))
    out = {
        "units": "cm",
        "frame_plate": {"x": size[0], "z": size[2], "thickness": size[1]},
        "hip_shaft_holes_xz": pts.tolist(),
        "hip_centre_xz": centre.tolist(),
        "hip_span": {"x": float(np.ptp(pts[:, 0])), "z": float(np.ptp(pts[:, 1]))},
        "tibia_side_plate": (tib[1] - tib[0]).tolist(),
        "end_effector": (eff[1] - eff[0]).tolist(),
        "notes": "hip_span.x/z are plate-local axes; which one is fore-aft is not recoverable from the part file (assumed z).",
    }
    path = os.path.join(os.path.dirname(__file__), "cad_dims.json")
    json.dump(out, open(path, "w"), indent=2); print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
