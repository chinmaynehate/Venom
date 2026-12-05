"""Turn the planar (extruded) parts in model/cad/*.f3d into watertight meshes.

Walks the ASM B-rep topology (body -> lump -> shell -> face -> loop -> coedge -> edge -> curve),
samples straight and circular edges, finds the part's thickness axis from its planar faces,
takes the outline + holes of one cap face and extrudes it by the part thickness.  Works for the
laser-cut plates and for prismatic printed parts; output units are metres.
"""
import os, sys, math
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import smb_reader as r


def _records(blob):
    return list(r.entities(blob))                       # index == ASM entity number


def _ptrs(toks):  return [v for t, v in toks if t == 0x0C]
def _pos(toks):   return [v for t, v in toks if t == 0x13]
def _vec(toks):   return [v for t, v in toks if t == 0x14]
def _dbl(toks):   return [v for t, v in toks if t == 0x06]


def _edge_points(E, ei, n_arc=24):
    """Points along edge ei from its start vertex to its end vertex."""
    name, toks = E[ei]
    p = _ptrs(toks); d = _dbl(toks)
    v0, v1, curve = p[2], p[3], p[5]
    t0, t1 = d[0], d[1]
    pt = lambda vi: np.array(_pos(E[_ptrs(E[vi][1])[3]][1])[0])   # vertex -> point
    a, b = pt(v0), pt(v1)
    cname, ct = E[curve]
    if cname == "ellipse-curve":
        c = np.array(_pos(ct)[0]); nrm, maj = (np.array(v) for v in _vec(ct)[:2]); ratio = _dbl(ct)[0]
        mn = ratio * np.cross(nrm / np.linalg.norm(nrm), maj)
        if t1 <= t0: t1 += 2 * math.pi
        k = max(2, int(n_arc * (t1 - t0) / (2 * math.pi)) + 1)
        ts = np.linspace(t0, t1, k)
        ev = lambda t: c + math.cos(t) * maj + math.sin(t) * mn
        cands = [[ev(t) for t in ts], [ev(-t) for t in ts]]          # edge may run against the curve
        cands += [c_[::-1] for c_ in cands]
        best = min(cands, key=lambda q: np.linalg.norm(q[0] - a) + np.linalg.norm(q[-1] - b))
        best[0], best[-1] = a, b
        return best
    return [a, b]                                         # straight (and spline edges as chords)


def _loop_polyline(E, li):
    """Closed polyline of a loop: coedges in order, each edge flipped if its coedge is reversed."""
    pts = []
    first = _ptrs(E[li][1])[3]                           # loop: attrib, ?, next_loop, first_coedge, face
    ce = first
    for _ in range(10000):
        ctoks = E[ce][1]; cp = _ptrs(ctoks)
        seg = _edge_points(E, cp[5])
        sense = [t for t, v in ctoks if t in (0x0A, 0x0B)]
        if sense and sense[0] == 0x0A:                   # coedge 'reversed'
            seg = seg[::-1]
        pts.extend(seg if not pts else seg[1:])
        ce = cp[2]                                       # next coedge
        if ce == first: break
    return np.array(pts[:-1] if len(pts) > 1 and np.allclose(pts[0], pts[-1]) else pts)


def planar_faces(blob):
    E = _records(blob)
    out = []
    for i, (name, toks) in enumerate(E):
        if name != "face": continue
        p = _ptrs(toks)
        loop, surf = p[3], p[6]
        if E[surf][0] != "plane-surface": continue
        sp = _pos(E[surf][1])[0]; nrm = np.array(_vec(E[surf][1])[0])
        sense = [t for t, v in toks if t in (0x0A, 0x0B)]
        if sense and sense[0] == 0x0A:                   # face 'reversed': outward normal = -surface normal
            nrm = -nrm
        loops, li = [], loop
        while li != -1:
            loops.append(_loop_polyline(E, li))
            li = _ptrs(E[li][1])[2]
        out.append((np.array(sp), nrm, loops))
    return out


def main_blob(f3d_path):
    """The part's primary B-rep (.smb); .smbh variants use a layout this reader does not handle."""
    blobs = {k: v for k, v in r.load_breps(f3d_path).items() if k.endswith(".smb")}
    return max(blobs.values(), key=len)


def part_mesh(name, units=0.01):
    cad = os.path.join(os.path.dirname(__file__), "..", "..", "..", "model", "cad")
    return extruded_mesh(main_blob(os.path.join(cad, name + ".f3d")), units)


def extruded_mesh(blob, units=0.01):
    """Mesh (trimesh) of a prismatic part: cap outline with holes, extruded along its thickness axis."""
    import trimesh
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    faces = planar_faces(blob)
    # thickness axis = the normal shared by the two largest planar faces
    def area(loop):
        if len(loop) < 3: return 0
        return np.linalg.norm(sum(np.cross(loop[i], loop[(i + 1) % len(loop)]) for i in range(len(loop)))) / 2
    faces.sort(key=lambda f: -max(area(l) for l in f[2]))
    sp, nrm, loops = faces[0]
    nrm = nrm / np.linalg.norm(nrm)
    # caps: planes with the same normal direction
    offs = [float(np.dot(f[0], nrm)) for f in faces if abs(abs(np.dot(f[1] / np.linalg.norm(f[1]), nrm)) - 1) < 1e-6]
    lo, hi = min(offs), max(offs)
    # 2D basis on the cap
    a = np.cross(nrm, [1, 0, 0]) if abs(nrm[0]) < 0.9 else np.cross(nrm, [0, 1, 0]); a /= np.linalg.norm(a)
    b = np.cross(nrm, a)
    to2 = lambda P: np.c_[P @ a, P @ b]
    polys = [Polygon(to2(l)) for l in loops if len(l) >= 3]
    polys = [pg if pg.is_valid else pg.buffer(0) for pg in polys]
    polys.sort(key=lambda pg: -pg.area)
    shape = polys[0]
    for h in polys[1:]: shape = shape.difference(h)
    mesh = trimesh.creation.extrude_polygon(shape, hi - lo)
    # back to the part's own frame: (u, v, w) -> u*a + v*b + (lo + w)*n
    R = np.c_[a, b, nrm]
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = lo * nrm
    mesh.apply_transform(T)
    mesh.apply_scale(units)
    return mesh, shape, (hi - lo) * units


if __name__ == "__main__":
    import glob
    CAD = os.path.join(os.path.dirname(__file__), "..", "..", "..", "model", "cad")
    for f in sorted(glob.glob(os.path.join(CAD, "*.f3d"))):
        for k, blob in r.load_breps(f).items():
            try:
                m, shape, th = extruded_mesh(blob)
                print(f"{os.path.basename(f):28s} {k[-6:]:6s} area={shape.area:7.1f} cm2 thick={th*100:.2f} cm "
                      f"holes={len(shape.interiors) if hasattr(shape,'interiors') else '?'} vol={m.volume*1e6:7.2f} cm3 watertight={m.is_watertight} "
                      f"bbox={np.round(m.extents*100,2)}")
            except Exception as e:
                print(os.path.basename(f), k[-6:], "FAILED", type(e).__name__, e)


def slab_mesh(blob, units=0.01, min_area=1e-4, match=0.3, axes=(0, 1, 2)):
    """Solid mesh of a part bounded mostly by axis-aligned planar faces (e.g. a printed clamp).

    For each principal axis, every planar face whose normal is +axis (a 'top') is paired with the
    nearest 'bottom' faces (normal -axis) below it whose outlines overlap; the overlap is extruded
    between the two planes.  All slabs from the three axes are unioned (manifold3d).  Planar
    outlines keep their holes and arcs; curved faces (fillets, splines) end up as sharp edges.
    """
    import trimesh
    from shapely.geometry import Polygon
    faces = planar_faces(blob)
    slabs = []
    for k in axes:
        u, v = [i for i in range(3) if i != k]
        tops, bots = [], []
        for sp, nrm, loops in faces:
            n = nrm / np.linalg.norm(nrm)
            if abs(abs(n[k]) - 1) > 1e-6:
                continue
            ps = [Polygon(l[:, [u, v]]) for l in loops if len(l) >= 3]
            ps = sorted((p if p.is_valid else p.buffer(0) for p in ps), key=lambda p: -p.area)
            if not ps or ps[0].area < min_area:
                continue
            shape = ps[0]
            for h in ps[1:]:
                shape = shape.difference(h)
            (tops if n[k] > 0 else bots).append((float(sp[k]), shape))
        for ct, shape in tops:
            remaining = shape
            for cb, bshape in sorted((b for b in bots if b[0] < ct - 1e-9), key=lambda b: -b[0]):
                piece = remaining.intersection(bshape)
                # only pair faces of one prismatic feature: their outlines must mostly coincide
                # (a face far below whose outline merely overlaps belongs to another feature)
                if piece.area > min_area and piece.area > match * min(shape.area, bshape.area):
                    for g in getattr(piece, "geoms", [piece]):
                        if g.geom_type != "Polygon" or g.area < min_area:
                            continue
                        g = g.simplify(1e-4).buffer(0)          # drop near-duplicate vertices
                        if g.geom_type != "Polygon":
                            continue
                        m = trimesh.creation.extrude_polygon(g, ct - cb)
                        m.apply_translation([0, 0, cb])
                        T = np.eye(4); T[:3, :3] = np.eye(3)[:, [u, v, k]]   # (u, v, w) -> part axes
                        m.apply_transform(T)          # trimesh re-winds faces when T mirrors
                        if m.is_volume:
                            slabs.append(m)
                remaining = remaining.difference(bshape)
                if remaining.area < min_area:
                    break
    out = trimesh.boolean.union(slabs, engine="manifold")
    out.apply_scale(units)
    return out
