"""Minimal reader for Autodesk ASM binary (.smb/.smbh) B-reps inside Fusion 360 .f3d archives.

Only what the simulation needs: tokenise the record stream, collect `point` (vertex) positions
and `plane`/`cone`/`cylinder`... entities' presence. Units are Fusion's internal cm.
Token tags (SAB): 04 int32, 06 double, 07 str(1B len), 08 str(2B), 09/12 str(4B), 0A/0B bool,
0C pointer(int32), 0D entity name(1B len), 0E subtype name(1B), 0F '{', 10 '}', 11 end-of-record,
13 position(3 doubles), 14 vector(3 doubles), 15 enum(int32).
"""
import struct, zipfile, glob, io
import numpy as np


def load_breps(f3d_path):
    z = zipfile.ZipFile(f3d_path)
    return {n: z.read(n) for n in z.namelist() if "Breps.BlobParts" in n and n.endswith((".smb", ".smbh"))}


def tokenize(b):
    p = b.index(b"\x0d\x09asmheader") if b"\x0d\x09asmheader" in b else 0
    n = len(b)
    while p < n:
        t = b[p]; p += 1
        if t in (0x04, 0x03, 0x0C, 0x15): v = struct.unpack_from("<i", b, p)[0]; p += 4
        elif t == 0x06: v = struct.unpack_from("<d", b, p)[0]; p += 8
        elif t in (0x07, 0x0D, 0x0E): l = b[p]; v = b[p+1:p+1+l].decode("latin1"); p += 1 + l
        elif t == 0x08: l = struct.unpack_from("<H", b, p)[0]; v = b[p+2:p+2+l]; p += 2 + l
        elif t in (0x09, 0x12): l = struct.unpack_from("<I", b, p)[0]; v = b[p+4:p+4+l]; p += 4 + l
        elif t in (0x13, 0x14): v = struct.unpack_from("<3d", b, p); p += 24
        elif t in (0x0A, 0x0B, 0x0F, 0x10, 0x11): v = None
        elif t == 0x01: v = b[p]; p += 1
        elif t == 0x02: v = struct.unpack_from("<h", b, p)[0]; p += 2
        elif t == 0x05: v = struct.unpack_from("<f", b, p)[0]; p += 4
        else: raise ValueError(f"unknown tag {t:#x} at {p-1}")
        yield t, v


def entities(b):
    """Yield (name, [tokens...]) for each record."""
    name, cur, sub = None, [], []
    for t, v in tokenize(b):
        if t == 0x0E and name is None: sub.append(v); continue          # subtype prefix, e.g. "ellipse" of "ellipse-curve"
        if t == 0x0D and name is None: name = "-".join(sub + [v]); continue
        if t == 0x11:
            if name is not None: yield name, cur
            name, cur, sub = None, [], []
            continue
        if name is not None: cur.append((t, v))


def circles(b):
    """Full circles (holes / bosses) from ellipse-curve records: (center, normal, radius), ratio==1 only."""
    out = []
    for name, toks in entities(b):
        if name == "ellipse-curve":
            pos = [v for t, v in toks if t == 0x13]
            vec = [v for t, v in toks if t == 0x14]
            dbl = [v for t, v in toks if t == 0x06]
            if pos and len(vec) >= 2 and dbl and abs(dbl[0] - 1.0) < 1e-6:
                out.append((np.array(pos[0]), np.array(vec[0]), float(np.linalg.norm(vec[1]))))
    return out


def vertices(b):
    pts = [v for name, toks in entities(b) if name == "point" for t, v in toks if t == 0x13]
    return np.array(pts) if pts else np.zeros((0, 3))


def summarize(path):
    out = {}
    for n, b in load_breps(path).items():
        from collections import Counter
        ents = Counter(name for name, _ in entities(b))
        out[n.split("/")[-1]] = (vertices(b), ents)
    return out


if __name__ == "__main__":
    import sys
    for path in sys.argv[1:]:
        print("==", path)
        for n, (v, ents) in summarize(path).items():
            print(" ", n[-14:], "vertices:", len(v), "faces:", ents.get("face"), "bodies:", ents.get("body"))
            if len(v):
                lo, hi = v.min(0), v.max(0)
                print("   bbox cm  min", np.round(lo, 2), " max", np.round(hi, 2), " size", np.round(hi - lo, 2))
