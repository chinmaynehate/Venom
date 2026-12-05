"""What the demos and tests measure while the physics runs: peak tilt, heading change, the
CoM trail, and static stability (the CoM's margin inside the support polygon of the feet down)."""
import math
import numpy as np


class Metrics:
    """Mixin for Physics: collects the measurements below through the on_* hooks."""

    def _init_metrics(self):
        self.max_tilt = 0.0              # peak |roll| or |pitch| in degrees
        self.yaw_turned, self._last_yaw = 0.0, None   # accumulated heading change (deg, + = left)
        self.trail = []                  # (t, x, y, z, yaw deg) of the whole-body CoM: drawn in 3D
        self.log = []                    # (t, x, y, z) trunk samples
        self.support_margins = []        # (feet down, CoM margin inside support polygon in m | None)

    def on_substep(self):
        if self._substep % 5 == 0:
            self._track_support()
        if self._substep % 10 == 0:
            self._track_trail()
        super().on_substep()

    def on_advance_end(self):
        self.log.append((self.d.time, *self.d.qpos[:3]))
        _, yaw, r, p = self.trunk_pose()
        self.max_tilt = max(self.max_tilt, abs(r), abs(p))
        if self._last_yaw is not None:                       # unwrapped heading change (deg)
            self.yaw_turned += (yaw - self._last_yaw + 180) % 360 - 180
        self._last_yaw = yaw
        super().on_advance_end()

    def on_reset(self):
        self._init_metrics()
        super().on_reset()

    def _track_support(self):
        """Static-stability sample: the feet in contact with the ground and how far the whole-body
        CoM (projected along gravity) is inside their support polygon (negative = outside).  Fewer than 3 feet
        down is recorded as margin None: the robot is balancing on an edge, i.e. tipping."""
        # a foot is down when it is within 2 mm of the ground (floor or ramp): its contact is
        # reported from 2 mm out (venom_model: foot margin = gap), with no force until it touches
        near = {self.d.contact[i].geom1 for i in range(self.d.ncon)} | \
               {self.d.contact[i].geom2 for i in range(self.d.ncon)}
        feet = [self.d.geom_xpos[g][:2].copy() for g in self._foot_geoms if g in near]
        if len(feet) < 3:
            self.support_margins.append((len(feet), None)); return
        c = self.d.subtree_com[self._trunk][:2]
        pts = sorted(map(tuple, feet))                     # convex hull (monotone chain), CCW
        cross = lambda o, a, b: (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
        lo, hi = [], []
        for p in pts:
            while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0: lo.pop()
            lo.append(p)
        for p in reversed(pts):
            while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0: hi.pop()
            hi.append(p)
        hull = [np.array(p) for p in lo[:-1] + hi[:-1]]
        m = min(((q - p)[0]*(c[1]-p[1]) - (q - p)[1]*(c[0]-p[0])) / (np.hypot(*(q - p)) + 1e-12)
                for p, q in zip(hull, hull[1:] + hull[:1]))
        self.support_margins.append((len(feet), m))

    def _track_trail(self):
        """Whole-body centre-of-mass path (trunk + legs, from MuJoCo), sampled every 20 ms; a
        point is kept once it is 3 mm from the last (in 3D: the CoM bobs as legs swing)."""
        x, y, z = self.d.subtree_com[self._trunk]
        if not self.trail or math.dist((x, y, z), self.trail[-1][1:4]) > 0.003:
            self.trail.append((self.d.time, float(x), float(y), float(z), self.trunk_pose()[1]))
