"""Showing the sim: the CoM trail and goal flag, video frames, and the live viewer's pacing."""
import math, time
import numpy as np
import mujoco
from .physics import StopSim

_REAL_SLEEP, _CLOCK = time.sleep, time.perf_counter


class Rendering:
    """Mixin for Physics + Metrics: video recording, a passive viewer (or any object with the
    same interface: sim_window.SimWindow), the trail and goal drawn into either, trail plots."""

    def _init_render(self, record, fps, size):
        self.show_trail = True
        self.goal = None                 # (x, y, z, radius) m: drawn as a flag in a ring (demos walk to it)
        self._trail_drawn = -1
        self.viewer = None               # mujoco.viewer handle: advance() then runs in real time
        self._wall0 = self._sim0 = self._scale0 = None
        self.time_scale = 1.0            # viewer pacing: sim seconds per wall-clock second
        self._rec = record is not None
        if self._rec:
            self.frames, self.fps, self._next_frame = [], fps, 0.0
            self.renderer = mujoco.Renderer(self.m, size[1], size[0])
            self.cam = mujoco.MjvCamera()
            self.cam.distance, self.cam.azimuth, self.cam.elevation = 0.62, 150, -16

    def on_substep(self):
        if self._rec and self.d.time >= self._next_frame:
            self._frame(); self._next_frame += 1.0 / self.fps
        if self.viewer is not None and self._substep % 8 == 0:
            self._sync_viewer()
        super().on_substep()

    def _sync_viewer(self):
        """Show the current state in the live viewer and hold the sim to wall-clock speed."""
        if not self.viewer.is_running():
            raise StopSim()
        self.viewer.cam.lookat[:2] = 0.95 * self.viewer.cam.lookat[:2] + 0.05 * self.d.qpos[:2]
        if (self.show_trail or self.goal) and self._trail_drawn != len(self.trail):
            with self.viewer.lock():
                self.viewer.user_scn.ngeom = 0
                self.draw_markers(self.viewer.user_scn)
            self._trail_drawn = len(self.trail)
        self.viewer.sync()
        # pace: sim time runs time_scale x wall-clock time (re-anchored when the scale changes,
        # and after a stall, rather than racing to catch up)
        now = _CLOCK()
        if self._wall0 is None or self._scale0 != self.time_scale:
            self._wall0, self._sim0, self._scale0 = now, self.d.time, self.time_scale
        ahead = (self.d.time - self._sim0) / self.time_scale - (now - self._wall0)
        if ahead > 0:
            _REAL_SLEEP(ahead)
        elif ahead < -0.25:
            self._wall0 = None

    def _frame(self):
        self.cam.lookat[:] = 0.9 * self.cam.lookat + 0.1 * np.array([*self.d.qpos[:2], 0.10])
        self.renderer.update_scene(self.d, self.cam)
        self.draw_markers(self.renderer.scene)
        self.frames.append(self.renderer.render().copy())

    # ---- trajectory trail ----
    TRAIL_RGBA = np.array([0.95, 0.15, 0.55, 1.0], dtype=np.float32)

    def reset_trail(self):
        self.trail.clear(); self._trail_drawn = -1

    def set_goal(self, x, y, radius=0.10):
        """Put the goal flag at (x, y) m, on the ground (found with a ray from above)."""
        geomid = np.zeros(1, np.int32)
        h = mujoco.mj_ray(self.m, self.d, np.array([x, y, 2.0]), np.array([0, 0, -1.0]), None, 1, -1, geomid)
        self.goal = (x, y, 2.0 - h if h >= 0 else 0.0, radius)
        self._trail_drawn = -1

    GOAL_RGBA = np.array([1.0, 0.75, 0.05, 1.0], dtype=np.float32)

    def draw_markers(self, scn, max_segments=1500):
        """The goal flag (if any) and the CoM trail (if shown)."""
        if self.goal is not None:
            self.draw_goal(scn)
        if self.show_trail:
            self.draw_trail(scn, max_segments)

    def draw_goal(self, scn):
        """A flag on a pole at the goal, in a flat ring of the reach radius."""
        x, y, z, r = self.goal
        parts = [(mujoco.mjtGeom.mjGEOM_CYLINDER, [r, 0.002, 0], [x, y, z + 0.002], [1.0, 0.75, 0.05, 0.35]),
                 (mujoco.mjtGeom.mjGEOM_CYLINDER, [0.006, 0.15, 0], [x, y, z + 0.15], [0.9, 0.9, 0.9, 1]),
                 (mujoco.mjtGeom.mjGEOM_BOX, [0.045, 0.003, 0.03], [x + 0.045, y, z + 0.27], self.GOAL_RGBA)]
        for kind, size, pos, rgba in parts:
            if scn.ngeom >= scn.maxgeom:
                return
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], kind, np.array(size, float), np.array(pos, float),
                                np.eye(3).ravel(), np.array(rgba, dtype=np.float32))
            scn.ngeom += 1

    def draw_trail(self, scn, max_segments=1500):
        """Draw the CoM path as a thin line at the CoM's height (+ a green start dot) into an
        mjvScene."""
        pts = self.trail
        if len(pts) < 2:
            return
        step = max(1, len(pts) // max_segments)
        pts = pts[::step] + [pts[-1]]
        def add():
            if scn.ngeom >= scn.maxgeom:
                return None
            g = scn.geoms[scn.ngeom]; scn.ngeom += 1
            return g
        g = add()
        if g is not None:
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.007, 0, 0]),
                                np.array(pts[0][1:4]), np.eye(3).ravel(),
                                np.array([0.1, 0.8, 0.2, 1], dtype=np.float32))
        for a, b in zip(pts, pts[1:]):
            g = add()
            if g is None:
                return
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), self.TRAIL_RGBA)
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0025,
                                 np.array(a[1:4]), np.array(b[1:4]))

    def save_trail_plot(self, path, title=""):
        """Top-down plot of the CoM path with heading arrows; for a curved path, the best-fit circle."""
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        T = np.array(self.trail)
        if len(T) < 3:
            return None
        x, y = T[:, 1] * 100, T[:, 2] * 100
        fig, ax = plt.subplots(figsize=(6.4, 6.4), dpi=130)
        ax.plot(x, y, color=self.TRAIL_RGBA[:3], lw=2, label="whole-body CoM")
        ax.plot(x[0], y[0], "o", color=(0.1, 0.7, 0.2), ms=8, label="start")
        ax.plot(x[-1], y[-1], "s", color=(0.2, 0.2, 0.2), ms=7, label="end")
        t = T[:, 0]
        for tk in np.arange(t[0], t[-1], max(1.0, (t[-1] - t[0]) / 12)):        # heading arrows
            i = int(np.searchsorted(t, tk)); yaw = math.radians(T[i, 4])
            ax.annotate("", (x[i] + 3 * math.cos(yaw), y[i] + 3 * math.sin(yaw)), (x[i], y[i]),
                        arrowprops=dict(arrowstyle="->", color="0.3", lw=1))
        radius = None
        span = math.hypot(x[-1] - x[0], y[-1] - y[0])
        if span > 5:                                                              # moved: fit a circle
            A = np.c_[2 * x, 2 * y, np.ones_like(x)]
            (cx, cy, c), *_ = np.linalg.lstsq(A, x ** 2 + y ** 2, rcond=None)
            r = math.sqrt(c + cx ** 2 + cy ** 2)
            resid = np.abs(np.hypot(x - cx, y - cy) - r).max()
            if r < 1000:
                radius = r
                ax.add_patch(plt.Circle((cx, cy), r, fill=False, ls="--", color="0.55", lw=1,
                                        label=f"best-fit circle r = {r:.0f} cm (max dev {resid:.1f} cm)"))
        turned = self.yaw_turned
        ax.set_title(f"{title}  path {np.sum(np.hypot(np.diff(x), np.diff(y))):.0f} cm, turned {turned:+.0f} deg"
                     + (f", radius {radius:.0f} cm" if radius else ""), fontsize=10)
        ax.set_xlabel("x (cm, forward at start)"); ax.set_ylabel("y (cm, left)")
        ax.set_aspect("equal"); ax.grid(alpha=0.3)
        pad = 10
        ax.set_xlim(min(x.min(), x[0]) - pad, max(x.max(), x[0]) + pad)
        ax.set_ylim(min(y.min(), y[0]) - pad, max(y.max(), y[0]) + pad)
        ax.legend(loc="best", fontsize=8)
        fig.tight_layout(); fig.savefig(path); plt.close(fig)
        return radius

    def save_video(self, path):
        import imageio
        imageio.mimsave(path, self.frames, fps=self.fps, macro_block_size=1)

    # ---- state ----
