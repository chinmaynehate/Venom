"""Hardware shim: run the *unmodified* Quadruped.py against MuJoCo.

Seams replaced (nothing under src/ is edited):
  * board / busio / adafruit_servokit  -> FakeServoKit; `kit.servo[ch].angle = deg` drives a MuJoCo actuator
  * RPi.GPIO / RTIMU                   -> inert stubs (bump switches read "not pressed")
  * IMU.read()                         -> the trunk's (yaw, pitch, roll) in degrees from the sim
  * input()                            -> returns at once (CREEP_DYN pauses for Enter after each
                                          step, a bench-debugging prompt)
  * time.sleep(dt)                     -> advances the physics by dt seconds (and records video frames)

Servo -> joint mapping inverts pwmServo.writeAngle (raw = ik*dir + fixed):
    ik_angle = (raw - fixed) * dir ;  knee joint = ik_angle - 90   (getInverse adds +90 for the knee servo)
The dir / fixed values are read from the Leg objects that Quadruped.setParams configured.
"""
import os, sys, types, io, time as _time, math, contextlib
import numpy as np
import mujoco
import hw_stub, venom_model as vm, servo_spec as sv

_REAL_SLEEP, _CLOCK = _time.sleep, _time.perf_counter     # before install() patches time.sleep


class StopSim(Exception):
    """Raised from the patched time.sleep when the requested sim time is up."""


class _Servo:
    def __init__(self, kit, ch): self.kit, self.ch, self._a = kit, ch, None
    def set_pulse_width_range(self, lo, hi): pass
    @property
    def angle(self): return self._a
    @angle.setter
    def angle(self, v): self._a = v; FakeServoKit.world._on_write(self.kit, self.ch, v)   # always the *current* world


class FakeServoKit:
    world = None            # set by install()
    def __init__(self, channels=16, i2c=None, address=0x40, **kw):
        self.address = address
        self.servo = [_Servo(self, c) for c in range(channels)]


class IMUModel:
    """The robot's IMU as Core/IMU.py reads it: an MPU-9250 (RTIMULib.ini IMUType=7) at 80 Hz,
    fused by RTIMULib (RTQF, slerp power 0.02) in a background thread that keeps the latest
    (yaw, pitch, roll).  Modelled as: samples every 1/RATE s; each reading is LAG s old (one
    sample plus the sensor's ~40 Hz low-pass filter); white noise on each angle; a slowly
    wandering pitch / roll bias (accelerometer offsets, temperature; std BIAS_SD, correlation
    time BIAS_TAU); and yaw drift (gyro integration, the compass near the servo motors) as a
    random walk.  Noise is seeded: a run is repeatable.  The defaults are datasheet-level
    estimates; measure them on the robot (log IMU.read() standing still) and adjust."""
    RATE = 80.0                 # Hz
    LAG = 0.025                 # s
    NOISE = (0.3, 0.15, 0.15)   # deg (1 sd), yaw / pitch / roll
    BIAS_SD = 0.3               # deg, pitch / roll bias
    BIAS_TAU = 30.0             # s
    YAW_DRIFT = 1.0             # deg per sqrt(minute): random-walk yaw drift

    def __init__(self, seed=0):
        self.rng = np.random.default_rng(int(os.environ.get("VENOM_IMU_SEED", seed)))
        k = float(os.environ.get("VENOM_IMU_NOISE", "1"))            # sensitivity studies scale the noise and the bias together
        self.noise, self.bias_sd = np.array(self.NOISE) * k, self.BIAS_SD * k
        self.bias = np.zeros(3)
        self.samples = []       # (time, yaw, pitch, roll) delivered after LAG
        self.next_t = 0.0

    def reset(self, t, true_ypr):
        self.samples = [(t - 1.0, *true_ypr)]
        self.next_t = t

    def sample(self, t, true_ypr):
        dt = 1.0 / self.RATE
        a = math.exp(-dt / self.BIAS_TAU)                   # Ornstein-Uhlenbeck pitch / roll bias
        self.bias[1:] = a * self.bias[1:] + self.bias_sd * math.sqrt(1 - a * a) * self.rng.standard_normal(2)
        self.bias[0] += self.YAW_DRIFT * math.sqrt(dt / 60.0) * self.rng.standard_normal()
        v = np.array(true_ypr) + self.bias + self.noise * self.rng.standard_normal(3)
        v[0] = (v[0] + 180) % 360 - 180
        self.samples.append((t, *v))
        if len(self.samples) > 64:
            del self.samples[:-16]
        self.next_t = t + dt

    def read(self, now):
        for s in reversed(self.samples):
            if s[0] <= now - self.LAG:
                return tuple(float(x) for x in s[1:])
        return tuple(float(x) for x in self.samples[0][1:])


class SimWorld:
    def __init__(self, record=None, fps=30, size=(960, 540), start_height=vm.START_Z, electronics_xy=(0.0, 0.0),
                 terrain=None, imu="realistic", imu_seed=0, payload_kg=0.0):
        self.m = vm.load(start_height, electronics_xy, terrain, payload_kg)
        self.d = mujoco.MjData(self.m)
        self.dt = self.m.opt.timestep
        self.map = {}                    # (kit, ch) -> (actuator idx, dir, fixed, offset_deg)
        self.servo_speed = sv.NO_LOAD_SPEED      # rad/s slew limit: AX-12A no-load speed
        self.cmd = np.zeros(self.m.nu)           # commanded targets; d.ctrl follows them at servo_speed
        self.t_limit = None
        self.warnings = 0
        self.max_tilt = 0.0              # peak |roll| or |pitch| in degrees
        self.imu = IMUModel(imu_seed) if imu == "realistic" else None    # None: ideal IMU (true angles, no lag)
        self.yaw_turned, self._last_yaw = 0.0, None   # accumulated heading change (deg, + = left)
        self.trail = []                  # (t, x, y, z, yaw deg) of the whole-body CoM: drawn in 3D
        self.show_trail = True
        self.goal = None                 # (x, y, z, radius) m: drawn as a flag in a ring (demos walk to it)
        self._trail_drawn = -1
        self.log = []                    # (t, x, y, z) trunk samples
        self.support_margins = []        # (feet down, CoM margin inside support polygon in m | None)
        self._substep = 0
        self.viewer = None               # mujoco.viewer handle: advance() then runs in real time
        self._wall0 = self._sim0 = self._scale0 = None
        self.time_scale = 1.0            # viewer pacing: sim seconds per wall-clock second
        self._trunk =mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "trunk")
        self._foot_geoms = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, f"foot_{n}")
                            for n in vm.LEG_NAMES]
        self._rec = record is not None
        if self._rec:
            self.frames, self.fps, self._next_frame = [], fps, 0.0
            self.renderer = mujoco.Renderer(self.m, size[1], size[0])
            self.cam = mujoco.MjvCamera()
            self.cam.distance, self.cam.azimuth, self.cam.elevation = 0.62, 150, -16
        self._act = {n: mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
                     for n in [f"{j}_{l}" for l in vm.LEG_NAMES for j in ("yaw", "femur", "knee")]}
        if self.imu is not None:
            self.imu.reset(self.d.time, self._true_ypr())

    # ---- binding: figure out which (kit, channel) is which joint from the live Quadruped ----
    def bind(self, quad):
        self.map.clear()
        for li, leg in enumerate(quad.Legs):
            for ji, (jn, off) in enumerate((("yaw", 0), ("femur", 0), ("knee", -90))):
                s = leg.joints[ji]
                self.map[(s.kit, s.index)] = (self._act[f"{jn}_{vm.LEG_NAMES[li]}"], s.dirVector, s.fixedPoint, off)

    WRITE_LATENCY = float(os.environ.get("VENOM_WRITE_LATENCY", "0"))   # s each servo write blocks (I2C + Python on the real robot); 0 = instant

    def _on_write(self, kit, ch, raw):
        ent = self.map.get((kit, ch))
        if ent is None:
            self.warnings += 1; return
        act, direction, fixed, off = ent
        self.cmd[act] = math.radians((raw - fixed) * direction + off)
        if self.WRITE_LATENCY: self.advance(self.WRITE_LATENCY)

    # ---- time ----
    def snap_to_ctrl(self, height=vm.START_Z, pitch_deg=0.0):
        """Teleport joints to the commanded pose so the robot starts standing, not collapsing.
        pitch_deg > 0 tilts the trunk nose-up (to start on an upward ramp along +x)."""
        for a in range(self.m.nu):
            jid = self.m.actuator_trnid[a, 0]
            self.d.qpos[self.m.jnt_qposadr[jid]] = self.cmd[a]
        self.d.ctrl[:] = self.cmd
        self.d.qpos[2] = height
        h = -math.radians(pitch_deg) / 2                  # rotation about +y by -pitch: nose up
        self.d.qpos[3:7] = [math.cos(h), 0, math.sin(h), 0]
        mujoco.mj_forward(self.m, self.d)
        if self.imu is not None:
            self.imu.reset(self.d.time, self._true_ypr())

    def advance(self, seconds):
        n = max(1, int(round(seconds / self.dt)))
        step = self.servo_speed * self.dt
        jid = self.m.actuator_trnid[:, 0]
        dof = self.m.jnt_dofadr[jid]
        for _ in range(n):
            lim = sv.torque_limit(self.d.qvel[dof])        # torque-speed curve of the DC motor
            self.m.actuator_forcerange[:, 0], self.m.actuator_forcerange[:, 1] = -lim, lim
            self.d.ctrl[:] += np.clip(self.cmd - self.d.ctrl, -step, step)
            mujoco.mj_step(self.m, self.d)
            self._substep += 1
            if self.imu is not None and self.d.time >= self.imu.next_t:
                self.imu.sample(self.d.time, self._true_ypr())
            if self._substep % 5 == 0:
                self._track_support()
            if self._substep % 10 == 0:
                self._track_trail()
            if self._rec and self.d.time >= self._next_frame:
                self._frame(); self._next_frame += 1.0 / self.fps
            if self.viewer is not None and self._substep % 8 == 0:
                self._sync_viewer()
        self.log.append((self.d.time, *self.d.qpos[:3]))
        _, yaw, r, p = self.trunk_pose()
        self.max_tilt = max(self.max_tilt, abs(r), abs(p))
        if self._last_yaw is not None:                       # unwrapped heading change (deg)
            self.yaw_turned += (yaw - self._last_yaw + 180) % 360 - 180
        self._last_yaw = yaw
        if self.t_limit is not None and self.d.time >= self.t_limit:
            raise StopSim()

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

    def _frame(self):
        self.cam.lookat[:] = 0.9 * self.cam.lookat + 0.1 * np.array([*self.d.qpos[:2], 0.10])
        self.renderer.update_scene(self.d, self.cam)
        self.draw_markers(self.renderer.scene)
        self.frames.append(self.renderer.render().copy())

    # ---- trajectory trail ----
    TRAIL_RGBA = np.array([0.95, 0.15, 0.55, 1.0], dtype=np.float32)

    def _track_trail(self):
        """Whole-body centre-of-mass path (trunk + legs, from MuJoCo), sampled every 20 ms; a
        point is kept once it is 3 mm from the last (in 3D: the CoM bobs as legs swing)."""
        x, y, z = self.d.subtree_com[self._trunk]
        if not self.trail or math.dist((x, y, z), self.trail[-1][1:4]) > 0.003:
            self.trail.append((self.d.time, float(x), float(y), float(z), self.trunk_pose()[1]))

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
    def _true_ypr(self):
        _, yaw, roll, pitch = self.trunk_pose()
        return yaw, pitch, roll

    def imu_read(self):
        """What Core/IMU.read() returns on the robot: (yaw, pitch, roll) in degrees, from the
        IMU model (noise, bias, lag; see IMUModel), or the true angles with imu="ideal"."""
        if self.imu is None:
            return self._true_ypr()
        return self.imu.read(self.d.time)

    def trunk_pose(self):
        w, x, y, z = self.d.qpos[3:7]
        yaw = math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))
        roll = math.degrees(math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)))
        pitch = math.degrees(math.asin(max(-1, min(1, 2*(w*y-z*x)))))
        return self.d.qpos[:3].copy(), yaw, roll, pitch


@contextlib.contextmanager
def install(world):
    """Put the fake hardware modules in place and route time.sleep into the sim."""
    FakeServoKit.world = world
    fakes = {n: types.ModuleType(n) for n in ("board", "busio", "adafruit_servokit", "RPi", "RPi.GPIO", "RTIMU")}
    fakes["board"].SCL_1 = fakes["board"].SDA_1 = 0
    fakes["busio"].I2C = lambda *a, **k: None
    fakes["adafruit_servokit"].ServoKit = FakeServoKit
    g = fakes["RPi.GPIO"]
    g.IN, g.OUT, g.HIGH, g.LOW, g.BCM = 1, 0, 1, 0, 11
    g.setup = g.setmode = g.cleanup = lambda *a, **k: None
    g.input = lambda pin: 1                      # HIGH == not pressed (see JGpio.readInput)
    fakes["RPi"].GPIO = g
    saved = {n: sys.modules.get(n) for n in fakes}
    sys.modules.update(fakes)
    hw_stub_paths = hw_stub.SRC
    import os
    for p in (os.path.join(hw_stub_paths, "Core"), hw_stub_paths):
        p = os.path.abspath(p)
        if p not in sys.path: sys.path.insert(0, p)
    import constants                             # open the (fake) servo boards now, quietly
    with contextlib.redirect_stdout(io.StringIO()):
        constants.initHardware()
    import IMU                                   # the robot's IMU module (its RTIMU thread is never started)
    real_read, IMU.read = IMU.read, world.imu_read
    import builtins
    real_input, builtins.input = builtins.input, lambda *a, **k: ""
    real_sleep = _time.sleep
    _time.sleep = lambda s: world.advance(s)
    try:
        yield
    finally:
        _time.sleep = real_sleep
        IMU.read, builtins.input = real_read, real_input
        for n, mod in saved.items():
            if mod is None: sys.modules.pop(n, None)
            else: sys.modules[n] = mod
