"""Hardware shim: run the *unmodified* Quadruped.py against MuJoCo.

Seams replaced (nothing under src/ is edited):
  * board / busio / adafruit_servokit  -> FakeServoKit; `kit.servo[ch].angle = deg` drives a MuJoCo actuator
  * RPi.GPIO / RTIMU                   -> inert stubs (bump switches read "not pressed")
  * time.sleep(dt)                     -> advances the physics by dt seconds (and records video frames)

Servo -> joint mapping inverts pwmServo.writeAngle (raw = ik*dir + fixed):
    ik_angle = (raw - fixed) * dir ;  knee joint = ik_angle - 90   (getInverse adds +90 for the knee servo)
The dir / fixed values are read from the Leg objects that Quadruped.setParams configured.
"""
import sys, types, time as _time, math, contextlib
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


class SimWorld:
    def __init__(self, record=None, fps=30, size=(960, 540), start_height=0.19, electronics_xy=(0.0, 0.0)):
        self.m = vm.load(start_height, electronics_xy)
        self.d = mujoco.MjData(self.m)
        self.dt = self.m.opt.timestep
        self.map = {}                    # (kit, ch) -> (actuator idx, dir, fixed, offset_deg)
        self.servo_speed = sv.NO_LOAD_SPEED      # rad/s slew limit: AX-12A no-load speed
        self.cmd = np.zeros(self.m.nu)           # commanded targets; d.ctrl follows them at servo_speed
        self.t_limit = None
        self.warnings = 0
        self.max_tilt = 0.0              # peak |roll| or |pitch| in degrees
        self.yaw_turned, self._last_yaw = 0.0, None   # accumulated heading change (deg, + = left)
        self.log = []                    # (t, x, y, z) trunk samples
        self.support_margins = []        # (feet down, CoM margin inside support polygon in m | None)
        self._substep = 0
        self.viewer = None               # mujoco.viewer handle: advance() then runs in real time
        self._wall0 = None
        self._trunk = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "trunk")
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

    # ---- binding: figure out which (kit, channel) is which joint from the live Quadruped ----
    def bind(self, quad):
        self.map.clear()
        for li, leg in enumerate(quad.Legs):
            for ji, (jn, off) in enumerate((("yaw", 0), ("femur", 0), ("knee", -90))):
                s = leg.joints[ji]
                self.map[(s.kit, s.index)] = (self._act[f"{jn}_{vm.LEG_NAMES[li]}"], s.dirVector, s.fixedPoint, off)

    def _on_write(self, kit, ch, raw):
        ent = self.map.get((kit, ch))
        if ent is None:
            self.warnings += 1; return
        act, direction, fixed, off = ent
        self.cmd[act] = math.radians((raw - fixed) * direction + off)

    # ---- time ----
    def snap_to_ctrl(self, height=0.19):
        """Teleport joints to the commanded pose so the robot starts standing, not collapsing."""
        for a in range(self.m.nu):
            jid = self.m.actuator_trnid[a, 0]
            self.d.qpos[self.m.jnt_qposadr[jid]] = self.cmd[a]
        self.d.ctrl[:] = self.cmd
        self.d.qpos[2] = height
        mujoco.mj_forward(self.m, self.d)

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
            if self._substep % 5 == 0:
                self._track_support()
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
        self.viewer.sync()
        if self._wall0 is None:
            self._wall0 = _CLOCK() - self.d.time
        ahead = self.d.time - (_CLOCK() - self._wall0)
        if ahead > 0:
            _REAL_SLEEP(ahead)

    def _track_support(self):
        """Static-stability sample: the feet on the floor and how far the whole-body CoM (ground
        projection) is inside their support polygon (negative = outside).  Fewer than 3 feet
        down is recorded as margin None: the robot is balancing on an edge, i.e. tipping."""
        feet = [self.d.geom_xpos[g][:2].copy() for g in self._foot_geoms
                if self.d.geom_xpos[g][2] < vm.FOOT_R + 0.002]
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
        self.frames.append(self.renderer.render().copy())

    def save_video(self, path):
        import imageio
        imageio.mimsave(path, self.frames, fps=self.fps, macro_block_size=1)

    # ---- state ----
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
    real_sleep = _time.sleep
    _time.sleep = lambda s: world.advance(s)
    try:
        yield
    finally:
        _time.sleep = real_sleep
        for n, mod in saved.items():
            if mod is None: sys.modules.pop(n, None)
            else: sys.modules[n] = mod
