"""The physics of the robot: MuJoCo model and data, the servo model (slew limit, torque-speed
curve, actuation delay), servo-to-joint binding, the IMU, and the clock.  Headless and
self-contained: it is all an RL environment needs.  metrics.py and render.py add what the demos
need on top (SimWorld in world.py puts them together)."""
import math, os
import numpy as np
import mujoco
from . import model as vm, servo_spec as sv
from .sensors import IMUModel
from venom.robot import calibration


class StopSim(Exception):
    """Raised from SimWorld.advance() when the requested sim time is up (or the viewer is closed)."""


# Contact solver quality vs speed (steps per second of sim time x cost per step).  "accurate" is what
# every number in sim/README.md was measured with: the friction solver's noslip pass keeps feet from
# creeping on slopes and gravel.  "fast" drops it (flat ground: the same walking, about 2.7x faster);
# "faster" also takes 4 ms steps.  Use "accurate" to compare with the robot, a fast one to train.
QUALITY = {"accurate": dict(timestep=0.002, noslip_iterations=5),
           "fast": dict(timestep=0.002, noslip_iterations=0),
           "faster": dict(timestep=0.004, noslip_iterations=0)}


class Physics:
    """MuJoCo world with the robot in it.  The robot's code writes servo angles (through
    SimHardware); they become joint targets that the servos follow at a limited speed and torque.
    Subclasses hook into on_substep() / on_advance_end() / on_reset()."""

    def __init__(self, start_height=vm.START_Z, electronics_xy=(0.0, 0.0), terrain=None,
                 imu="realistic", imu_seed=0, payload_kg=0.0, quality=None):
        self.m = vm.load(start_height, electronics_xy, terrain, payload_kg)
        self.quality = quality or os.environ.get("VENOM_SIM_QUALITY", "accurate")
        self.m.opt.timestep = QUALITY[self.quality]["timestep"]
        self.m.opt.noslip_iterations = QUALITY[self.quality]["noslip_iterations"]
        self.d = mujoco.MjData(self.m)
        self.dt = self.m.opt.timestep
        self.map = {}                    # (kit, ch) -> (actuator idx, dir, fixed, joint index)
        self.servo_speed = sv.NO_LOAD_SPEED      # rad/s slew limit: AX-12A no-load speed
        self.actuation_delay = self.ACTUATION_DELAY   # s from a servo write to the servo starting to move
        self._pending = []               # (time due, actuator, target) while actuation_delay > 0
        self.cmd = np.zeros(self.m.nu)           # commanded targets; d.ctrl follows them at servo_speed
        self.t_limit = None
        self.warnings = 0                # writes to servos the robot code never configured
        self.imu_mode = imu
        self.imu = IMUModel(imu_seed) if imu == "realistic" else None    # None: ideal IMU (true angles, no lag)
        self._substep = 0
        self._trunk = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "trunk")
        self._foot_geoms = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, f"foot_{n}")
                            for n in vm.LEG_NAMES]
        self._act = {n: mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
                     for n in [f"{j}_{l}" for l in vm.LEG_NAMES for j in ("yaw", "femur", "knee")]}
        if self.imu is not None:
            self.imu.reset(self.d.time, self._true_ypr())

    # ---- hooks for subclasses ----
    def on_substep(self): pass           # after every physics step
    def on_advance_end(self): pass       # after every advance() call
    def on_reset(self): pass             # after reset()

    # ---- binding: which (kit, channel) is which joint, from the live Quadruped (calibration.py has the maths) ----
    def bind(self, quad):
        self.map.clear()
        for li, leg in enumerate(quad.Legs):
            for ji, jn in enumerate(("yaw", "femur", "knee")):         # TOP, MIDDLE, BOTTOM
                s = leg.joints[ji]
                self.map[(s.kit, s.index)] = (self._act[f"{jn}_{vm.LEG_NAMES[li]}"], s.dirVector, s.fixedPoint, ji)

    WRITE_LATENCY = float(os.environ.get("VENOM_WRITE_LATENCY", "0"))   # s each servo write blocks (I2C + Python on the real robot); 0 = instant

    WRITE_LATENCY = float(os.environ.get("VENOM_WRITE_LATENCY", "0"))   # s each servo write blocks (I2C + Python on the real robot); 0 = instant
    ACTUATION_DELAY = float(os.environ.get("VENOM_ACT_DELAY", "0"))     # s between a write and the servo reacting; 0 = at once

    def _on_write(self, kit, ch, raw):
        ent = self.map.get((kit, ch))
        if ent is None:
            self.warnings += 1; return
        act, direction, fixed, joint = ent
        target = calibration.raw_to_joint_rad(raw, direction, fixed, joint)
        if self.actuation_delay:
            self._pending.append((self.d.time + self.actuation_delay, act, target))
        else:
            self.cmd[act] = target
        if self.WRITE_LATENCY: self.advance(self.WRITE_LATENCY)

    # ---- time ----
    def reset(self, seed=None, height=vm.START_Z, pitch_deg=0.0):
        """Back to t = 0 with the commanded pose standing at `height`, without rebuilding the
        model: for repeated episodes.  `seed` reseeds the IMU noise (None: the original seed).
        The robot object is the caller's to reset (Quadruped.reset()) before this snaps to it."""
        mujoco.mj_resetData(self.m, self.d)
        self._substep, self.t_limit, self._pending = 0, None, []
        if self.imu_mode == "realistic":
            self.imu = IMUModel(0 if seed is None else seed)
        self.on_reset()
        self.snap_to_ctrl(height, pitch_deg)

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
        """Run the physics for `seconds` of sim time (at least one step)."""
        n = max(1, int(round(seconds / self.dt)))
        step = self.servo_speed * self.dt
        jid = self.m.actuator_trnid[:, 0]
        dof = self.m.jnt_dofadr[jid]
        for _ in range(n):
            if self._pending:
                self._apply_due()
            lim = sv.torque_limit(self.d.qvel[dof])        # torque-speed curve of the DC motor
            self.m.actuator_forcerange[:, 0], self.m.actuator_forcerange[:, 1] = -lim, lim
            self.d.ctrl[:] += np.clip(self.cmd - self.d.ctrl, -step, step)
            mujoco.mj_step(self.m, self.d)
            self._substep += 1
            if self.imu is not None and self.d.time >= self.imu.next_t:
                self.imu.sample(self.d.time, self._true_ypr())
            self.on_substep()
        self.on_advance_end()
        if self.t_limit is not None and self.d.time >= self.t_limit:
            raise StopSim()

    def _apply_due(self):
        """Servo writes whose actuation delay is over reach the servos."""
        due = [p for p in self._pending if p[0] <= self.d.time]
        if due:
            for _, act, target in due:
                self.cmd[act] = target
            self._pending = [p for p in self._pending if p[0] > self.d.time]

    # ---- state ----
    def _true_ypr(self):
        _, yaw, roll, pitch = self.trunk_pose()
        return yaw, pitch, roll

    def imu_read(self):
        """What drivers/imu.read() returns on the robot: (yaw, pitch, roll) in degrees, from the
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
