# Plan: Venom as a simulation testbed

Goal: anyone can `pip install` Venom, create a Gymnasium environment in two lines, train a
policy (or test a hand-written gait) against a faithful model of the robot, and compare it with
the robot's own gaits on the same scoreboard.

```python
import gymnasium as gym, venom
env = gym.make("Venom-Walk-v0", terrain="gravel", action="residual")
```

## Progress

Phases 2 and 3 are done (December 2026): the `venom/` package with `robot/` and `sim/`,
frozen configs, one calibration module, counters instead of prints, pytest and CI, the split
`Physics` / `Metrics` / `Rendering`, a seeded in-place `reset()`, low-level foot and joint control,
an actuation-delay model, `Stepper` for fixed-rate stepping, and quality presets. Deviations from
the plan below: the demo scripts stay in `sim/` (not `scripts/`); per-run state stays on
`Quadruped` and `Leg` with a `reset()` method instead of a separate `RobotState` class; the speed
target of 150x is met only by the `fast` presets, because the contact solver, not Python, is the
cost (see `sim/README.md`); the simulator needs a source checkout (meshes are read from `model/`).

## Where we were (Dec 2026, before Phase 2)

| Done | State |
|---|---|
| Gait code with no `time.sleep` | Gaits are generators; hardware is one object (`hardware.py`); the sim passes `SimHardware` |
| Readable robot code | `Quadruped.py` split into `leg.py`, `gaits/`, `touchdown.py`, `levelling.py` |
| Behaviour pinned | `sim/golden.py`: 13 scenarios, exact servo-write and IMU-read traces |
| Physics model | MuJoCo, mass exact (1.82 kg), servo slew and torque-speed limits, IMU model (80 Hz, lag, noise, bias, drift), terrains (ramp, bumps, blocks, stairs, hill, gravel) |
| Regression tests | `sim/test_demos.py`, 24 cases, about 30 s |
| Speed | about 57x real time on one core (2 ms physics step, Python servo slew loop) |

| Missing | Why it matters |
|---|---|
| Installable package | Scripts rely on `sys.path` inserts; Colab, CI and RL libraries need a normal import |
| Config objects | Gait parameters are mutable classes edited in place (`venom.creep.DEFAULT_Z = -19`); state leaks between runs |
| Low-level control | A policy can only call whole gait cycles; it needs joint or foot targets at a fixed rate |
| `reset()` | Each run builds a new world; RL needs a fast, seeded reset |
| Separate sim layers | `SimWorld` mixes physics, IMU, video, trail and goal drawing |
| One servo calibration | `hw_sim.bind` re-derives the mapping by inverting `pwmServo.writeAngle` |
| Gymnasium env, rewards, tasks | Nothing yet |
| Domain randomisation | Only friction and IMU noise can be varied (environment variables) |
| CI, `pyproject.toml` | None |

## Principles

1. **The robot code stays the robot code.** The gaits that run on the Jetson are the ones the
   sim runs. RL adds a lower-level path next to them, it does not replace them.
2. **Golden traces gate every phase.** `sim/golden.py` must pass after each step, except where
   a change is meant to alter behaviour; then re-record in its own commit with the reason.
3. **Deterministic by seed.** Same seed, same episode, on one machine.
4. **Honest sim.** Every new model term (latency, randomisation range) cites where its number
   came from: datasheet, measurement, or "estimate".

## Target layout

```
pyproject.toml               venom, deps: mujoco numpy; extras: [rl] gymnasium stable-baselines3, [viz] glfw imageio matplotlib
venom/
  robot/                     the code that runs on the robot (today's src/Quadruped/)
    quadruped.py  leg.py  touchdown.py  levelling.py  runner.py  hardware.py
    gaits/  creep.py  trot.py  quarter_push.py  common.py
    kinematics.py            from Core/
    calibration.py           servo raw <-> joint angle, one place for robot and sim
    config.py                frozen dataclasses: CreepConfig, TrotConfig, ..., RobotConfig
    drivers/                 pwm_servo.py, imu.py, gpio.py (hardware only, imported lazily)
  sim/
    model.py                 MJCF builder (today's venom_model.py), terrains
    physics.py               Physics: step, reset, servo slew and torque limit, contacts
    sensors.py               IMUModel, joint encoders, foot contacts
    hardware.py              SimHardware (robot hardware interface on Physics)
    render.py                video, trail, goal flag, window (optional deps)
    metrics.py               distance, speed, tilt, support margin, clamps, cost of transport
  envs/
    venom_env.py             VenomEnv (Gymnasium)
    tasks.py                 Walk, GoTo, Turn, Terrain tasks: reward and termination
    randomization.py         domain randomisation
    wrappers.py              action modes, history stacking
  baselines/
    scripted.py              the robot's own gaits as a "policy" on the same env
scripts/                     today's sim/*.py entry points (demo, teleop, run_gait, sweeps)
tests/                       golden/, test_golden.py, test_kinematics.py, test_env.py, test_demos.py
src/Quadruped/Quadruped.py   kept as a thin launcher, so `python3 src/Quadruped/Quadruped.py` still works on the robot
```

## Phase 2: package and config (about 2 days)

1. **Package.** Move `src/Quadruped/` to `venom/robot/` and `sim/` library code to `venom/sim/`
   with `git mv` (history kept). Add `pyproject.toml`. Delete every `sys.path` insert and
   `hw_stub.py`. Leave `src/Quadruped/Quadruped.py` as a launcher for the robot.
   *Done when:* `pip install -e .` then `python -c "import venom"` works from any folder;
   golden traces pass.
2. **Config dataclasses.** Turn `Creep`, `Trot`, `SpotRotate`, `CreepSide`, `SlopeLevel` and the
   touch-down constants into frozen dataclasses grouped under `RobotConfig`. `Quadruped(cfg=...)`;
   changing the stance becomes `replace(cfg.creep, default_z=-19)`. The mutable per-run state
   (`footY`, leg z, lift heights, level correction) moves into one `RobotState`.
   *Done when:* no script assigns to a config field; golden traces pass.
3. **Calibration in one place.** `calibration.py` owns servo ids, direction, fixed points, the
   knee's -90 deg offset and the 0-180 clamp, with `joint_to_raw` / `raw_to_joint`.
   `pwm_servo.py` and `SimHardware` both use it; `SimWorld.bind` goes away.
   *Done when:* a unit test round-trips every joint; golden traces pass.
4. **Logging, not prints.** "Angle Limit", "Corner rise", "Inverse Not Possible" go through
   `logging`, and clamps and IK failures are counted on the robot object.
   *Done when:* the sims read counters instead of parsing stdout.
5. **Tests and CI.** Move tests to `tests/`, run under pytest. GitHub Actions on every push to
   `mujoco-sim`: ruff, unit tests, golden traces (with `--loose` for the CI CPU), the fast half
   of `test_demos`.
   *Done when:* a green badge in the README.

## Phase 3: simulation core (about 3 days)

1. **Split `SimWorld`.** `Physics` (model, data, step, servo slew, torque-speed limit),
   `IMUModel` and contact sensing in `sensors.py`, video / trail / goal in `render.py`, metrics
   in `metrics.py`. `SimWorld` remains as a thin facade so the demos keep working.
2. **`reset(seed, options)`.** Reset `MjData` in place (no rebuild), place the robot in the
   creep stance at a chosen pose, settle, reseed the IMU. Terrain changes rebuild the model only
   when the terrain spec changes.
   *Done when:* reset takes under 50 ms; two runs with one seed give identical traces.
3. **Low-level control API**, next to the gaits:
   * `set_joint_targets(q[12])`: joint angles, clamped to servo travel;
   * `set_foot_targets(p[4,3])`: foot positions in each leg's frame through the robot's own IK
     (`kinematics.getInverse`), unreachable targets clamped and counted.
   Both go through the same `calibration` and `SimHardware` path as the gaits, so a policy sees
   the same servo limits.
4. **Fixed-rate stepping.** `physics.step_for(dt)` with a control period (default 20 ms, 50 Hz:
   the PCA9685 PWM frame rate). Gait generators can be advanced one yield at a time or for one
   control period (a "gait clock"), so gaits and policies share one loop.
5. **Actuator latency model.** A command takes effect after a delay (default 10 ms, an
   estimate: I2C write plus PWM frame), configurable, to be measured on the robot.
6. **Speed.** Profile; move the per-substep Python servo slew into MuJoCo where it can be
   (actuator `ctrlrange` plus a filter or position actuator with `kp` and `forcerange`
   matched to the torque-speed curve), and update the support-margin tracking only when metrics
   ask for it.
   *Done when:* at least 150x real time on one core headless with golden-equivalent behaviour
   (re-record golden only if the servo model changes on purpose, with a before/after
   comparison of `test_demos` numbers).

## Phase 4: Gymnasium environment (about 3 days)

1. **`VenomEnv(gymnasium.Env)`**, registered as `Venom-Walk-v0`, `Venom-GoTo-v0`,
   `Venom-Terrain-v0`. `render_mode` `rgb_array` / `human`.
2. **Observation** (all things the robot can sense; no ground truth by default):
   IMU roll, pitch and yaw rate (from the IMU model), the 12 commanded joint angles, the last
   action, a gait phase clock (sin, cos), the command (target speed / heading, or goal bearing
   and distance from odometry). Option `privileged=True` adds true velocity, contacts and
   terrain heights, for teacher-student training.
3. **Action modes** (one env, chosen at creation):
   * `gait`: choose a gait mode and turn factor per cycle (high level, a planner learns
     when to use which of the robot's gaits);
   * `residual` (recommended first): the robot's gait plays, the policy adds foot offsets
     (bounded, a few cm) every control step;
   * `feet`: absolute foot targets, 12 numbers;
   * `joints`: absolute joint targets, 12 numbers.
4. **Tasks and rewards** (`tasks.py`), each term logged separately in `info`:
   forward progress along the command, heading error, body tilt, energy (sum of |torque x
   velocity|), action rate, servo clamps and IK failures, feet slipping. Termination on a fall
   (tilt above 45 deg or trunk touching the ground); truncation at a time limit.
5. **Checks.** `gymnasium.utils.env_checker.check_env` passes; a `VectorEnv` of 8 runs with
   `AsyncVectorEnv`; seeding test; a smoke test that a random policy runs 1000 steps.

## Phase 5: domain randomisation and sim-to-real (about 2 days)

Per-episode ranges in `randomization.py`, each with its source:

| Parameter | Range (start) | Source |
|---|---|---|
| Foot friction | 0.5-1.2 | `sensitivity.json` sweep (nothing climbs at 0.4) |
| Trunk and payload mass | +/-10 %, 0-300 g payload | scale, `--payload` runs |
| Servo speed and torque | +/-15 % | AX-12A datasheet spread, estimate |
| Actuation latency | 0-30 ms | to measure on the robot |
| IMU noise, bias, lag | x0.5-x2 of the model | `IMUModel` defaults, estimate |
| Joint offset (calibration error) | +/-2 deg | estimate |
| Terrain | flat, ramp 0-15 deg, bumps 0-4 cm, gravel | existing generators |
| Push disturbances | 0-2 N for 0.1 s | estimate |

Also: a curriculum hook (terrain difficulty grows with success rate), and a measurement list
for the robot to pin the estimates (servo step response, I2C write time, IMU at rest).

## Phase 6: baselines, tooling and docs (about 2 days)

1. **Scripted baseline.** The robot's own gaits run through the same env and reward
   (`baselines/scripted.py`), giving the number to beat on each task.
2. **RL baseline.** PPO with Stable-Baselines3 on `Venom-Walk-v0`, residual actions: training
   script, config, seed, learning curve, saved policy, and an eval script that writes the
   same metrics as `test_demos` plus a video.
3. **Benchmark table** in the README: scripted vs PPO per task (speed, success, tilt, energy).
4. **Colab notebook**: install, make the env, watch a video, train for 10 minutes.
5. **Docs**: `docs/sim.md` (model, assumptions, limits), `docs/env.md` (spaces, rewards,
   tasks, randomisation), contributing guide, a changelog; website page "Train your own".

## Phase 7, later: policy on the robot

Not part of "ready for sim", listed so the design does not block it:

* a fixed-rate runner on the Jetson that calls `set_foot_targets` / `set_joint_targets` from a
  policy (ONNX, small MLP) at 50 Hz, with the same calibration and limits as the sim;
* safety: joint limits, tilt cut-off, a stand-up / sit-down routine, a dead-man switch on the
  gamepad;
* sim-vs-real logging with one format, so the same metrics compare both.

## Training budget (for planning)

At 57x real time per core today, one million 50 Hz control steps (about 5.5 hours of robot
time) take about 6 minutes on one core; 10 M steps take about an hour on one core, or under
15 minutes with 8 parallel environments. Phase 3's speed work targets 150x. If that is still
the bottleneck, MuJoCo's JAX backend (MJX) on the RTX 4070 Ti SUPER PC can run thousands of
environments, but it needs the servo model written in JAX: a separate project, only if needed.

## Order and effort

| Phase | Effort | Gate |
|---|---|---|
| 2 Package, config, calibration, CI | ~2 days | golden traces, CI green |
| 3 Sim core, reset, low-level API, speed | ~3 days | golden traces, reset determinism, >= 150x |
| 4 Gymnasium env and tasks | ~3 days | `check_env`, vector env, smoke test |
| 5 Domain randomisation | ~2 days | ranges documented, scripted gaits still pass on the nominal model |
| 6 Baselines, Colab, docs | ~2 days | PPO beats or matches the scripted gait on Walk, published numbers |

About two weeks of focused work. Phases 2 and 3 are mostly mechanical and protected by the
golden traces; 4 to 6 are where the design choices are.

## Risks

* **Servo model fidelity.** The sim models the AX-12A dynamics; RL exploits whatever the model
  gets wrong. Mitigation: randomise it (Phase 5) and measure the servo step response.
* **Static-gait robot, dynamic policies.** Policies may find fast, bouncy motions the real
  servos cannot follow. Mitigation: action-rate and energy penalties, latency, the residual
  action mode first.
* **Speed.** The Python servo loop limits throughput; Phase 3 item 6, then MJX if needed.
* **Behaviour drift during the move.** Golden traces after each step; re-record only on purpose.

## Decisions needed

1. Default action mode for the first benchmark: `residual` (recommended) or `joints`.
2. Whether the first policy must run on the Jetson Nano (keeps networks small, observation to
   sensed values only) or the sim is the target for now.
3. Package name on PyPI (`venom-quadruped`?), and whether to publish to PyPI at all.
