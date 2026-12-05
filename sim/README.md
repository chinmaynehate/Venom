# Simulation

Runs the unmodified robot code ([`venom/robot/`](../venom/robot)) in [MuJoCo](https://mujoco.org).
The robot code takes its hardware as one object (servo boards, IMU, clock: [`hardware.py`](../venom/robot/hardware.py));
`venom.sim.SimHardware` is that object here: servo writes become actuator targets, the IMU is a model
of the MPU-9250, and the clock steps the physics. Nothing is patched.

<img src="demo_gravel_closeup.jpg" alt="Venom crossing gravel in the simulation, with its path traced in pink">

## Layout

The simulator is a library, [`venom/sim/`](../venom/sim); this folder holds the scripts that use it.

| Module | |
|---|---|
| `physics.py` | `Physics`: MuJoCo, the servo model (slew limit, torque-speed curve, optional actuation delay), `reset()`. Headless; all an RL environment needs |
| `sensors.py` | `IMUModel` |
| `metrics.py`, `render.py` | Peak tilt, heading, CoM trail, support margin; video, viewer, trail and goal markers |
| `world.py` | `SimWorld`: the three together, as the demos use it |
| `hardware.py` | `SimHardware` and `make_robot(world)`: the robot's own code on simulated hardware |
| `model.py`, `servo_spec.py`, `visual_parts.py`, `cad/` | The robot model (from the CAD files and photos) and the AX-12A servo model |

**Speed.** `quality="accurate"` (the default, and what every number here was measured with) runs
about 70x real time on one core. `quality="fast"` or `"faster"` (or `VENOM_SIM_QUALITY=fast`) drop
the friction solver's noslip pass, and `"faster"` also takes 4 ms steps: about 180x and 350x. On flat
ground they walk the same (within 5 % in `tests/test_sim.py`); on stairs `fast` fails and creep turns
come out a little wider, so train with them, evaluate with `accurate`. Python is only a quarter of
the cost: the rest is MuJoCo's contact solver.

## Setup

Python 3.10+, from the repository root:

```shell
python3 -m venv .venv
.venv/bin/pip install -e ".[sim]"      # from the repository root: the venom package, MuJoCo and the demo tools
```

## Demos

| Script | What it does |
|---|---|
| `demo.py` | Autonomous: walks to a goal flag (or waypoints) over gravel, steering with its own gaits (spot rotate, creep turn, creep) from the IMU heading, and side-stepping out when wedged on a rock |
| `run_gait.py` | One gait at a time, walking to a goal flag, on any terrain; prints distance, servo clamps, stability |
| `teleop.py` | Keyboard driving: W creep, Shift+W trot, W+A/D creep turn, S back, A/D sideways, Q/E spot rotate, L levelling, H tall stance |

```shell
.venv/bin/python sim/demo.py                                   # 8 cm gravel, goal 1.7 m away
.venv/bin/python sim/demo.py --goal 1.2,-0.8 --goal 0,0        # waypoints
.venv/bin/mjpython sim/run_gait.py --gait creep_dyn --slope 10 --on-slope --view --speed 4
.venv/bin/mjpython sim/run_gait.py --gait creep --terrain stairs --rough 4 --stance -19 --view --speed 4
.venv/bin/python sim/teleop.py --terrain gravel --rough 6 --tall
```

`run_gait.py --view` uses MuJoCo's viewer, which needs `mjpython` on macOS. `--help` lists every
option; `--video FILE` saves a video, `--plot FILE` a top-down path plot, `--summary FILE` the
results as JSON.

**Terrains:** flat, ramps (`--slope DEG`), bumps / blocks / stairs / hill
(`--rough CM --terrain ...`), and a 4 x 4 m gravel field (`--terrain gravel --rough CM`).
The robot gets across gravel with rocks up to 8 cm (tall stance, `--stance -19`).

## Tests

```shell
.venv/bin/python sim/test_demos.py            # all cases, in parallel; exit code 1 on a failure
.venv/bin/python sim/test_demos.py -k creep   # only the matching cases
```

Every demo above, run headless (about 30 s on 10 cores): each must reach its goal with no servo
clamps or falls, within a time budget. Also: the IK against the model over the leg's whole
workspace, every gait's foot positions within servo travel (`test_model.py`), all 100
gait-to-gait switches (`test_transitions.py`), and the exact servo-write and IMU-read trace of every gait
against the recorded ones in `golden/` (`golden.py`; `--record` only when behaviour changes on purpose).

## The model

Built from the CAD files and photos of the robot (`venom_model.py`, `cad/`). It is exported for
other simulators and 3D tools (URDF, MJCF, GLB) to [`model/`](../model/README.md) by `export_model.py`. The physics is
simple: four foot spheres, the base plate, and mass-only shapes, 12 position-controlled servos
with the AX-12A's speed and torque curve. The detailed meshes are visual only.

<img src="photo_compare.png" width="70%" alt="Photos of the robot next to the simulation model">

The IMU (`venom.sim.sensors.IMUModel`) behaves like the robot's MPU-9250 with RTIMULib: 80 Hz, 25 ms lag,
noise, a wandering pitch / roll bias and yaw drift. `--ideal-imu` gives the true angles instead.
The noise figures are estimates; measure them on the robot to refine them.

## Sensitivity and calibration

```shell
.venv/bin/python sim/sensitivity.py   # a few minutes; writes sim/sensitivity.json
```

Re-runs the ramp, stairs and gravel results while the two least certain numbers vary: foot friction and IMU noise (20 noise seeds per ramp cell, 10 rock layouts per gravel cell, 252 runs).
Stairs count as success when the goal region is reached. Environment overrides used by the sweep:

| Variable | Effect |
|---|---|
| `VENOM_FOOT_MU` | sliding friction of the feet (default 1.5) |
| `VENOM_IMU_NOISE` | scales IMU noise and bias (default 1) |
| `VENOM_IMU_SEED` | IMU noise seed |
| `VENOM_WRITE_LATENCY` | seconds each servo write blocks, to mimic I2C and Python overhead (default 0) |

Findings: levelling lowers peak tilt in every level run; nothing climbs the ramp at μ 0.4; doubling IMU noise costs the ramp at μ 1.5 (14/20); 8 cm gravel succeeds 7/10 or better in every cell.
Cycle times in footage are estimated by autocorrelation of motion energy, checked against sim clips with known timing.

## Results

| | |
|---|---|
| <img src="slope15_levelling.png" alt="Climbing a 15 degree slope with and without levelling"> | IMU slope levelling on a 15° ramp: without (left), the body tilts with the slope; with (right), each leg's stance height follows the ground |
| <img src="rough_compare.png" alt="Creep and dynamic creep on bumps"> | Creep (left) and the dynamic creep with IMU foot placement (right) on 5 cm bumps |
| <img src="stairs_tall_stance.png" alt="Climbing 4 cm stairs with the tall stance"> | 4 cm stairs: the normal stance (left) stalls at the first step; the tall stance (right, 5 cm foot lift) climbs |
| <img src="creep_turn_left_path.png" alt="Path of the creep turn"> | Creep turn: the body's path, a circle of about 96 cm radius |
