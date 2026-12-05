[![License](http://img.shields.io/:license-mit-blue.svg?style=flat-square)](http://badges.mit-license.org)

# Venom: Sprawling-Type Quadruped Robot

Venom is a 12-DOF quadruped with a sprawling (spider-like) stance: 12 servos, an IMU, and a
Jetson Nano running the gait code. Built as a legged-mobility research project at the Society
of Robotics and Automation, VJTI.

<a href="https://www.youtube.com/watch?v=NFO0sFC34yE&t=108s"><img src="https://i.imgur.com/M67nE8U.jpg" width="49%" alt="Venom robot (demo video)"></a>
<img src="sim/demo_gravel_goal.jpg" width="49%" alt="Venom in simulation, walking over gravel to a goal flag">

*Left: the robot ([demo video](https://www.youtube.com/watch?v=NFO0sFC34yE&t=108s)). Right: the same code in simulation, walking to a goal over 8 cm gravel.*

## Gaits

Creep, trot (forward / back), creep with IMU foot placement for uneven ground, creep turn,
turn on the spot, sideways creep, and IMU slope levelling.

## Repository

| Path | What |
|---|---|
| [`src/Quadruped/`](src/Quadruped) | Robot code: gaits, inverse kinematics, servo and IMU drivers. See [docs/robot.md](docs/robot.md) |
| [`sim/`](sim) | MuJoCo simulation running the unmodified robot code, demos and regression tests. See [sim/README.md](sim/README.md) |
| [`model/`](model) | 3D model: URDF, MJCF, whole-robot mesh (GLB / STL) and the Fusion 360 CAD parts. See [model/README.md](model/README.md) |
| [`experiments/`](experiments) | Ideas we explored but did not adopt, kept for the record. See [experiments/README.md](experiments/README.md) |

## Website

An interactive explainer, built on the real CAD model and the same controller: inverse kinematics, gaits, terrain limits, the simulation model, a sim-to-real comparison and a drivable robot.
Run it with `cd web && python3 -m http.server 8077`. Details in [web/README.md](web/README.md).

## Sim to real

The simulation tracks the robot where it can be measured: trot cycle time within 3% after calibrating servo latency (1.69 s vs 1.73 s), mass exact (1.82 kg),
and slope levelling cuts peak tilt on a 15° ramp from 19° to 8-12° in all 160 level runs. It does not yet predict loaded walking (real creep with payload is slower)
or the true payload limit. A sensitivity sweep (252 runs over friction and IMU noise) shows friction decides the climb. See [sim/README.md](sim/README.md).

## Quick start (simulation)

```shell
python3 -m venv .venv
.venv/bin/pip install mujoco numpy glfw imageio imageio-ffmpeg matplotlib
.venv/bin/python sim/demo.py          # autonomous walk to a goal over gravel
.venv/bin/python sim/teleop.py        # drive it with the keyboard
.venv/bin/python sim/test_demos.py    # regression tests
```

## On the robot

```shell
python3 src/Quadruped/Quadruped.py    # dynamic creep (CREEP_DYN)
```

Hardware, setup and the code structure: [docs/robot.md](docs/robot.md).

## License

[MIT](LICENSE)
