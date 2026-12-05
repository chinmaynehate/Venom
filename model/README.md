# Robot model

The 3D model of Venom: the original CAD parts, and the assembled robot exported for simulators and
3D tools. It is the same model the [simulation](../sim/README.md) runs.

<img src="venom_stand.jpg" width="70%" alt="The Venom model standing, rendered from scene.xml">

| File | What | Opens in |
|---|---|---|
| [`venom.urdf`](venom.urdf) | Links, joints, limits, masses, inertias, visual meshes, foot collision spheres | Gazebo, PyBullet, Isaac Sim, Webots, ROS / RViz, MuJoCo |
| [`venom.xml`](venom.xml) | MJCF: the above plus servo actuators, foot contact, keyframe `stand` | MuJoCo, and simulators that import MJCF |
| [`scene.xml`](scene.xml) | `venom.xml` on a floor, with lights | MuJoCo viewer |
| [`venom_standing.glb`](venom_standing.glb) | The whole robot as one coloured mesh, standing | Blender, three.js, any glTF viewer |
| [`venom_standing.stl`](venom_standing.stl) | The same, no colours, in **millimetres** | CAD tools, slicers |
| [`meshes/`](meshes) | STL part meshes used by the URDF and MJCF (metres) | |
| [`cad/`](cad) | Original Fusion 360 parts: frame top, base and floor plates, tibia side plate, end effector | Fusion 360 |

Units are metres, kilograms and radians, except the STL of the whole robot. Legs: A front-left,
B rear-left, C rear-right, D front-right. Each has three joints: `yaw_X` (hip), `femur_X`, `knee_X`.
The `foot_X` and `imu_link` frames mark the foot tips and the IMU.

## Quick look

```shell
.venv/bin/python -m mujoco.viewer --mjcf model/scene.xml
```

```python
import pybullet as p
p.connect(p.GUI)
robot = p.loadURDF("model/venom.urdf", basePosition=[0, 0, 0.2])
```

Mesh paths in the URDF are relative to the file. For ROS, put the folder in a package and
change them to `package://<your_package>/meshes/...`.

## How it was made

There is no assembly file, only the five part files in `cad/`. The plates and tibia come from
those parts; the servos (Dynamixel AX-12A), brackets and controller were modelled from the
datasheets and photos of the robot. The assembly and some sizes are estimates read off photos.
[`venom/sim/model.py`](../venom/sim/model.py) lists which ones.

All files except `cad/` and `meshes/` are generated, so edit the model in `sim/`, then:

```shell
.venv/bin/python sim/export_model.py
```

`sim/test_model.py` checks that the exports match the simulation's model.

URDF cannot hold everything in the MJCF. These stay MuJoCo-only:

- the servo controllers (position control gains and the AX-12A torque-speed curve); the URDF
  has the effort and velocity limits;
- the rubber feet's friction and softness;
- joint armature.
