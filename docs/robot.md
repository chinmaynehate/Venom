# Robot code

The control code in [`venom/robot/`](../venom/robot) runs on the robot's Jetson Nano (a
Raspberry Pi works too). The same files run unmodified in the [simulation](../sim/README.md).

## Hardware

Full parts list, wiring and dimensions: [hardware.md](hardware.md).

- [Jetson Nano](https://www.nvidia.com/en-in/autonomous-machines/embedded-systems/jetson-nano/) (or a Raspberry Pi)
- 12 servos: [Dynamixel AX-12A](https://www.trossenrobotics.com/dynamixel-ax-12-robot-actuator.aspx) or any PWM servo with more than 20 kg·cm of torque (alternative: [35 kg·cm coreless servo](https://robokits.co.in/motors/rc-servo-motors/ultra-torque-dual-shaft-metal-gear-35kgcm-coreless-servo-w-t-acc))
- Two [PCA9685 16-channel PWM drivers](https://www.amazon.com/SunFounder-PCA9685-Channel-Arduino-Raspberry/dp/B014KTSMLA) on I2C (0x40: legs C, D; 0x41: legs A, B), or a [CM-530](https://www.trossenrobotics.com/p/cm-530-robotis-servo-controller.aspx) for Dynamixel servos
- MPU-9250 IMU, read through RTIMULib
- Acrylic chassis: Fusion 360 files in [`model/cad/`](../model/cad); the full 3D model (URDF, MJCF, GLB) is in [`model/`](../model/README.md)

## Setup

Python 3.7+ (on a Jetson Nano's Python 3.6: also `pip install dataclasses`).

```shell
git clone https://github.com/chinmaynehate/Venom.git
cd Venom
python3 -m pip install numpy adafruit-circuitpython-servokit
```

The IMU needs RTIMULib's Python bindings, built from
[`drivers/rtimulib/`](../venom/robot/drivers/rtimulib); its settings are in
`drivers/rtimulib/scripts/RTIMULib.ini`.

Run (dynamic creep, from the repository folder):

```shell
python3 -m venom.robot
```

## Using it

```python
from venom.robot import Quadruped
from venom.robot.constants import servoId, dirVector, FixedPoints, CREEP, CREEP_DYN

venom = Quadruped(servoId)
venom.setParams(dirVector, FixedPoints)   # opens the servo boards (constants.initHardware)
venom.go2CreepStartPosition()
venom.walkOnce(CREEP)                     # one gait cycle; walk(Mode) loops
```

Importing the modules needs no hardware: the I2C bus, servo boards, IMU library and GPIO are
opened on first use.

## Hardware and time

`Quadruped(servoId, hw=...)` takes one object for everything outside the code (`hardware.py`):
the two servo boards `kit1` / `kit2`, `imu_read()` and `sleep(dt)`. The default, `RealHardware`, is
the robot (I2C, RTIMULib, `time.sleep`). The simulation passes its own, so the same gait code runs
against MuJoCo with nothing patched.

Gaits never sleep. They are generators that `yield dt` after each servo move, meaning "wait
dt seconds for the servos to get there". `walkOnce(Mode)` runs one cycle to the end
(`runner.drive`, which calls `hw.sleep(dt)` per yield); `cycle(Mode)` returns the generator, for
a caller that steps time itself, such as a simulator or an RL environment. `Creep`, `Trot`,
`spot_rotate`, `Leg.step` and the rest are generators too: use `yield from`, as calling one
alone does nothing.

## Gait modes

Defined in `constants.py`, run with `Quadruped.walkOnce(Mode)` (one cycle) or `walk(Mode)` (loops).

| Mode | Gait |
|---|---|
| `CREEP` | Static creep, one leg at a time |
| `TROT` / `TROT_BACK` | Diagonal-pair trot, forward / backward |
| `CREEP_DYN` | Creep that finds the ground with each foot: the foot is lowered until the IMU shows its corner of the body rising (`Leg.step_with_touchdown`, `touchdown.py`); `hold_body_height` keeps the body height |
| `CREEP_TURN_LEFT` / `_RIGHT` | Creep forward while turning (`creep_turn`) |
| `SPOT_ROTATE_LEFT` / `_RIGHT` | Turn on the spot (`spot_rotate`) |
| `CREEP_SIDE_LEFT` / `_RIGHT` | Sideways creep / crab walk (`creep_side`) |

`Quadruped.slopeLevelling = True` keeps the body level on inclines (`levelling.level_body`, from the IMU)
in the creep-type gaits. Before a spot rotate or sideways creep, coming from another gait, call
`go2CreepStartPosition()` (see `sim/sim_window.needs_creep_stance` for the full rule).

## Modules

All under [`venom/robot/`](../venom/robot).

| Module | Responsibility |
|---|---|
| `quadruped.py` | `Quadruped`: setup, the creep stance, mode to gait, `walk()` / `walkOnce()` / `cycle()`, low-level control, `reset()` |
| `leg.py` | `Leg`: inverse kinematics onto three servos; `lift`, `swing`, `drop`, `step`, `step_with_touchdown` |
| `gaits/` | `creep.py` (creep, turn, dynamic), `trot.py`, `quarter_push.py` (spot rotate, sideways creep): generators over a `Quadruped` |
| `touchdown.py`, `levelling.py` | The IMU touch-down search for `CREEP_DYN`; slope levelling |
| `config.py` | Gait and touch-down parameters as frozen dataclasses (`RobotConfig`) |
| `constants.py` | What the robot is: servo IDs and set points, mode IDs, link lengths, bump pins; `initHardware()` |
| `calibration.py` | Servo angle to IK angle and back, the 0-180 limit; shared by the robot and the sim |
| `hardware.py`, `runner.py` | The hardware interface (`RealHardware`), `drive()` which plays a gait against a clock, `Stepper` which plays it in fixed time slices |
| `kinematics.py` | Inverse kinematics: foot position `(x, y, z)` to joint angles |
| `drivers/` | `pwm_servo.py` (PCA9685 via `adafruit_servokit`), `imu.py` (RTIMULib thread; `read()` returns yaw, pitch, roll), `gpio.py` (foot bump switches, not used by the gaits yet) |
| `extras/` | Old bench scripts, GPS, Kalman filter, joystick input: not used by the gaits |

## Parameters, low-level control, reset

Gait parameters are frozen dataclasses (`config.py`); change one by making a new config:

```python
venom.cfg = venom.cfg.replace("creep", default_z=-19)    # taller stance (then go2CreepStartPosition())
```

Besides the gaits, a controller can command the legs directly (`set_joint_targets` in IK degrees,
`set_foot_targets` in the leg frame, both through the same calibration and limits as the gaits;
`commanded_angles()` reads back what was sent). Limited servo writes and unreachable foot targets
are counted in `venom.stats`, not printed. `venom.reset()` returns to the power-up state.

## Before trusting the tuned constants on the robot

The gait constants were tuned in the simulation. On the robot, check:

- the IMU signs: tilt it nose-down and left-side-up by hand; `imu.read()` pitch and roll should
  both go positive, else flip `LevelConfig.pitch_sign` / `roll_sign`;
- the touch-down thresholds (`touchDown*` in `constants.py`) against the real IMU's noise: log
  `imu.read()` standing still for a minute;
- one cycle of each gait at a time before running them continuously.
