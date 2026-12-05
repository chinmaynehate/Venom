# Robot code

The control code in [`src/Quadruped/`](../src/Quadruped) runs on the robot's Jetson Nano (a
Raspberry Pi works too). The same files run unmodified in the [simulation](../sim/README.md).

## Hardware

Full parts list, wiring and dimensions: [hardware.md](hardware.md).

- [Jetson Nano](https://www.nvidia.com/en-in/autonomous-machines/embedded-systems/jetson-nano/) (or a Raspberry Pi)
- 12 servos: [Dynamixel AX-12A](https://www.trossenrobotics.com/dynamixel-ax-12-robot-actuator.aspx) or any PWM servo with more than 20 kg·cm of torque (alternative: [35 kg·cm coreless servo](https://robokits.co.in/motors/rc-servo-motors/ultra-torque-dual-shaft-metal-gear-35kgcm-coreless-servo-w-t-acc))
- Two [PCA9685 16-channel PWM drivers](https://www.amazon.com/SunFounder-PCA9685-Channel-Arduino-Raspberry/dp/B014KTSMLA) on I2C (0x40: legs C, D; 0x41: legs A, B), or a [CM-530](https://www.trossenrobotics.com/p/cm-530-robotis-servo-controller.aspx) for Dynamixel servos
- MPU-9250 IMU, read through RTIMULib
- Acrylic chassis: Fusion 360 files in [`model/cad/`](../model/cad); the full 3D model (URDF, MJCF, GLB) is in [`model/`](../model/README.md)

## Setup

Python 3.6+.

```shell
git clone https://github.com/chinmaynehate/Venom.git
python3 -m pip install numpy adafruit-circuitpython-servokit
```

The IMU needs RTIMULib's Python bindings, built from
[`Core/imu/RTIMULib2`](../src/Quadruped/Core/imu); its settings are in
`Core/imu/scripts/RTIMULib.ini`.

Run (dynamic creep, from any directory):

```shell
python3 src/Quadruped/Quadruped.py
```

## Using it

```python
from Quadruped import Quadruped
from constants import servoId, dirVector, FixedPoints, CREEP, CREEP_DYN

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

| Module | Responsibility |
|---|---|
| `Quadruped.py` | `Quadruped` and `Leg`: gaits, slope levelling, the IMU touch-down search, `walk()` / `walkOnce()` |
| `constants.py` | Gait parameters (`Creep`, `Trot`, `SpotRotate`, `CreepSide`, `SlopeLevel`), touch-down thresholds, servo IDs and set points, mode IDs, link lengths; `initHardware()` |
| `hardware.py`, `runner.py` | The hardware interface (`RealHardware`) and `drive()`, which plays a gait generator against a clock |
| `Core/kinematics.py` | Inverse kinematics: foot position `(x, y, z)` to joint angles |
| `Core/pwmServo.py` | Servo interface (PCA9685 via `adafruit_servokit`) |
| `Core/IMU.py` | IMU thread (RTIMULib); `read()` returns (yaw, pitch, roll) |
| `Core/GPS.py`, `Core/kalman_filter.py` | GPS reader and Kalman filter (not used by the gaits yet) |
| `Components/Gamepad.py` | Linux joystick input (not connected to the gaits yet) |
| `JGpio.py` | GPIO for the foot bump switches (not used by the gaits yet) |
| `unit_Tests/` | Scripts that drive individual servos |

## Before trusting the tuned constants on the robot

The gait constants were tuned in the simulation. On the robot, check:

- the IMU signs: tilt it nose-down and left-side-up by hand; `IMU.read()` pitch and roll should
  both go positive, else flip `SlopeLevel.PITCH_SIGN` / `ROLL_SIGN`;
- the touch-down thresholds (`touchDown*` in `constants.py`) against the real IMU's noise: log
  `IMU.read()` standing still for a minute;
- one cycle of each gait at a time before running them continuously.
