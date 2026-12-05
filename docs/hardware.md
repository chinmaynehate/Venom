# Hardware

What Venom is built from, and which numbers are measured, taken from the code, or estimated.
Setup and software are in [robot.md](robot.md); the 3D model is in [model/](../model/README.md).

## Bill of materials

| Part | Qty | Notes |
|---|---|---|
| Computer | 1 | [Jetson Nano](https://www.nvidia.com/en-in/autonomous-machines/embedded-systems/jetson-nano/) (a Raspberry Pi also works). Runs the gait code |
| Servos | 12 | Three per leg: hip yaw, femur, knee. [Dynamixel AX-12A](https://www.trossenrobotics.com/dynamixel-ax-12-robot-actuator.aspx), or any PWM servo above 20 kg·cm, for example a [35 kg·cm coreless servo](https://robokits.co.in/motors/rc-servo-motors/ultra-torque-dual-shaft-metal-gear-35kgcm-coreless-servo-w-t-acc) |
| Servo driver | 2 | [PCA9685](https://www.amazon.com/SunFounder-PCA9685-Channel-Arduino-Raspberry/dp/B014KTSMLA) 16-channel PWM boards on I2C. A [CM-530](https://www.trossenrobotics.com/p/cm-530-robotis-servo-controller.aspx) replaces them for Dynamixel servos |
| IMU | 1 | MPU-9250, read through RTIMULib (settings in `venom/robot/drivers/rtimulib/scripts/RTIMULib.ini`) |
| Chassis | 1 | Acrylic plates, Bioloid-style brackets. CAD in [`model/cad/`](../model/cad) |
| Feet | 4 | Small rubber balloons over the end-effector ball, for grip |
| Foot switches | 4 | Bump switches on GPIO (`JGpio.py`); not used by the gaits yet |
| Battery | 1 | Size and mass are estimates in the simulation model |

## Wiring

| Leg | PCA9685 address | Servo channels (hip, femur, knee) |
|---|---|---|
| A | `0x41` | 6, 4, 3 |
| B | `0x41` | 9, 8, 7 |
| C | `0x40` | 9, 2, 12 |
| D | `0x40` | 4, 3, 15 |

Both boards share one I2C bus (`SCL_1`, `SDA_1` on the Jetson header). Channel numbers, direction signs and
set points are in `servoId`, `dirVector` and `FixedPoints` in [`constants.py`](../venom/robot/constants.py).

## Dimensions and mass

| | Value | Source |
|---|---|---|
| Link lengths (hip drop, femur, tibia) | 5.5, 7.6, 16.3 cm | `linkLength` in the code |
| Hip bracket offset | about 4.5 cm | estimate from photos (the code assumes 0) |
| Total mass with payload | 1.82 kg | measured |
| Servo, AX-12A | 54.6 g, 32 x 50 x 40 mm, 1.5 N·m stall at 12 V, 59 rpm no load | datasheet |
| Controller, battery | 51 g, 90 g | estimates |

## Notes

- The code drives PWM servos through the PCA9685 boards. The simulation models AX-12A dynamics (torque falls with speed), which is the closest documented match.
- The IMU runs at about 80 Hz with some lag. The simulated noise figures are estimates until measured on the robot.
- Servo write latency over I2C affects cycle time on hardware; see the calibration in [sim/README.md](../sim/README.md).
