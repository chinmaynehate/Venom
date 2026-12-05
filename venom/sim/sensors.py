"""Simulated sensors."""
import math, os
import numpy as np


class IMUModel:
    """The robot's IMU as drivers/imu.py reads it: an MPU-9250 (RTIMULib.ini IMUType=7) at 80 Hz,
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
