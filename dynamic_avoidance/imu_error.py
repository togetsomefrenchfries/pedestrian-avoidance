"""Small, realistic heading error for the simulated IMU.

Gazebo's IMU orientation is the true orientation of the link, so the `imu`
and `ekf` localization modes see a perfect heading. A real IMU heading
(gyro integration in the IMU's own attitude filter, no magnetometer) drifts.
With `imu_noise` on, heading_odom adds this error to the IMU yaw before use:

    error(t) = integral of (b0 + b(t) + n(t)) dt  +  w(t)

    b0    residual gyro bias after start-up calibration      0.005 deg/s
    b(t)  bias instability, a random walk                    0.0005 deg/s/sqrt(s)
    n(t)  angle random walk (gyro white noise)               0.015 deg/s/sqrt(Hz)
    w(t)  white noise on each heading reading                0.05 deg

The figures are typical of a consumer MEMS gyro such as the ICM-20648 on the
Burger's OpenCR board: noise density 0.015 deg/s/sqrt(Hz), and a bias
residual of a few thousandths of a degree per second once the board has been
calibrated at rest. Over a 90 s run the bias alone turns the heading by about
0.45 deg. The random generator is seeded, so a run can be repeated.
"""
import math

import numpy as np

DEG = math.pi / 180.
BIAS_RAD_S = 0.005 * DEG
BIAS_WALK_RAD_S_RTS = 0.0005 * DEG
ANGLE_RANDOM_WALK_RAD_RTS = 0.015 * DEG
READING_NOISE_RAD = 0.05 * DEG
MAX_STEP_S = 0.5


class HeadingError:
    """Accumulates the heading error along the IMU message stamps."""

    def __init__(self, seed=1, bias=BIAS_RAD_S, bias_walk=BIAS_WALK_RAD_S_RTS,
                 angle_walk=ANGLE_RANDOM_WALK_RAD_RTS, reading_noise=READING_NOISE_RAD):
        self.rng = np.random.default_rng(seed)
        self.bias = bias
        self.bias_walk = bias_walk
        self.angle_walk = angle_walk
        self.reading_noise = reading_noise
        self.drift = 0.
        self.stamp = None

    def __call__(self, stamp_s):
        """Heading error in radians at stamp_s (simulation seconds)."""
        if self.stamp is not None and stamp_s > self.stamp:
            dt = min(stamp_s - self.stamp, MAX_STEP_S)
            self.drift += self.bias * dt + self.angle_walk * math.sqrt(dt) * self.rng.standard_normal()
            self.bias += self.bias_walk * math.sqrt(dt) * self.rng.standard_normal()
        if self.stamp is None or stamp_s > self.stamp:
            self.stamp = stamp_s
        return self.drift + self.reading_noise * self.rng.standard_normal()

    @property
    def variance(self):
        """Variance to report with a reading: white reading noise only."""
        return self.reading_noise**2
