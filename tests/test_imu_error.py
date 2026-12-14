import math
import unittest

import numpy as np

from dynamic_avoidance import imu_error
from dynamic_avoidance.imu_error import HeadingError


class HeadingErrorTest(unittest.TestCase):
    def test_noise_free_model_is_the_bias_ramp(self):
        error = HeadingError(bias=0.001, bias_walk=0., angle_walk=0., reading_noise=0.)
        values = [error(t * 0.005) for t in range(0, 20001)]  # 100 s at 200 Hz
        self.assertAlmostEqual(values[-1], 0.1, places=9)

    def test_default_drift_is_small_over_a_run(self):
        finals = []
        for seed in range(20):
            error = HeadingError(seed)
            for k in range(0, 18001):  # 90 s at 200 Hz
                value = error(k * 0.005)
            finals.append(value)
        finals = np.degrees(finals)
        # About 0.45 deg from the bias, plus a few tenths from the walks.
        self.assertTrue(np.all(np.abs(finals) < 2.0), finals)
        self.assertAlmostEqual(float(np.median(finals)), 0.45, delta=0.25)

    def test_seeded_and_repeatable(self):
        a, b = HeadingError(7), HeadingError(7)
        self.assertEqual([a(t * 0.01) for t in range(100)], [b(t * 0.01) for t in range(100)])

    def test_repeated_stamp_does_not_integrate_twice(self):
        error = HeadingError(bias=1.0, bias_walk=0., angle_walk=0., reading_noise=0.)
        error(0.)
        error(0.4)
        self.assertAlmostEqual(error(0.4), 0.4)
        self.assertEqual(error.variance, 0.)
        self.assertAlmostEqual(HeadingError().variance, imu_error.READING_NOISE_RAD**2)
        self.assertLess(imu_error.READING_NOISE_RAD, math.radians(0.1))


if __name__ == '__main__':
    unittest.main()
