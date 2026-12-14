import math
import unittest

import numpy as np

from dynamic_avoidance.pose_ekf import PoseEKF, motion, wrap
from dynamic_avoidance.wheel_travel import wheel_increment


class PoseEKFTests(unittest.TestCase):
    def test_jacobians_against_finite_differences(self):
        args = np.array([2., 1., .8, .15, -.21])

        def f(z):
            return motion(z[:3], z[3], z[4])[0]

        _, gx, gu = motion(args[:3], *args[3:])
        numeric = np.array([(f(args+d) - f(args-d)) / 2e-6 for d in 1e-6*np.eye(5)]).T
        np.testing.assert_allclose(np.column_stack([gx, gu]), numeric, atol=1e-8)

    def test_known_arc_and_reverse(self):
        dx, turn = wheel_increment((0., 0., 0.), (1., 1., math.pi/2))
        est = PoseEKF()
        est.update(0, (0., 0., 0.), 0.)
        est.predict(dx, turn, 1.)
        np.testing.assert_allclose(est.state, (1., 1., math.pi/2))
        est.predict(-1., 0., 1.)
        np.testing.assert_allclose(est.state, (1., 0., math.pi/2), atol=1e-12)

    def test_wrap_both_wheels_and_measurement(self):
        est = PoseEKF()
        est.update(0, (0., 0., 3.13), 3.13)
        _, _, theta = est.update(20_000_000, (0., 0., -3.13), -3.12)
        self.assertLess(abs(wrap(theta + 3.12)), .011)
        est.correct(3.13, .1)
        self.assertGreater(abs(est.state[2]), 3.)

    def test_yaw_innovation_and_covariance(self):
        est = PoseEKF()
        est.covariance = np.diag([1., 1., .09])
        est.correct(.2, .01)
        self.assertAlmostEqual(est.state[2], .18)
        self.assertAlmostEqual(est.covariance[2, 2], .009)
        est.predict(.1, .1, .1)
        self.assertNotEqual(est.covariance[1, 2], 0.)
        out = np.zeros(36)
        est.write_covariance(out)
        idx = [0, 1, 5]
        np.testing.assert_allclose(out.reshape(6, 6)[np.ix_(idx, idx)], est.covariance)

    def test_stale_samples_and_covariance_stability(self):
        est = PoseEKF()
        for i in range(1000):
            est.update(i*20_000_000, (.003*i, 0., .01*i), wrap(.009*i))
        self.assertTrue(np.isfinite(est.state).all())
        self.assertGreaterEqual(np.linalg.eigvalsh(est.covariance).min(), -1e-14)
        np.testing.assert_allclose(est.covariance, est.covariance.T)
        with self.assertRaises(ValueError):
            est.update(1, (0., 0., 0.), 0.)
