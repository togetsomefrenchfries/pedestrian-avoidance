import math
import unittest

import numpy as np

from dynamic_avoidance import ctrv_ekf
from dynamic_avoidance.ctrv_ekf import EkfTrack, ctrv_step
from dynamic_avoidance.tracking import Tracker


def numeric_jacobian(s, dt, eps=1e-6):
    jac = np.zeros((5, 5))
    for k in range(5):
        up, down = s.copy(), s.copy()
        up[k] += eps
        down[k] -= eps
        diff = ctrv_step(up, dt)[0] - ctrv_step(down, dt)[0]
        diff[3] = (diff[3] + math.pi) % (2 * math.pi) - math.pi
        jac[:, k] = diff / (2 * eps)
    return jac


def run_track(positions, dt=0.1, noise=0.0, seed=3):
    rng = np.random.default_rng(seed)
    track = None
    for k, p in enumerate(positions):
        z = np.asarray(p, dtype=float) + rng.normal(0., noise, 2)
        if track is None:
            track = EkfTrack(np.r_[z, 0., 0.], 0., 0.19, 1)
        else:
            track.predict(dt)
            track.correct(z, 0.19, k * dt)
    return track


class CtrvModelTest(unittest.TestCase):
    def test_jacobian_matches_finite_differences_turning_and_straight(self):
        for s in (np.array([1., -2., 0.4, 0.7, 0.3]), np.array([0., 0., 0.4, -2.0, 0.0]),
                  np.array([0., 0., -0.3, 1.0, -0.8])):
            np.testing.assert_allclose(ctrv_step(s, 0.5)[1], numeric_jacobian(s, 0.5), atol=1e-5)

    def test_prediction_follows_the_circle(self):
        radius, speed = 2.0, 0.4
        s = np.array([radius, 0., speed, math.pi / 2, speed / radius])
        predicted, _ = ctrv_step(s, math.pi * radius / speed / 2)  # quarter turn
        np.testing.assert_allclose(predicted[:2], [0., radius], atol=1e-9)


class EkfTrackTest(unittest.TestCase):
    def test_straight_walker_speed_heading_and_tight_spread(self):
        velocity = np.array([0.1, -0.4])
        track = run_track([velocity * 0.1 * k for k in range(60)], noise=0.01)
        np.testing.assert_allclose(track.state[2:], velocity, atol=0.05)
        self.assertLess(abs(track.turn_rate), 0.15)
        self.assertLess(track.process_noise, 4 * ctrv_ekf.ACCEL_NOISE)

    def test_turn_rate_converges_on_a_circle(self):
        radius, speed = 1.5, 0.4
        omega = speed / radius
        points = [(radius * math.cos(omega * 0.1 * k), radius * math.sin(omega * 0.1 * k))
                  for k in range(120)]
        track = run_track(points, noise=0.005)
        self.assertAlmostEqual(track.turn_rate, omega, delta=0.05)
        mean, _ = track.forecast(1.0)
        truth = radius * np.array([math.cos(omega * 12.9), math.sin(omega * 12.9)])
        self.assertLess(np.linalg.norm(mean[:2] - truth), 0.03)

    def test_reversing_walker_is_followed_through_zero_speed(self):
        # A harmonic sweep like the shm lanes: y = 1.8 sin(0.2 t).
        points = [(0., 1.8 * math.sin(0.22 * 0.1 * k)) for k in range(300)]
        rng = np.random.default_rng(0)
        track, worst = None, 0.
        for k, p in enumerate(points):
            z = np.asarray(p) + rng.normal(0., 0.01, 2)
            if track is None:
                track = EkfTrack(np.r_[z, 0., 0.], 0., 0.19, 1)
                continue
            track.predict(0.1)
            if k > 20:
                worst = max(worst, float(np.linalg.norm(track.state[:2] - p)))
            track.correct(z, 0.19, k * 0.1)
        self.assertLess(worst, 0.06)
        self.assertTrue(np.all(np.linalg.eigvalsh(track.ctrv_covariance) > 0))

    def test_two_point_start_sets_heading_from_displacement(self):
        track = EkfTrack(np.array([0., 0., 0., 0.]), 0., 0.19, 1)
        track.predict(0.1)
        track.correct(np.array([0., -0.04]), 0.19, 0.1)
        self.assertAlmostEqual(track.ctrv[3], -math.pi / 2, places=6)
        self.assertAlmostEqual(track.ctrv[2], 0.4, places=6)

    def test_cv_view_covariance_is_jacobian_mapped(self):
        track = run_track([(0.03 * k, 0.) for k in range(20)])
        state, cov = track.cv_view(track.ctrv, track.ctrv_covariance)
        np.testing.assert_allclose(state, track.state)
        np.testing.assert_allclose(cov, cov.T, atol=1e-12)
        self.assertTrue(np.all(np.linalg.eigvalsh(cov) > -1e-12))


class TrackerEkfTest(unittest.TestCase):
    def test_tracker_builds_ekf_tracks_and_labels_motion(self):
        tracker = Tracker(model='ekf')
        sensor = np.array([0., 0.])
        angles = np.linspace(-0.6, 0.6, 7)
        for k in range(15):
            centre = np.array([2.0, -1.0 + 0.04 * k])
            near = centre - 0.19 * np.array([1., 0.])
            arc = near + 0.19 * np.column_stack((1 - np.cos(angles), np.sin(angles)))
            tracker.update([arc], 0.1 * k, sensor)
        (track,) = tracker.tracks
        self.assertIsInstance(track, EkfTrack)
        self.assertTrue(track.moving)
        self.assertAlmostEqual(track.state[3], 0.4, delta=0.08)

    def test_unknown_model_is_rejected(self):
        with self.assertRaises(ValueError):
            Tracker(model='ukf')


if __name__ == '__main__':
    unittest.main()
