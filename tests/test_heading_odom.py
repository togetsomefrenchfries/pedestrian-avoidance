import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import yaml

from dynamic_avoidance.wheel_travel import WheelTravel
from evaluation.metrics import alignment
from evaluation.run import configure_controller, ROOT


class HeadingTests(unittest.TestCase):
    def test_route_settings_only_add_goal_align_and_local_goal(self):
        with TemporaryDirectory() as directory:
            target = Path(directory) / 'controller.yaml'
            baseline = yaml.safe_load((ROOT / 'nav2/controller.yaml').read_text())
            configure_controller(target)
            changed = yaml.safe_load(target.read_text())
            for name in ('Predictive', 'Layered'):
                control = changed['controller_server']['ros__parameters'][name]
                self.assertEqual(control['critics'][-2:], ['GoalAlign', 'crowd_dwb::PredictiveCritic'])
                control['critics'].remove('GoalAlign')
                self.assertEqual(control.pop('GoalAlign.scale'), 36.0)
                self.assertEqual(control.pop('GoalAlign.forward_point_distance'), 0.32)
                self.assertEqual(control.pop('forward_prune_distance'), .85)
                self.assertEqual(control.pop('prune_distance'), .65)
                self.assertTrue(control.pop('shorten_transformed_plan'))
            self.assertEqual(changed, baseline)

    def test_turn_error_does_not_rotate_the_corrected_path(self):
        wheel = WheelTravel()
        wheel.update(0., 0., 0., 0.)
        wheel.update(0., 0., -math.pi/2, -math.pi/3)
        x, y = wheel.update(0., -1., -math.pi/2, -math.pi/3)
        self.assertAlmostEqual(x, .5)
        self.assertAlmostEqual(y, -math.sqrt(3)/2)

    def test_reverse_and_lateral_noise(self):
        wheel = WheelTravel()
        wheel.update(0., 0., 0., 0.)
        self.assertEqual(wheel.update(-.2, .01, 0., 0.), (-.2, 0.))

    def test_wraparound_uses_short_turn(self):
        wheel = WheelTravel()
        wheel.update(0., 0., 0., math.pi - .01)
        x, y = wheel.update(1., 0., 0., -math.pi + .01)
        self.assertAlmostEqual(x, -1.)
        self.assertAlmostEqual(y, 0.)

    def test_truth_interpolation_and_duplicate_event(self):
        with TemporaryDirectory() as path:
            folder = Path(path)
            (folder / 'trial').mkdir()
            (folder / 'truth.csv').write_text(
                'sim_s,x_m,y_m,yaw_rad\n0,0,0,3.1\n2,2,0,-3.1\n')
            (folder / 'trial/trial.csv').write_text(
                'sim_s,elapsed_s,odom_x_m,odom_y_m,odom_yaw_rad\n'
                + f'1,0,1,0.5,{-math.pi}\n' * 2)
            _, _, errors, angles = alignment(folder)
            self.assertEqual(errors.tolist(), [.5])
            self.assertAlmostEqual(angles[0], 0.)
