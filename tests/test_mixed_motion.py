"""Geometry, lifecycle and commanded-speed invariants for the mixed fixture."""
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from simulation.mixed_motion import (ARC_RADIUS, ARC_SPAN, BELT_INTERVAL,
                                     BELT_EDGE_Y, BELT_SPEED, BELT_LANES,
                                     SPEED_LIMIT, positions)
from simulation.world import write_world


class MixedMotionTests(unittest.TestCase):
    def test_independent_footprint_referee_boundary(self):
        from evaluation.mixed_truth import footprint_gap
        self.assertGreater(footprint_gap((0., 0.), (.30, 0.)), 0.)
        self.assertLess(footprint_gap((0., 0.), (.29, 0.)), 0.)
        self.assertAlmostEqual(footprint_gap((0., 0.), (.295, 0.)), 0.)

    def test_mixed_route_crosses_lanes_on_centerline(self):
        from builtin_interfaces.msg import Time
        from dynamic_avoidance.trial import reference_path
        path = reference_path((0., 0.), Time())
        self.assertTrue(all(p.pose.position.y == 0. for p in path.poses))
        self.assertEqual(path.poses[-1].pose.position.x, 15.)

    def test_robot_speed_unchanged_and_obstacle_cap_below_requested_limit(self):
        import yaml
        from simulation.mixed_motion import ROBOT_MAX_SPEED
        path = Path(__file__).resolve().parents[1] / 'nav2/controller.yaml'
        config = yaml.safe_load(path.read_text())['controller_server']['ros__parameters']['Predictive']
        self.assertEqual(config['max_vel_x'], ROBOT_MAX_SPEED)
        self.assertEqual(config['max_speed_xy'], ROBOT_MAX_SPEED)
        self.assertLess(SPEED_LIMIT, .45)

    def test_population_bounds_and_speed_over_many_cycles(self):
        dt = .02
        previous = positions(0.)
        for seconds in np.arange(dt, 180., dt):
            current = positions(seconds)
            self.assertTrue(11 <= len(current) <= 12)
            for name, xy in current.items():
                self.assertTrue(1. <= xy[0] <= 14.)
                self.assertLessEqual(abs(xy[1]), BELT_EDGE_Y + 1e-9)
                self.assertLess(abs(xy[1]) + .19, 3.68)
                if name in previous:
                    speed = math.dist(xy, previous[name]) / dt
                    self.assertLessEqual(speed, SPEED_LIMIT + 1e-9, name)
            previous = current

    def test_belts_spawn_every_six_seconds_without_reusing_identity(self):
        for generation in range(5):
            stamp = generation * BELT_INTERVAL
            for belt, (x, tilt, phase) in enumerate(BELT_LANES):
                birth = stamp + phase
                duration = 2 * BELT_EDGE_Y / math.cos(tilt) / BELT_SPEED
                name = f'crowd_obstacle_belt{belt + 1}_{generation}'
                self.assertNotIn(name, positions(birth - .001))
                self.assertAlmostEqual(positions(birth)[name][1], -BELT_EDGE_Y)
                self.assertAlmostEqual(positions(birth)[name][0], x - BELT_EDGE_Y * math.tan(tilt))
                self.assertNotIn(name, positions(birth + duration + .001))
                self.assertAlmostEqual(positions(birth + duration - .001)[name][1],
                                       BELT_EDGE_Y, delta=.001)
        self.assertEqual(BELT_LANES[0][0], 1.2)

    def test_arc_length_and_centerline_stop(self):
        self.assertAlmostEqual(ARC_RADIUS * ARC_SPAN, 3.6)
        self.assertEqual(positions(4.5)['crowd_obstacle_stop_go'], (12.0, 0.))
        self.assertEqual(positions(7.49)['crowd_obstacle_stop_go'], (12.0, 0.))

    def test_mirrored_arc_bends_toward_goal_and_is_faster(self):
        from simulation.mixed_motion import ARC2_SPEED, ARC_SPEED, LANE_CENTERS_X
        first = [positions(t)['crowd_obstacle_arc'] for t in np.arange(0., 60., .05)]
        second = [positions(t)['crowd_obstacle_arc2'] for t in np.arange(0., 60., .05)]
        self.assertLessEqual(max(x for x, _ in first), LANE_CENTERS_X[4] + 1e-9)
        self.assertGreaterEqual(min(x for x, _ in second), LANE_CENTERS_X[5] - 1e-9)
        self.assertAlmostEqual(max(x for x, _ in second) - LANE_CENTERS_X[5],
                               ARC_RADIUS * (1 - math.cos(ARC_SPAN / 2)), delta=.01)
        self.assertGreater(ARC2_SPEED, ARC_SPEED)
        self.assertLess(ARC2_SPEED, SPEED_LIMIT)

    def test_variable_speed_walker_is_fast_slow_fast_and_never_stops(self):
        from simulation.mixed_motion import (LANE_CENTERS_X, VARY_DURATION, VARY_MEAN_SPEED,
                                             VARY_SWING)
        dt = .01
        name = 'crowd_obstacle_vary_1'
        ages = np.arange(dt, VARY_DURATION - dt, dt)
        ys = np.array([positions(VARY_DURATION + age)[name][1] for age in ages])
        speeds = -np.diff(ys) / dt
        self.assertTrue(np.all(speeds > 0.09))           # always moving toward -y
        self.assertAlmostEqual(speeds.max(), VARY_MEAN_SPEED + VARY_SWING, delta=.005)
        self.assertAlmostEqual(speeds.min(), VARY_MEAN_SPEED - VARY_SWING, delta=.005)
        slowest = ys[np.argmin(speeds)]
        self.assertAlmostEqual(slowest, 0., delta=.05)    # slowest where it crosses the route
        accel = np.abs(np.diff(speeds)) / dt
        self.assertLess(accel.max(), .05)                 # smooth: no jumps in speed
        self.assertEqual(positions(VARY_DURATION + 1.)[name][0], LANE_CENTERS_X[7])
        self.assertNotIn('crowd_obstacle_vary_0', positions(VARY_DURATION + .001))

    def test_world_has_collision_geometry_and_matching_initial_population(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'arena.sdf'
            write_world(path)
            world = ET.parse(path).getroot().find('world')
        models = {m.attrib['name']: m for m in world.findall('model')
                  if m.attrib['name'].startswith('crowd_obstacle_')}
        self.assertEqual(set(models), set(positions(0.)))
        for model in models.values():
            self.assertIsNotNone(model.find('link/collision'))
            self.assertIsNone(model.find('link/sensor/contact'))

    def test_contacts_stay_on_persistent_robot(self):
        from simulation.mixed_motion import add_robot_contacts
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'robot.sdf'
            path.write_text('<sdf><model name="burger"><link name="body">'
                            '<collision name="base_collision"/></link></model></sdf>')
            add_robot_contacts(path)
            contact = ET.parse(path).find('model/link/sensor/contact')
        self.assertEqual(contact.findtext('collision'), 'base_collision')
        self.assertEqual(contact.findtext('topic'), '/scenario/landmark_contacts')
