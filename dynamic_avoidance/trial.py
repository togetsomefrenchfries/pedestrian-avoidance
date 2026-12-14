"""Publish LiDAR tracks, start Nav2 FollowPath, and record trial evidence."""
import argparse
import csv
import json
import math
from pathlib import Path
from tempfile import mkdtemp
from time import monotonic

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from crowd_dwb.msg import Track as TrackMsg, TrackArray, TrajectoryCheck
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as RoutePath
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from simulation.scenario import GOAL_X, RESET_TOPIC
from .tracking import MODELS, Tracker, on_arena_wall, segment_scan

CONTROLLERS = {'predictive': 'Predictive', 'layered': 'Layered'}
DEFAULT_TRACKER = {'predictive': 'cv', 'layered': 'imm'}
TIME_LIMIT_S = 170.


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def reference_path(position, stamp, goal_x=GOAL_X):
    """Straight odom-frame path from the current position to (goal_x, 0), 5 cm spacing."""
    path = RoutePath()
    path.header.frame_id = 'odom'
    path.header.stamp = stamp
    dx, dy = goal_x - position[0], -position[1]
    steps = max(1, math.ceil(math.hypot(dx, dy) / 0.05))
    half_yaw = 0.5 * math.atan2(dy, dx)
    for fraction in np.linspace(0., 1., steps + 1):
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x = float(position[0] + fraction * dx)
        pose.pose.position.y = float(position[1] + fraction * dy)
        pose.pose.orientation.z = math.sin(half_yaw)
        pose.pose.orientation.w = math.cos(half_yaw)
        path.poses.append(pose)
    return path


class Trial(Node):
    def __init__(self, mode, output, start_at, tracker=None):
        super().__init__('crowd_trial', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.mode, self.route = mode, 'straight'
        self.output = output
        self.goal_x = GOAL_X
        self.start_at = start_at
        self.time_limit = TIME_LIMIT_S
        # Layered: IMM or CTRV EKF tracks on circle-fit centres (layer 1).
        # Predictive: one constant-velocity Kalman filter on the cluster mean.
        # In all, a track once confirmed as moving stays in the critic while
        # it pauses.
        self.tracker = Tracker(model=tracker or DEFAULT_TRACKER[mode])
        self.retain_stopped = True
        self.supervisor = ''
        self.buffer = Buffer(cache_time=Duration(seconds=4), node=self)
        self.listener = TransformListener(self.buffer, self)
        self.odom = self.pending_scan = self.command = self.last_clock = None
        self.goal_handle = self.started = self.last_position = self.last_row = None
        self.outcome = None
        self.distance = 0.
        self.raw = np.empty((0, 2))
        self.follow_path = ActionClient(self, FollowPath, '/follow_path')
        self.tracks = self.create_publisher(TrackArray, '/crowd/tracks', 5)
        self.route_pub = self.create_publisher(RoutePath, '/crowd/reference_path', 2)
        for type_, topic, callback, qos in [
            (LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data),
            (Odometry, '/odom', self.receive_odom, qos_profile_sensor_data),
            (TwistStamped, '/cmd_vel', self.receive_command, 10),
            (TrajectoryCheck, '/crowd/dynamics', self.receive_dynamics, 5),
            (Clock, '/clock', self.receive_clock, qos_profile_sensor_data),
            (String, RESET_TOPIC, self.receive_collision, 10),
            (String, '/crowd/supervisor', self.receive_supervisor, 10),
        ]:
            self.create_subscription(type_, topic, callback, qos)

        self.file = (output / 'trial.csv').open('w', newline='', buffering=1)
        self.track_file = (output / 'tracks.csv').open('w', newline='', buffering=1)
        self.dynamics_file = (output / 'dynamics.csv').open('w', newline='', buffering=1)
        self.dynamics_csv = csv.writer(self.dynamics_file)
        self.dynamics_csv.writerow(['sim_s', 'command_speed_mps', 'command_turn_radps',
                                    'nearest_forward_track_id', 'nearest_forward_track_distance_m',
                                    'inline_time_s', 'inline_lateral_distance_m',
                                    'minimum_footprint_gap_m', 'minimum_gap_time_s',
                                    'collision_rejected_candidates'])
        self.csv = csv.writer(self.file)
        self.track_csv = csv.writer(self.track_file)
        self.csv.writerow(['mode', 'route', 'sim_s', 'elapsed_s', 'odom_x_m', 'odom_y_m',
                           'odom_yaw_rad', 'odom_speed_mps', 'odom_turn_radps',
                           'command_speed_mps', 'command_turn_radps',
                           'nearest_lidar_return_m_from_base', 'odom_distance_m',
                           'moving_tracks', 'visible_moving_tracks', 'occluded_moving_tracks',
                           'state', 'scan_age_s', 'goal_distance_m', 'supervisor'])
        self.track_csv.writerow(['scan_s', 'track_id', 'moving', 'lead_s', 'x_m', 'y_m',
                                 'vx_mps', 'vy_mps', 'variance_x_m2', 'covariance_xy_m2',
                                 'variance_y_m2', 'last_seen_s', 'observed_in_scan',
                                 'variance_vx_m2', 'covariance_vxvy_m2', 'variance_vy_m2',
                                 'process_noise', 'p_stationary', 'p_uniform', 'p_maneuver',
                                 'turn_rate_radps'])
        self.create_timer(0.1, self.tick)

    def receive_scan(self, message):
        self.pending_scan = message

    def receive_odom(self, message):
        self.odom = message

    def receive_command(self, message):
        self.command = message.twist

    def receive_dynamics(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds * 1e-9
        self.dynamics_csv.writerow([
            stamp, message.command_speed_mps, message.command_turn_radps,
            message.nearest_forward_track_id or '', message.nearest_forward_track_distance_m,
            message.inline_time_s, message.inline_lateral_distance_m,
            message.minimum_footprint_gap_m, message.minimum_gap_time_s,
            message.collision_rejected_candidates,
        ])

    def receive_clock(self, message):
        stamp = Time.from_msg(message.clock).nanoseconds
        if self.last_clock is not None and stamp < self.last_clock - 500_000_000:
            self.finish('environment_reset')
        self.last_clock = stamp

    def receive_supervisor(self, message):
        self.supervisor = message.data

    def receive_collision(self, message):
        self.finish('collision', message.data)

    def finish(self, outcome, detail=''):
        if self.outcome is not None:
            return
        self.outcome = outcome
        if self.last_row is not None:
            row = self.last_row.copy()
            row[16] = outcome
            self.csv.writerow(row)
        elapsed = 0. if self.started is None else self.get_clock().now().nanoseconds * 1e-9 - self.started
        (self.output / 'result.json').write_text(json.dumps({
            'outcome': outcome,
            'detail': detail,
            'start_sim_s': self.started,
            'elapsed_s': elapsed,
            'odom_distance_m': self.distance,
            'goal_distance_m': math.hypot(self.goal_x - self.last_row[4], self.last_row[5])
            if self.last_row is not None else None,
        }, indent=2) + '\n', encoding='utf-8')
        self.get_logger().info(f'{outcome} at {elapsed:.1f} sim s, odom path {self.distance:.2f} m {detail}')
        if self.goal_handle is not None and outcome != 'goal':
            self.goal_handle.cancel_goal_async()

    def process_scan(self):
        scan = self.pending_scan
        if scan is None:
            return
        stamp = Time.from_msg(scan.header.stamp)
        try:
            transform = self.buffer.lookup_transform('odom', scan.header.frame_id, stamp).transform
        except TransformException:
            return
        self.pending_scan = None
        groups = segment_scan(scan.ranges, scan.angle_min, scan.angle_increment,
                              scan.range_min, scan.range_max,
                              np.array([transform.translation.x, transform.translation.y]),
                              yaw(transform.rotation))
        # Clusters lying along one known inner wall are not tracked. The raw
        # scan still reaches the costmap.
        observations = [group for group in groups if not on_arena_wall(group)]
        sensor = np.array([transform.translation.x, transform.translation.y])
        if self.tracker.update(observations, stamp.nanoseconds * 1e-9, sensor) is None:
            return
        self.raw = np.concatenate(groups) if groups else np.empty((0, 2))
        batch = TrackArray()
        batch.header.stamp = scan.header.stamp
        batch.header.frame_id = 'odom'
        for track in self.tracker.tracks:
            if track.hits < 3:
                continue
            modes = getattr(track, 'mode_probability', (math.nan,) * 3)
            for lead in (0., 0.5, 1., 1.5, 2., 3., 4.):
                state, cov = track.forecast(lead)
                self.track_csv.writerow([self.tracker.stamp, track.identifier, int(track.moving),
                                         lead, *state, cov[0, 0], cov[0, 1], cov[1, 1],
                                         track.last_seen, int(track.last_seen == self.tracker.stamp),
                                         cov[2, 2], cov[2, 3], cov[3, 3],
                                         track.process_noise, *modes,
                                         getattr(track, 'turn_rate', math.nan)])
            if track.include_in_prediction(self.retain_stopped):
                item = TrackMsg()
                item.id = track.identifier
                item.x, item.y, item.vx, item.vy = map(float, track.state)
                item.radius = float(track.radius)
                item.seconds_since_seen = self.tracker.stamp - track.last_seen
                item.covariance = track.covariance.ravel().tolist()
                item.process_noise = float(track.process_noise)
                if hasattr(track, 'mode_probability'):
                    item.mode_probability = [float(p) for p in track.mode_probability]
                batch.tracks.append(item)
        self.tracks.publish(batch)

    def goal_response(self, future):
        handle = future.result()
        if self.outcome is not None:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.finish('nav2_goal_rejected')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.goal_result)

    def goal_result(self, future):
        result = future.result()
        self.goal_handle = None
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.finish('goal')
        else:
            self.finish('nav2_incomplete', f'code {result.result.error_code}: {result.result.error_msg}')

    def tick(self):
        if self.outcome is not None:
            return
        self.process_scan()
        if self.odom is None or self.tracker.stamp is None:
            return
        stamp = self.get_clock().now()
        now = stamp.nanoseconds * 1e-9
        scan_age = now - self.tracker.stamp
        pose = self.odom.pose.pose
        position = np.array([pose.position.x, pose.position.y])
        if self.started is None:
            if now + 1e-6 < self.start_at:
                return
            if now > self.start_at + 0.15:
                self.finish('missed_start', f'Nav2 and sensor data unavailable at {self.start_at:.1f} s')
                return
            if not (0. <= scan_age <= 0.35 and len(self.raw) and self.follow_path.server_is_ready()):
                return
            self.started = now
            path = reference_path(position, stamp.to_msg(), self.goal_x)
            self.route_pub.publish(path)
            controller = CONTROLLERS[self.mode]
            progress = 'patient_progress_checker' if self.mode == 'layered' else 'progress_checker'
            goal = FollowPath.Goal(path=path, controller_id=controller,
                                   goal_checker_id='goal_checker', progress_checker_id=progress)
            self.follow_path.send_goal_async(goal).add_done_callback(self.goal_response)
            self.get_logger().info(f'Following {self.route} path with Nav2 {controller}')

        self.distance += (np.linalg.norm(position - self.last_position)
                          if self.last_position is not None else 0.)
        self.last_position = position
        command = self.command
        v, w = (command.linear.x, command.angular.z) if command is not None else (0., 0.)
        nearest = (np.min(np.linalg.norm(self.raw - position, axis=1))
                   if len(self.raw) and 0. <= scan_age <= 0.35 else math.nan)
        tracks = [track for track in self.tracker.tracks if track.moving]
        visible = sum(track.last_seen == self.tracker.stamp for track in tracks)
        velocity = self.odom.twist.twist
        elapsed = now - self.started
        self.last_row = [self.mode, self.route, now, elapsed, *position, yaw(pose.orientation),
                         velocity.linear.x, velocity.angular.z, v, w, nearest, self.distance,
                         len(tracks), visible, len(tracks) - visible,
                         'waiting' if abs(v) < 0.01 and abs(w) < 0.05 else 'running',
                         scan_age, math.hypot(self.goal_x - position[0], position[1]),
                         self.supervisor]
        self.csv.writerow(self.last_row)
        if elapsed >= self.time_limit:
            self.finish('timeout')


def main():
    parser = argparse.ArgumentParser(description='Track LiDAR obstacles, send the straight path to Nav2 '
                                                 'and log the trial. Normally started by evaluation.run.')
    parser.add_argument('--mode', choices=CONTROLLERS, default='layered')
    parser.add_argument('--start-at', type=float, default=6.,
                        help='Simulation time at which the robot starts, in (0, 60] s.')
    parser.add_argument('--output', type=Path, help='Output folder under runs/.')
    parser.add_argument('--tracker', choices=MODELS,
                        help='Obstacle filter: cv, imm or ekf (CTRV). Default: imm for layered, cv for predictive.')
    args = parser.parse_args()
    if not 0 < args.start_at <= 60:
        parser.error('--start-at must be in (0, 60] s')
    runs = Path(__file__).resolve().parents[1] / 'runs'
    runs.mkdir(exist_ok=True)
    if args.output is None:
        output = Path(mkdtemp(prefix=f'trial-{args.mode}-', dir=runs))
    else:
        output = args.output.resolve()
        if not output.is_relative_to(runs) or output == runs:
            parser.error('--output must be a subdirectory of the project runs folder')
        output.mkdir(parents=True, exist_ok=False)
    (output / 'settings.txt').write_text(
        f'mode={args.mode}\ntracker={args.tracker or DEFAULT_TRACKER[args.mode]}\nroute=straight\nclustering=adaptive\nfilter_walls=True\n'
        f'start_at={args.start_at}\nretain_stopped=True\n', encoding='utf-8')
    print(f'Planner output: {output}', flush=True)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    trial = Trial(args.mode, output, args.start_at, args.tracker)
    deadline = monotonic() + 35. + 5. * args.start_at
    try:
        while rclpy.ok() and trial.outcome is None:
            rclpy.spin_once(trial, timeout_sec=0.25)
            if trial.started is None and monotonic() > deadline:
                trial.finish('startup_timeout', 'Check /scan, /odom, TF, and Nav2 follow_path.')
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok():
            trial.finish('interrupted')
    finally:
        grace = monotonic() + 0.5
        while rclpy.ok() and trial.goal_handle is not None and monotonic() < grace:
            rclpy.spin_once(trial, timeout_sec=0.05)
        trial.file.close()
        trial.dynamics_file.close()
        trial.track_file.close()
        trial.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if trial.outcome == 'goal' else 1


if __name__ == '__main__':
    raise SystemExit(main())
