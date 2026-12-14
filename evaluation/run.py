"""Run one mixed8 trial: Gazebo, Nav2, the tracker/planner and the recorders.

    python3 -m evaluation.run --controller layered --start 6 [--tracker imm|ekf] [--localization imu] [--imu-noise] [--gui]

Each run gets a fresh folder under runs/ with the world, the effective
controller YAML, logs, a ROS bag, the planner CSVs, Gazebo truth for offline
scoring, and metrics.json.
"""
import argparse
from contextlib import contextmanager
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import mkdtemp

import yaml

from evaluation.metrics import summarize
from simulation.environment_process import signal_group, stop_group
from simulation.world import write_world

ROOT = Path(__file__).resolve().parents[1]
CONTROLLERS = {'predictive': 'Predictive', 'layered': 'Layered'}
BAG_TOPICS = ('/clock', '/scan', '/tf', '/tf_static', '/odom', '/imu', '/crowd/tracks',
              '/crowd/reference_path', '/crowd/dynamics', '/cmd_vel', '/scenario/trial_collision')


@contextmanager
def background(command, env, log_file):
    with log_file.open('w', encoding='utf-8') as log:
        process = subprocess.Popen(command, cwd=ROOT, env=env, start_new_session=True,
                                   stdout=log, stderr=subprocess.STDOUT)
        try:
            yield process
        finally:
            if process.poll() is None:
                signal_group(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8.)
                except subprocess.TimeoutExpired:
                    pass
            stop_group(process.pid)
            process.wait()


def configure_controller(target):
    """Copy nav2/controller.yaml with the route settings shared by both controllers.

    GoalAlign keeps the robot facing a point 0.32 m ahead on the path; the
    shorter prune distances keep DWB's local goal within 0.85 m.
    """
    config = yaml.safe_load((ROOT / 'nav2/controller.yaml').read_text())
    parameters = config['controller_server']['ros__parameters']
    for name in CONTROLLERS.values():
        controller = parameters[name]
        controller['prune_distance'] = .65
        controller['shorten_transformed_plan'] = True
        controller['forward_prune_distance'] = .85
        controller['critics'].insert(-1, 'GoalAlign')
        controller['GoalAlign.scale'] = 36.0
        controller['GoalAlign.forward_point_distance'] = 0.32
    target.write_text(yaml.safe_dump(config, sort_keys=False))


def write_robot_model(target):
    """The stock Burger model with a contact sensor on every collision link."""
    from ament_index_python.packages import get_package_share_directory
    from simulation.mixed_motion import add_robot_contacts

    stock = (Path(get_package_share_directory('turtlebot3_gazebo'))
             / 'models' / 'turtlebot3_burger' / 'model.sdf')
    target.write_text(stock.read_text())
    add_robot_contacts(target)
    return target


def record_truth(stream):
    """Gazebo robot pose for offline scoring. Nothing here is published to ROS."""
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    writer = csv.writer(stream)
    writer.writerow(['sim_s', 'x_m', 'y_m', 'yaw_rad'])
    last = -1.

    def sample(msg):
        nonlocal last
        stamp = msg.header.stamp
        t = stamp.sec + 1e-9 * stamp.nsec
        if t < last + .04:
            return
        for pose in msg.pose:
            if pose.name in ('burger', 'turtlebot3_burger'):
                q = pose.orientation
                yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
                writer.writerow([t, pose.position.x, pose.position.y, yaw])
                last = t
                break

    node = Node()
    if not node.subscribe(Pose_V, '/world/crowd/dynamic_pose/info', sample):
        raise RuntimeError('Gazebo pose subscription failed')
    return node


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--controller', choices=CONTROLLERS, default='layered',
                        help='layered: IMM or EKF tracks, path-soft DWB and the safety supervisor. '
                             'predictive: single-model Kalman tracks and the predictive DWB critic.')
    parser.add_argument('--start', type=float, default=6.,
                        help='Simulation time at which the robot starts, in (0, 60] s.')
    parser.add_argument('--localization', choices=('wheel', 'imu', 'ekf'), default='imu',
                        help='wheel: DiffDrive odometry. imu: wheel travel along the IMU heading. '
                             'ekf: wheel increments and IMU yaw fused in an EKF.')
    parser.add_argument('--tracker', choices=('imm', 'ekf'), default='imm',
                        help='Layered obstacle filter. imm: three-mode IMM (default). '
                             'ekf: CTRV extended Kalman filter. Predictive always uses one CV Kalman filter.')
    parser.add_argument('--imu-noise', action='store_true',
                        help='Add a small realistic drift and noise to the IMU heading '
                             '(dynamic_avoidance.imu_error). Needs --localization imu or ekf.')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--domain', type=int, default=87, help='ROS domain for this run.')
    args = parser.parse_args()
    if not 0 < args.start <= 60:
        parser.error('--start must be in (0, 60] s')
    if args.imu_noise and args.localization == 'wheel':
        parser.error('--imu-noise needs --localization imu or ekf')
    runs = ROOT / 'runs'
    runs.mkdir(exist_ok=True)
    layered = args.controller == 'layered'
    tracker = args.tracker if layered else 'cv'
    name = f'{args.controller}-{tracker}' if layered else args.controller
    localization = args.localization + ('noise' if args.imu_noise else '')
    folder = Path(mkdtemp(prefix=f'{name}-{localization}-start{args.start:g}-', dir=runs))
    print(folder, flush=True)
    settings = {**vars(args), 'tracker': tracker, 'scenario': 'mixed8'}
    (folder / 'settings.json').write_text(json.dumps(settings, indent=2))
    os.environ['GZ_PARTITION'] = 'run_' + folder.name
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain))
    for key in ('ROS_LOG_DIR', 'ROS_HOME', 'GZ_HOMEDIR'):
        (folder / key).mkdir()
        env[key] = str(folder / key)
    if args.gui:
        env.setdefault('LIBGL_ALWAYS_SOFTWARE', '1')
    write_world(folder / 'arena.sdf')
    configure_controller(folder / 'controller.yaml')
    robot = write_robot_model(folder / 'burger.sdf')
    launch = ['ros2', 'launch', str(ROOT / 'simulation/environment.launch.py'),
              f'controller_file:={folder / "controller.yaml"}', f'run_dir:={folder}',
              f'gui:={str(args.gui).lower()}', f'robot_sdf:={robot}',
              f'localization:={args.localization}', f'supervisor:={str(layered).lower()}',
              f'imu_noise:={str(args.imu_noise).lower()}']
    topics = list(BAG_TOPICS)
    if layered:
        topics += ['/cmd_vel_nav', '/crowd/supervisor']
    if args.localization != 'wheel':
        topics.append('/wheel/odom')
    bag = ['ros2', 'bag', 'record', '--use-sim-time', '-s', 'sqlite3',
           '-o', str(folder / 'bag'), '--topics', *topics]
    with (folder / 'truth.csv').open('w', buffering=1) as stream:
        observer = record_truth(stream)
        try:
            with background(bag, env, folder / 'bag.log'), \
                    background(launch, env, folder / 'environment.log'):
                subprocess.run([sys.executable, 'planner.py', '--mode', args.controller,
                                '--start-at', str(args.start), '--output', str(folder / 'trial'),
                                '--tracker', tracker],
                               cwd=ROOT, env=env, timeout=900, check=False)
        finally:
            observer.unsubscribe('/world/crowd/dynamic_pose/info')
    if not (folder / 'trial/result.json').exists():
        raise SystemExit(f'No planner result. Check {folder / "environment.log"}')
    summary = summarize(folder)
    print(json.dumps(summary, indent=2))
    if summary['outcome'] not in ('goal', 'collision', 'timeout', 'nav2_incomplete'):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
