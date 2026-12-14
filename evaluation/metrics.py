"""Offline run metrics: outcome, motion, and localization error against Gazebo poses.

Gazebo poses (truth.csv) are read here only, after the run, never by navigation.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from simulation.scenario import GOAL_X


def motion_metrics(path):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        return {}
    final = rows[-1]
    elapsed = [float(row['elapsed_s']) for row in rows]
    stopped = sum(end - start for start, end, row in zip(elapsed, elapsed[1:], rows)
                  if row['state'] in ('running', 'waiting') and abs(float(row['odom_speed_mps'])) < 0.02)
    distances = [float(row['nearest_lidar_return_m_from_base']) for row in rows]
    nearest = min((distance for distance in distances if math.isfinite(distance)), default=math.nan)
    return dict(mode=final['mode'], state=final['state'], last_sample_s=elapsed[-1],
                low_speed_s=round(stopped, 6), sampled_distance_m=float(final['odom_distance_m']),
                min_lidar_m=nearest if math.isfinite(nearest) else None,
                peak_moving_tracks=max(int(row['moving_tracks']) for row in rows))


def alignment(folder):
    """Planner pose samples and the Gazebo pose interpolated at the same times."""
    with (folder / 'trial/trial.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    truth = np.loadtxt(folder / 'truth.csv', delimiter=',', skiprows=1, ndmin=2)
    if len(truth) < 2 or not rows:
        raise ValueError('Missing Gazebo pose samples or planner data')
    # Final event rows can repeat the last logged odometry sample.
    ticks = np.array([[float(row[k]) for k in ('sim_s', 'elapsed_s', 'odom_x_m',
                                               'odom_y_m', 'odom_yaw_rad')] for row in rows])
    ticks = ticks[np.r_[True, np.diff(ticks[:, 0]) > 0]]
    ticks = ticks[(ticks[:, 0] >= truth[0, 0]) & (ticks[:, 0] <= truth[-1, 0])]
    if not len(ticks):
        raise ValueError('No overlapping truth and planner samples')
    truth[:, 3] = np.unwrap(truth[:, 3])
    actual = np.column_stack([np.interp(ticks[:, 0], truth[:, 0], col) for col in truth[:, 1:].T])
    errors = np.linalg.norm(ticks[:, 2:4] - actual[:, :2], axis=1)
    angles = np.rad2deg(np.abs(np.angle(np.exp(1j * (ticks[:, 4] - actual[:, 2])))))
    return ticks, actual, errors, angles


def summarize(folder):
    result = json.loads((folder / 'trial/result.json').read_text())
    summary = {**result, 'bag_saved': (folder / 'bag/metadata.yaml').is_file(),
               'motion': motion_metrics(folder / 'trial/trial.csv')}
    if summary['motion']:
        ticks, actual, err, angles = alignment(folder)
        summary.update(last_matched_sim_s=ticks[-1, 0],
                       position_rmse_m=np.sqrt(np.mean(err**2)),
                       max_position_error_m=err.max(),
                       mean_abs_yaw_error_deg=angles.mean(),
                       last_true_xy_m=actual[-1, :2].tolist(),
                       true_goal_distance_m=np.hypot(GOAL_X - actual[-1, 0], actual[-1, 1]))
    (folder / 'metrics.json').write_text(json.dumps(summary, indent=2))
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='+')
    for directory in parser.parse_args().folders:
        print(directory, json.dumps(summarize(directory), indent=2))
