# Layered dynamic-obstacle avoidance for a TurtleBot3 (ROS 2 Jazzy, Nav2, Gazebo)

A TurtleBot3 Burger drives a straight 15 m route at up to 0.22 m/s. Six lanes of
moving obstacles cross the route: two conveyor belts, two harmonic sweeps, an arc
and a stop-and-go walker. The obstacles move at up to 0.42 m/s. The robot senses
them only with its 2D LiDAR. Gazebo ground truth is used offline, for scoring only.

For every module's algorithm, all parameters, and the full results, see
**[README_DETAILED.md](README_DETAILED.md)**.

## Current algorithm: the Layered controller

| Layer | What it does | Code |
| --- | --- | --- |
| 1. Prediction | Clusters each LiDAR scan and fits a 0.19 m circle to every cluster. Each obstacle is tracked by a three-mode IMM Kalman filter (stationary / uniform / maneuver). Obstacles that look like they are changing their motion get a faster-growing forecast uncertainty. | `dynamic_avoidance/tracking.py`, `imm.py` |
| 2. Local planner | Nav2 DWB with a custom critic. The reference path is only a soft cost, and slow reversing (−0.10 m/s) is allowed at a cost. Every candidate trajectory is compared with the time-matched obstacle forecasts: a soft 0.30 m clearance cost grows with uncertainty. For the first second there is also a hard worst-case check against any obstacle motion with acceleration ≤ 0.4 m/s². | `nav2/controller.yaml` (`Layered`), `nav2/crowd_dwb/` |
| 3. Safety supervisor | Sits between Nav2 and the wheels. If the planner's command, stopping included, is forecast to touch an obstacle within 1.5 s, it takes over with the best of brake / full forward / full reverse, straight or turning. | `dynamic_avoidance/supervisor.py` |

The baseline, `predictive`, is the earlier design. It uses one constant-velocity
Kalman filter per obstacle, follows the path closely, never reverses, and has no
supervisor.

## Pipeline

```text
Gazebo (LiDAR 5 Hz, IMU, wheel odometry, 6 obstacle lanes)
  → localization: /odom from wheel | wheel + IMU heading | wheel/IMU EKF
  → layer 1, tracker (trial.py): scan → clusters → circle fit → IMM tracks → /crowd/tracks
  → layer 2, Nav2 DWB + predictive critic, 10 Hz → /cmd_vel_nav
  → layer 3, safety supervisor, 20 Hz → /cmd_vel → robot
offline: Gazebo truth → collision referee, metrics.json, mixed_report.json, replay.html
```

## Quick start

Requirements: Ubuntu 24.04, ROS 2 Jazzy in `/opt/ros/jazzy`, Gazebo Harmonic,
`turtlebot3_gazebo`, `ros_gz`, Nav2 (controller server, DWB, lifecycle manager),
colcon, NumPy, SciPy, PyYAML. `bash project.sh check` lists anything missing. It
never installs packages itself.

```bash
git clone -b final https://github.com/togetsomefrenchfries/ros2-pedestrian-avoidance.git
cd ros2-pedestrian-avoidance
bash project.sh check
bash project.sh test
bash project.sh run --controller layered --start 6 --gui
```

The first command that needs it builds the C++ critic inside `nav2/`. Each run
writes a new folder under `runs/`.

| Command | Purpose |
| --- | --- |
| `bash project.sh run --controller layered\|predictive --start S` | One trial. The robot starts at simulation time S (0 < S ≤ 60). The obstacle motion depends only on time, so the same S gives the same encounter for both controllers |
| `… --localization wheel\|imu\|ekf` | Localization interface (default `imu`): wheel odometry, wheel travel along the IMU heading, or a wheel/IMU EKF |
| `… --gui` / `… --domain N` | Open the Gazebo window / use ROS domain N (default 87) for parallel runs |
| `bash project.sh report runs/<run> …` | Write `mixed_report.json`: outcome, minimum true gap, reversing time, supervisor takeovers, IMM mode statistics |
| `bash project.sh replay runs/<run>` or `runs` | Self-contained HTML replay of a run, or of every run in a folder plus an index page |
| `bash project.sh test` | Build, then run the Python and C++ unit tests |

## Visualize a run (HTML replay)

`evaluation/replay.py` turns finished runs into self-contained HTML pages that open
in any browser. Viewing them needs no ROS or Gazebo.

```bash
# one run: writes runs/<run>/replay.html
bash project.sh replay runs/layered-imu-start6-XXXXXXXX

# every finished run in a folder: one replay.html per run, plus runs/replay_index.html
bash project.sh replay runs

# smaller and faster page, without the raw LiDAR layer
bash project.sh replay runs --no-scan
```

The same command without the launcher is
`python3 -m evaluation.replay <run or folder>`, after
`source /opt/ros/jazzy/setup.bash && source nav2/install/local_setup.bash`. Without
ROS sourced, the page is still written, but without the LiDAR returns from the
bag. Runs without `metrics.json` (unfinished runs) are skipped.

Open a page directly. Under WSL, use the Windows browser:

```bash
explorer.exe "$(wslpath -w runs/replay_index.html)"
```

The page shows:
- the Gazebo robot pose (solid) and the odometry pose the planner used (dashed);
- the true obstacles;
- LiDAR tracks with 2σ ellipses and their 1 s and 2 s forecasts;
- raw LiDAR returns;
- the reference path;
- a timeline of true clearance and speed. Click or drag the timeline to seek.

Controls:
- space plays or pauses;
- ←/→ moves 1 s, and Shift+←/→ moves one 0.1 s frame;
- scroll to zoom, drag to pan;
- **Jump to closest approach** moves to the smallest true clearance;
- add `#t=38.5` (seconds after the robot starts) or `#closest` to the page URL to
  open at that moment.

The replays of the final runs are already in
[`results/replay_index.html`](results/replay_index.html).

## Results

Paired runs at start times 4 s and 6 s, `imu` localization. Gap is the smallest true
footprint gap from Gazebo poses (robot radius 0.105 m, obstacle radius 0.19 m).

| Start | Predictive (baseline) | Layered | Layered reversing | Supervisor takeovers |
| --- | --- | --- | --- | --- |
| 4 s | collision with harmonic lane 2 after 40.0 s | goal in 80.7 s, min gap 0.18 m | 1.8 s | 1 |
| 6 s | collision with harmonic lane 2 after 38.2 s | goal in 78.7 s, min gap 0.19 m | 1.7 s | 1 |

In both pairs the baseline drives into the second harmonic sweep at x ≈ 7.6 m.
Layered reaches the same spot, where even stopping is forecast to be hit. The
supervisor reverses it for about 1.7 s, it waits for the sweep to pass, and it then
crosses behind it. Open
[`results/replay_index.html`](results/replay_index.html) in a browser to watch the
four runs.

Details, per-run IMM statistics and limitations are in
[README_DETAILED.md](README_DETAILED.md#10-results).
