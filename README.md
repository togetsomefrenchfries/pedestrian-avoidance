# Layered dynamic-obstacle avoidance for a TurtleBot3 (ROS 2 Jazzy, Nav2, Gazebo)

A TurtleBot3 Burger drives a straight 15 m route at up to 0.22 m/s. Eight lanes of
moving obstacles cross the route:
- two conveyor belts, each releasing a person every 6 s;
- two harmonic sweeps;
- two arcs bent in opposite directions;
- a stop-and-go walker;
- a walker whose speed changes smoothly from fast to slow to fast.

Eleven or twelve obstacles are in the room at a time, moving at up to 0.43 m/s,
almost twice the robot's top speed. The robot senses
them only with its 2D LiDAR. Gazebo ground truth is used offline, for scoring only.

For every module's algorithm, all parameters, and the full results, see
**[README_DETAILED.md](README_DETAILED.md)**.

## Current algorithm: the Layered controller

| Layer | What it does | Code |
| --- | --- | --- |
| 1. Prediction | Clusters each LiDAR scan and fits a 0.19 m circle to every cluster. Each obstacle is tracked by a three-mode IMM Kalman filter (stationary / uniform / maneuver). Obstacles that look like they are changing their motion get a faster-growing forecast uncertainty. A CTRV extended Kalman filter (state x, y, speed, heading, turn rate) can replace it with `--tracker ekf`. | `dynamic_avoidance/tracking.py`, `imm.py`, `ctrv_ekf.py` |
| 2. Local planner | Nav2 DWB with a custom critic. The reference path is only a soft cost, and slow reversing (−0.10 m/s) is allowed at a cost. Every candidate trajectory is compared with the time-matched obstacle forecasts: a soft 0.30 m clearance cost grows with uncertainty. For the first second there is also a hard worst-case check against any obstacle motion with acceleration ≤ 0.4 m/s². | `nav2/controller.yaml` (`Layered`), `nav2/crowd_dwb/` |
| 3. Safety supervisor | Sits between Nav2 and the wheels. If the planner's command, stopping included, is forecast to touch an obstacle within 1.5 s, it takes over with the best of brake / full forward / full reverse, straight or turning. | `dynamic_avoidance/supervisor.py` |

The baseline, `predictive`, is the earlier design. It uses one constant-velocity
Kalman filter per obstacle, follows the path closely, never reverses, and has no
supervisor.

## Pipeline

```text
Gazebo (LiDAR 5 Hz, IMU, wheel odometry, 8 obstacle lanes)
  → localization: /odom from wheel | wheel + IMU heading | wheel/IMU EKF
  → layer 1, tracker (trial.py): scan → clusters → circle fit → IMM (or CTRV EKF) tracks → /crowd/tracks
  → layer 2, Nav2 DWB + predictive critic, 10 Hz → /cmd_vel_nav
  → layer 3, safety supervisor, 20 Hz → /cmd_vel → robot
offline: Gazebo truth → collision referee, metrics.json, mixed_report.json, replay.html
```

## Quick start

Use Bash on Ubuntu 24.04 (native or WSL 2) with ROS 2 Jazzy installed in
`/opt/ros/jazzy`. The simulation also needs Gazebo Harmonic, `turtlebot3_gazebo`,
`ros_gz`, Nav2 with DWB, colcon, NumPy, SciPy, PyYAML and Matplotlib.

Clone the repository and check the dependencies. If the check lists missing
packages, install them and repeat the check.

```bash
git clone https://github.com/togetsomefrenchfries/pedestrian-avoidance.git
cd pedestrian-avoidance
bash project.sh check
```

Run the Layered controller in Gazebo. The launcher sources ROS, builds the C++
plugin and starts navigation at 6 seconds of simulation time.

```bash
bash project.sh run --controller layered --start 6 --gui
```

Omit `--gui` to run without a window. To compare against the baseline, replace
`layered` with `predictive` and keep the same start time. Each trial prints its
output folder under `runs/`. Check `metrics.json` for the outcome or follow the
[replay instructions](#visualize-a-run-html-replay) to watch the recorded trial.

| Command | Purpose |
| --- | --- |
| `bash project.sh run --controller layered\|predictive --start S` | One trial. The robot starts at simulation time S (0 < S ≤ 60). The obstacle motion depends only on time, so the same S gives the same encounter for both controllers |
| `… --tracker imm\|ekf` | Layered obstacle filter (default `imm`): the three-mode IMM, or a CTRV extended Kalman filter. Predictive always uses one constant-velocity Kalman filter |
| `… --localization wheel\|imu\|ekf` | Localization interface (default `imu`): wheel odometry, wheel travel along the IMU heading, or a wheel/IMU EKF |
| `… --imu-noise` | Add a small, realistic drift and noise to the IMU heading (MEMS gyro bias 0.005 °/s and noise; see the detailed README) |
| `… --gui` / `… --domain N` | Open the Gazebo window / use ROS domain N (default 87) for parallel runs |
| `bash project.sh report runs/<run> …` | Write `mixed_report.json`: outcome, minimum true gap, reversing time, supervisor takeovers, IMM mode statistics for IMM runs |
| `bash project.sh replay runs/<run>` or `runs` | Self-contained HTML replay of a run, or of every run in a folder plus an index page |
| `bash project.sh test` | Build, then run the Python and C++ unit tests |

## Visualize a run (HTML replay)

`evaluation/replay.py` turns finished runs into self-contained HTML pages that open
in any browser. Viewing them needs no ROS or Gazebo.

```bash
# one run: writes runs/<run>/replay.html
bash project.sh replay runs/layered-imm-imu-start6-XXXXXXXX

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

Paired runs on the eight-lane scenario at start times 4 s and 6 s, `imu`
localization, Layered with the IMM tracker. Gap is the smallest true footprint gap
from Gazebo poses (robot radius 0.105 m, obstacle radius 0.19 m).

| Start | Predictive (baseline) | Layered (IMM) |
| --- | --- | --- |
| 4 s | collision with belt 1 after 9.6 s | goal in 83.4 s, min gap 0.14 m, reversing 2.0 s, 3 supervisor takeovers |
| 6 s | collision with belt 1 after 7.8 s | goal in 97.5 s, min gap 0.14 m, reversing 5.1 s, 7 supervisor takeovers |

Predictive collides at the first belt in both pairs. It stops inside the strip the
belt's people sweep, because every forward trajectory meets the next person's
forecast. It cannot reverse, so it waits there until the person reaches it.
Layered meets the same person at the same time and also stops, but the supervisor
forecasts that stopping ends in contact and reverses about 0.4 m out of the strip.
The robot then crosses behind the person, and goes on to finish the whole course,
staying within 0.14 m of the centreline.

Supplementary runs with the CTRV EKF (`--tracker ekf`) and with IMU heading error
(`--imu-noise`, both trackers) also reach the goal in all six cases. Their run
times (80–100 s) depend mainly on whether the robot gets across the second belt
before the next person; see the detailed README.

Open [`results/replay_index.html`](results/replay_index.html) and
[`results/supplementary/replay_index.html`](results/supplementary/replay_index.html)
in a browser to watch the runs. Details, IMM mode statistics and limitations are in
[README_DETAILED.md](README_DETAILED.md#10-results).
