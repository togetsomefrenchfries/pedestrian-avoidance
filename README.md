# Pedestrian avoidance with ROS 2, Nav2 and Gazebo

A TurtleBot3 Burger follows a 15 m straight route through eight lanes of moving
obstacles in Gazebo Harmonic. The **Layered** controller uses 2D LiDAR to track
obstacles, scores candidate trajectories in Nav2 and can override a stop command
if a pedestrian is about to walk into the robot. **Predictive** is the
forward-only baseline.

[Run the simulation](#quick-start) · [Compare controllers](#compare-controllers) ·
[Watch a replay](#watch-a-replay) · [Results](#results) ·
[Algorithms and parameters](README_DETAILED.md)

**To watch without installing ROS**, download or clone the repository and open
`results/replay_index.html` in a browser. Keep the neighbouring run folders
together so the links work. Each individual `replay.html` also works on its own.

## Quick start

### 1. Set up Ubuntu and check dependencies

Use Bash on Ubuntu 24.04, either natively or in WSL 2. Install Git and
[ROS 2 Jazzy for Ubuntu](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
first. The launcher expects `/opt/ros/jazzy/setup.bash`. In WSL, clone into
your Linux home directory and run the commands in the Ubuntu terminal.

```bash
cd ~
git clone https://github.com/togetsomefrenchfries/pedestrian-avoidance.git
cd pedestrian-avoidance
bash project.sh check
```

The check looks for Gazebo Harmonic, the ROS–Gazebo bridge, TurtleBot3 Gazebo
models, Nav2 with DWB, ROS bag tools, colcon, C++ build tools and the system
Python packages NumPy, SciPy, PyYAML and Matplotlib. If it prints a
`sudo apt install` command, review and run it, then repeat the check. The
launcher sources ROS automatically and installs nothing.

### 2. Run a trial

From the repository root, run the default trial without a window.

```bash
bash project.sh run
```

This builds the `crowd_dwb` plugin, starts Gazebo and Nav2, and sends the goal
at **6 seconds of simulation time**. The defaults are Layered control, IMM
obstacle tracking and wheel odometry corrected with IMU heading. No second
terminal or manual goal selection is needed.

For a **live Gazebo window**, run the same trial with `--gui` on a graphical
desktop or in WSLg.

```bash
bash project.sh run --controller layered --start 6 --gui
```

### 3. Check the outcome

The launcher prints a new directory under `runs/` and a JSON summary at the
end. Look for `"outcome": "goal"` in `metrics.json`. The command can also exit
successfully after a collision, a timeout or an incomplete Nav2 action.
Navigation has a limit of 170 simulated seconds.

Generate a report for the default run and an HTML index of completed trials.

```bash
bash project.sh report runs/layered-imm-imu-start6-*
bash project.sh replay runs
```

The wildcard selects **all** matching runs. For one trial, pass its printed
directory instead. Each report is saved as `mixed_report.json` inside the run
folder. Open `runs/replay_index.html` in a browser to inspect the trajectories.

## Compare controllers

This runs the four main experiments in sequence. Both controllers see the same
obstacle schedule at each start time. ROS timing can still change the outcome
and elapsed time between runs.

```bash
for start in 4 6; do
  bash project.sh run --controller predictive --start "$start"
  bash project.sh run --controller layered --tracker imm --start "$start"
done
bash project.sh report runs/predictive-imu-start* runs/layered-imm-imu-start*
bash project.sh replay runs
```

To try a different obstacle tracker or add IMU heading error, run one of the
following examples.

```bash
bash project.sh run --tracker ekf --start 6
bash project.sh run --tracker imm --imu-noise --start 6
bash project.sh run --tracker ekf --imu-noise --start 6
```

| Run option | Default | Effect |
| --- | --- | --- |
| `--controller` | `layered` | Choose `layered` or `predictive`. |
| `--start` | `6` | Set the navigation start time in simulation seconds, greater than 0 and at most 60. |
| `--tracker` | `imm` | Choose `imm` or `ekf` for Layered. Predictive always uses a constant-velocity Kalman filter. |
| `--localization` | `imu` | Estimate the robot pose with wheel odometry (`wheel`), IMU heading (`imu`) or wheel/IMU fusion (`ekf`). |
| `--imu-noise` | Off | Add simulated heading drift and noise. Requires `--localization imu` or `--localization ekf`. |
| `--gui` | Off | Open Gazebo during the trial. |
| `--domain` | `87` | Set a distinct ROS domain ID for each concurrent trial. |

## Watch a replay

The [main results](results/) and [supplementary results](results/supplementary/)
each include a `replay_index.html`. Open the local files in a browser. These
archives contain the rendered pages and summaries. Generating a new replay
requires the full logs from a local trial under `runs/`.

```bash
# Generate one page per completed trial and an index.
bash project.sh replay runs

# Alternatively, omit raw LiDAR returns for smaller pages.
bash project.sh replay runs --no-scan
```

Under WSL, open the generated index in your Windows browser with
`explorer.exe "$(wslpath -w runs/replay_index.html)"`.

The solid robot shows the Gazebo pose and the dashed robot shows the estimated
pose. Compare the true obstacles with the LiDAR tracks, uncertainty ellipses
and forecasts at 1 s and 2 s. Use **Space** to play or pause, **←/→** to step
by 1 s, or **Shift+←/→** to step by 0.1 s. Scroll to zoom, drag to pan, or
click the timeline to seek. **Jump to closest approach** selects the smallest
clearance. Append `#closest` or `#t=38.5` to a replay URL to open at a specific
moment.

## Tests and troubleshooting

```bash
bash project.sh test
bash project.sh run --help
```

The test command builds the plugin, verifies the generated ROS messages and
runs the Python and C++ tests. All commands except `check` build incrementally
under `nav2/`.

- **Missing dependencies** — Run `bash project.sh check`. The launcher uses
  system Python and clears Conda and ROS workspace overrides.
- **No display** — Omit `--gui` and generate an HTML replay after the trial.
- **`nav2_incomplete`** — Check `trial/result.json` and the first error before
  shutdown in `environment.log`. For example, `Gazebo set_pose_vector failed`
  means the obstacle motion process stopped. Rerun the trial before using it
  in a controller comparison.
- **No planner result** — Check `environment.log` in the printed run directory.
  For `missed_start`, Nav2 or the sensors were late. Try a later start such as
  `--start 10` and use the same time for both controllers when comparing them.
- **No runs found** — Check for `truth.csv` and `trial/trial.csv` in the run
  directory. A batch replay also needs `metrics.json` or `trial/result.json`.

## How it works

The `mixed8` world has two conveyor belts, two harmonic sweeps, two mirrored
arcs, a stop-and-go walker and a variable-speed walker. Eleven or twelve
cylinders move at up to 0.43 m/s. The robot's top speed is 0.22 m/s.

| Layer | What it does | Implementation |
| --- | --- | --- |
| 1. Tracking | Clusters LiDAR scans, fits circles and tracks motion with a three-mode interacting multiple model (IMM) filter or a constant-turn-rate EKF. | [Tracker](dynamic_avoidance/tracking.py), [IMM](dynamic_avoidance/imm.py), [EKF](dynamic_avoidance/ctrv_ekf.py) |
| 2. Planning | Nav2 DWB scores paths against obstacle forecasts. It allows reversing at up to 0.10 m/s and checks bounded obstacle acceleration over the first second. | [Controller settings](nav2/controller.yaml), [Predictive critic](nav2/crowd_dwb/src/predictive_critic.cpp) |
| 3. Supervision | Checks the planner command, including a stop, for predicted overlap within 1.5 s. It can brake, drive forward or reverse at up to 0.22 m/s, with or without turning. | [Supervisor](dynamic_avoidance/supervisor.py) |

Predictive follows the path more closely, uses one constant-velocity filter per
track and sends commands directly to the robot. Both controllers use LiDAR for
obstacle detection. The collision referee and offline evaluation use Gazebo
ground truth. The planner receives no ground-truth poses.

See the [data flow diagram](README_DETAILED.md#2-data-flow) and
[output file reference](README_DETAILED.md#9-evaluation-and-outputs).

## Results

These four recorded trials use IMU heading and the same eight-lane scenario.
The minimum gap is the smallest sampled distance between the robot and obstacle
centres minus their scoring radii (0.105 m and 0.19 m).

| Start | Predictive | Layered with IMM | Minimum Layered gap | Layered reversing time | Supervisor takeovers |
| --- | --- | --- | --- | --- | --- |
| 4 s | Collision at belt 1 after 9.6 s | Goal in 83.4 s | 0.144 m | 2.0 s | 3 |
| 6 s | Collision at belt 1 after 7.8 s | Goal in 97.5 s | 0.143 m | 5.1 s | 7 |

In both baseline trials, the robot stopped in the first pedestrian lane and
could not reverse. In the paired Layered trials, the supervisor backed the
robot out of the lane before crossing behind the pedestrian.

Layered also reached the goal in all six supplementary trials with the EKF
tracker, IMU heading error or both. These runs cover only two start times.
See the [full results](README_DETAILED.md#10-results) and
[limitations](README_DETAILED.md#12-known-limitations).
