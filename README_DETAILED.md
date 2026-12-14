# Layered dynamic-obstacle avoidance: detailed description

This document describes the whole system, from the simulated world to the scored
result. It explains each module's algorithm and gives every parameter. For a short
overview and the run commands, see [README.md](README.md).

Contents

1. [Current algorithm in one paragraph](#1-current-algorithm-in-one-paragraph)
2. [Data flow](#2-data-flow)
3. [The mixed6 scenario](#3-the-mixed6-scenario)
4. [Localization: three interfaces](#4-localization-three-interfaces)
5. [Layer 1: LiDAR obstacle tracking](#5-layer-1-lidar-obstacle-tracking)
6. [Layer 2: the local planner (Nav2 DWB and the predictive critic)](#6-layer-2-the-local-planner)
7. [Layer 3: the safety supervisor](#7-layer-3-the-safety-supervisor)
8. [The baseline: Predictive](#8-the-baseline-predictive)
9. [Evaluation and outputs](#9-evaluation-and-outputs)
10. [Results](#10-results)
11. [Code map](#11-code-map)
12. [Known limitations](#12-known-limitations)

---

## 1. Current algorithm in one paragraph

The latest algorithm is the **Layered** controller. A TurtleBot3 Burger drives a
straight 15 m route at up to 0.22 m/s through six lanes of moving obstacles.
**Layer 1** clusters each 2D LiDAR scan. It fits a circle of the pedestrian radius
to every cluster and tracks each obstacle with a three-mode interacting-multiple-model
(IMM) Kalman filter. The three modes are *stationary*, *uniform* (constant velocity)
and *maneuver* (constant velocity with large process noise). The more an obstacle
looks like it is changing its motion, the faster its forecast uncertainty grows.
**Layer 2** is Nav2's DWB local planner with a custom critic. The reference path is
only a soft cost, short reversing is allowed at a cost, and every candidate
trajectory is checked against the time-matched obstacle forecasts. In the first
second, the check is a hard worst-case test against any obstacle motion with
acceleration up to 0.4 m/s². **Layer 3** is a safety supervisor between Nav2 and the
wheels. If the planner's command (including stopping) is forecast to touch an
obstacle within 1.5 s, it overrides the command with the best of brake, full
forward or full reverse, straight or turning. No layer reads Gazebo ground truth;
it is used only offline for scoring.

## 2. Data flow

```mermaid
flowchart LR
  subgraph Gazebo["Gazebo Harmonic (simulation/)"]
    W[mixed6 world] --> M[mixed_motion: obstacle poses at 50 Hz]
    R[Burger: LiDAR 5 Hz, IMU 200 Hz, DiffDrive odometry]
  end
  R -- /scan --> T
  R -- "/odom or /wheel/odom, /imu" --> H[heading_odom: wheel / IMU heading / EKF]
  H -- "/odom, odom→base_footprint TF" --> T
  T["trial.py + tracking.py + imm.py<br/>Layer 1: clusters → tracks"] -- /crowd/tracks --> C
  T -- "/crowd/reference_path, FollowPath goal" --> C
  C["Nav2 controller_server 10 Hz<br/>Layer 2: DWB + PredictiveCritic"] -- /cmd_vel_nav --> S
  T -- /crowd/tracks --> S
  S["supervisor.py 20 Hz<br/>Layer 3"] -- /cmd_vel --> R
  G[mixed_truth: referee] -. obstacle_truth.csv, collision .-> T
```

| Topic | Type | Publisher → subscriber |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo → tracker, costmap |
| `/wheel/odom` | `nav_msgs/Odometry` | Gazebo DiffDrive → `heading_odom` (IMU and EKF modes only) |
| `/odom` + TF `odom→base_footprint` | `nav_msgs/Odometry` | Gazebo DiffDrive (wheel mode) or `heading_odom` → everyone |
| `/imu` | `sensor_msgs/Imu` | Gazebo → `heading_odom` |
| `/crowd/tracks` | `crowd_dwb/TrackArray` | tracker → DWB critic, supervisor |
| `/crowd/reference_path` | `nav_msgs/Path` | tracker node → log only (the path is sent in the FollowPath goal) |
| `/cmd_vel_nav` | `geometry_msgs/TwistStamped` | Nav2 → supervisor (Layered only) |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | supervisor (Layered) or Nav2 (Predictive) → robot |
| `/crowd/dynamics` | `crowd_dwb/TrajectoryCheck` | critic → log, for the chosen command |
| `/crowd/supervisor` | `std_msgs/String` | supervisor → log |
| `/scenario/trial_collision` | `std_msgs/String` | referee or contact monitor → tracker node (ends the trial) |

All planning happens in the `odom` frame. The robot starts at the origin facing +x,
so `odom` coincides with the world frame up to odometry drift.

## 3. The mixed6 scenario

The room is 19 m × 7.6 m. Its inner walls are at x = −1.86 m and 16.86 m, and at
y = ±3.68 m. The robot drives from (0, 0) to (15, 0). The goal tolerance is 0.18 m.
Six lanes cross the route, 2.2 m apart. Each obstacle is a cylinder with radius
0.19 m and height 0.60 m. Six to eight of them are present at a time.

| Lane x (m) | Motion | Speed | Timing and extent |
| --- | --- | --- | --- |
| 1.2 | Conveyor belt, perpendicular to the route | 0.42 m/s constant | y = −3.4 → +3.4 m. A new cylinder spawns every 12 s and lives 16.19 s |
| 3.4 | Conveyor belt, tilted 10° from perpendicular | 0.42 m/s constant | 6.905 m passage, lifetime 16.44 s, births offset by 6 s |
| 5.6 | Simple harmonic, transverse | 0.36 m/s peak | Amplitude 1.8 m, period 31.42 s, phase 0.7 rad |
| 7.8 | Simple harmonic, transverse | 0.42 m/s peak | Amplitude 1.8 m, period 26.93 s, phase 2.2 rad |
| 10.0 | Back and forth along a 45° arc | 0.40 m/s peak | Radius 4.584 m, arc length 3.6 m (same as the harmonic span), period 28.27 s |
| 12.2 | Straight stop-and-go | 0.40 m/s moving | y = −1.8 → +1.8 m. 3 s pauses at y = 0 and at both ends; 30 s cycle |

The arc angle is θ(t) = (π/8)·sin(0.40/1.8·t + 1.1). Its centre is at
x = 10.0 − 4.584 m, so the arc passes through the lane point (10.0, 0). The fastest
obstacle moves at 0.42 m/s, almost twice the robot's top speed.

Implementation (`simulation/mixed_motion.py`): obstacle positions are closed-form
functions of simulation time. A 50 Hz loop sends them to Gazebo with the
`UserCommands` services (`set_pose_vector`, `create`, `remove`). Belt cylinders are
spawned at the entry and removed at the exit, each under a new model name. The
belts are prefilled at t = 0. Because motion depends only on simulation time,
`--seed` is irrelevant and **`--start`** (the time at which the robot starts
driving) selects the encounter. Two runs with the same `--start` meet identical
obstacle motion, which is how controllers are paired.

## 4. Localization: three interfaces

`--localization` selects how `/odom` is produced. Every other module uses `/odom`
and the `odom→base_footprint` transform, so the choice is invisible to them.

| Option | `/odom` source | Algorithm |
| --- | --- | --- |
| `wheel` | Gazebo DiffDrive plugin | Wheel odometry as published: position and heading both come from wheel rotation |
| `imu` (default) | `dynamic_avoidance/heading_odom.py`, mode `imu` | Wheel travel integrated along the IMU heading (`wheel_travel.py`) |
| `ekf` | `dynamic_avoidance/heading_odom.py`, mode `ekf` | Planar EKF fusing wheel increments and IMU yaw (`pose_ekf.py`) |

In the `imu` and `ekf` modes the launch file remaps the Gazebo bridge's `/odom` and
`/tf` to `/wheel/odom` and `/wheel/tf`. `heading_odom` then republishes the
corrected `/odom` and the TF. It pairs each wheel message with an IMU message
within 12 ms (`ApproximateTimeSynchronizer`). It keeps the measured wheel twist so
DWB's dynamic window is unchanged.

**Wheel travel along the IMU heading** (`WheelTravel`). Between consecutive wheel
samples, the travelled distance is the wheel chord projected on the wheel's
midpoint heading:
`ds = Δx·cos(ψ_mid) + Δy·sin(ψ_mid)`, with ψ_mid = ψ₀ + ½·wrap(ψ₁ − ψ₀).
This distance is signed, so reversing works. It is then integrated along the
midpoint IMU heading h_mid: `x += ds·cos(h_mid)`, `y += ds·sin(h_mid)`. The
published heading is the IMU heading. Wheel heading errors therefore no longer
rotate the path.

**Wheel/IMU EKF** (`PoseEKF`). The state is [x, y, θ].
- Prediction uses `ds` and the wheel turn Δθ with a midpoint motion model:
  x += ds·cos(θ + Δθ/2), y += ds·sin(θ + Δθ/2), θ += Δθ. The input noise is
  diag((0.02·ds)² + 0.0005²·dt, (0.25·Δθ)² + (0.01·ds)² + 0.003²·dt).
- Correction: the IMU yaw is a direct measurement of θ (H = [0, 0, 1]). Its
  standard deviation is 0.1° unless the IMU message reports one. The update
  uses the Joseph form.
- The pose covariance is written into the `/odom` message.

In this simulation the Gazebo IMU orientation is nearly perfect, so `imu` and
`ekf` give almost the same pose. The `wheel` option shows what happens without the
IMU. All reported results use `imu`.

## 5. Layer 1: LiDAR obstacle tracking

Code: `dynamic_avoidance/tracking.py` (segmentation, association, the constant-velocity
track used by the baseline) and `dynamic_avoidance/imm.py` (circle fit and IMM,
used by Layered). The ROS node is `dynamic_avoidance/trial.py`. It runs a 10 Hz
timer and processes the newest scan (the Burger LiDAR delivers 360 beams at 5 Hz,
range 0.12–3.5 m, σ = 1 cm).

### 5.1 Scan to clusters

1. **Projection.** Valid beams are transformed into `odom` with the TF at the scan
   time.
2. **Adaptive breakpoint segmentation** (after DATMO's adaptive breakpoint
   detector). Neighbouring returns stay in one cluster if their distance is below
   `clip(min(r₁, r₂)·sin(Δφ)/sin(λ − Δφ) + 0.03, 0.06, 0.15)` m, with λ = 45° and Δφ
   the beam spacing. Clusters at the two ends of a full 360° scan are merged if
   they touch.
3. **Wall filter.** A cluster is dropped if all its points lie within 0.10 m of one
   known inner wall face. The raw scan still reaches the Nav2 costmap.
4. **Measurement gate.** A cluster becomes a measurement only if it has at least 3
   points and its bounding-box diagonal is between 0.05 and 0.74 m.

### 5.2 Cluster to centre: circle fit (Layered)

The LiDAR sees only the near side of a cylinder. The mean of the returns therefore
lies about 0.4 r in front of the true centre. `circle_center` fixes this:
- r = max(0.19 m, half the cluster's extent).
- Start at the centroid moved 0.4 r away from the sensor.
- Run up to 8 Gauss–Newton steps on Σ(|pᵢ − c| − r)².
- Accept the fit only if the centre lies behind the centroid (seen from the sensor)
  and within r of it. Otherwise use the start point.

On the cylinders this reduces the centre error from about 8 cm to 2–4 cm. The
baseline uses the plain centroid and radius max(0.16, extent/2).

### 5.3 Data association

Each scan, every track is first predicted to the scan time. For track i and
measurement z:

```text
ν = z − H x̂ᵢ            S = H Pᵢ Hᵀ + R,  R = (0.04 m)² I
d² = νᵀ S⁻¹ ν           admissible if d² ≤ 9.21  (χ², 2 dof, 99 %)
```

The assignment is a Hungarian problem (`scipy.optimize.linear_sum_assignment`). It
minimises total d² over admissible pairs. Each track also has a private "unmatched"
column, so matching as many pairs as possible comes first. Unmatched measurements
start new tracks.

### 5.4 Track management

- New tracks start with zero velocity and covariance diag(0.02, 0.02, 0.4, 0.4).
- The radius is smoothed: r ← 0.7 r + 0.3 r_meas.
- **Motion label.** After at least 3 hits, the velocity's lower confidence bound
  |v| − 1.2816·σ_v (σ_v measured along the velocity direction, a one-sided 90 %
  bound) must exceed 0.10 m/s. This must hold on 2 consecutive updates whose
  directions agree (cos ≥ 0.75) to label the track *moving*. Four quiet updates
  clear the label.
- **Lifetime without observations.** Tentative tracks last 0.55 s. Tracks labelled
  moving can coast for 2.0 s.
- **Publication.** A track is published on `/crowd/tracks` once it has 3 hits and
  has ever been labelled moving (`retain_stopped`). A walker that pauses therefore
  stays visible to the planner. Never-moving clutter is never published.
- Each published track carries: position, velocity, 4×4 covariance at the scan
  stamp, radius, time since last seen, `process_noise` (the white-acceleration
  density the planner should use to grow its forecast) and, for IMM tracks, the
  three mode probabilities.

### 5.5 Motion models

**Constant velocity (baseline Predictive).** State [x, y, vx, vy]. Over dt:

```text
F = [[I, dt·I], [0, I]]       Q = q·[[dt³/3·I, dt²/2·I], [dt²/2·I, dt·I]],  q = 0.10 m²/s³
```

**IMM with three modes (Layered).** All modes share the state [x, y, vx, vy]:

| Mode | Transition | Process noise | Fits |
| --- | --- | --- | --- |
| stationary | position held, velocity forced to 0 | position 0.02² m²/s · dt, velocity 1e-4 | paused stop-and-go, waiting walkers |
| uniform | constant velocity | q = 0.01 m²/s³ | belts, the middle of harmonic and arc sweeps |
| maneuver | constant velocity | q = 0.30 m²/s³ | starts, stops, turnarounds |

Mode switching follows a continuous-time Markov chain. The rates per second (rows =
from, columns = to) are:

```text
              stationary  uniform  maneuver
stationary        –        0.10      0.30
uniform          0.10       –        0.30
maneuver         0.30      0.30       –
```

For an interval dt, the switch probability is rate·dt, clipped to 0.45, with the
remainder on the diagonal. The initial mode probabilities are [0.4, 0.3, 0.3], and
the measurement noise is R = 0.03² I (the circle-fit centre is more precise than
the centroid).

Each scan runs the standard IMM cycle (Bar-Shalom, Li and Kirubarajan, ch. 11.6):
1. **Mixing.** Predicted mode probabilities are c̄ⱼ = Σᵢ πᵢⱼ μᵢ. The mixing weights
   are μᵢ|ⱼ = πᵢⱼ μᵢ / c̄ⱼ. Each mode starts from the moment-matched mixture of the
   mode estimates.
2. **Mode prediction** with that mode's F and Q.
3. **Mode correction.** Each mode runs its own Kalman update with likelihood
   Λⱼ = N(ν; 0, Sⱼ). The stationary mode's velocity is reset to zero.
4. **Probability update:** μⱼ ∝ c̄ⱼ Λⱼ, floored at 1e-4.
5. **Output.** The published state and covariance are the moment-matched
   combination Σ μⱼ (Pⱼ + (xⱼ − x̄)(xⱼ − x̄)ᵀ). The published process noise is
   Σ μⱼ qⱼ.

The spread term in the combined covariance and the mode-weighted process noise
are what make the planner more cautious around obstacles that may be changing
their motion. Forecasts (`ImmTrack.forecast`) propagate each mode without further
switching and moment-match the result.

## 6. Layer 2: the local planner

Nav2's `controller_server` runs at 10 Hz with the DWB local planner
(`nav2/controller.yaml`, controller `Layered`). The global plan is a straight line
from the start pose to (15, 0) with 5 cm spacing. The tracker node sends it once in
a `FollowPath` goal.

### 6.1 Trajectory sampling

DWB's `LimitedAccelGenerator` samples (v, ω) commands around the current velocity
within the acceleration limits (0.45 m/s², 4.0 rad/s²):
- 9 linear speeds in [−0.10, 0.22] m/s and 17 turn rates within ±1.5 rad/s;
- each sample is simulated for 2.0 s in 0.1 s steps.

Reversing is limited to −0.10 m/s. The supervisor (layer 3) may command faster
reversing in an emergency.

### 6.2 Critics and weights

DWB scores each trajectory by a weighted sum of critics. A critic can also reject a
trajectory outright.

| Critic | Weight | Role |
| --- | --- | --- |
| `Oscillation` | – | Rejects sign flips of the command; `oscillation_reset_time: 1.0` s so one small reverse sample cannot lock out forward motion |
| `BaseObstacle` | 0.07 | Local costmap (5 m × 5 m rolling window, 2.5 cm cells, robot radius 0.17 m, inflation 0.38 m) |
| `PathAlign` | 6 | Soft: stay aligned with the reference path (a third of the baseline's 18) |
| `PathDist` | 8 | Soft: stay near the reference path (baseline 26) |
| `GoalDist` | 24 | Make progress toward the local goal |
| `GoalAlign` | 36 | Face a point 0.32 m ahead on the path |
| `crowd_dwb::PredictiveCritic` | 110 | Dynamic obstacles, below |

The local goal is kept close: `prune_distance` is 0.65 m and
`forward_prune_distance` is 0.85 m. The Layered goal uses `patient_progress_checker`.
It allows 75 s without 0.15 m of progress, against 36 s for the baseline, because
waiting for a gap is legitimate.

### 6.3 The predictive critic (`nav2/crowd_dwb/src/predictive_critic.cpp`)

At each planning cycle, the critic takes the newest `/crowd/tracks` message. If the
message is older than 0.65 s, only standing still is allowed. Otherwise, for every
trajectory segment [tₖ, tₖ₊₁] and every track:

1. **Time-matched forecast.** The obstacle centre at time t is
   c(t) = p + v·(age + t), where `age` is the message age. In Layered, c(t) is
   clamped to stay one radius inside the walls (`arena_bounds`), so forecasts do
   not run through walls.
2. **Swept separation.** The robot-minus-obstacle offset is linearly interpolated
   across the segment. The closest point in the segment gives the footprint gap
   g = distance − r_robot (0.17 m) − r_obstacle.
3. **Forecast spread** along the line of sight n:
   σ² = nᵀ (H P Hᵀ) n + q·t³/3, with H = [I, t·I] and q the track's
   `process_noise`.
4. **Hard rejections** (moving candidates only):
   - any g ≤ 0 within the 2 s horizon (predicted swept collision);
   - **reachable-set check (Layered)**: for lead times up to 1.0 s, reject if
     g < ½·a_max·(age + t)² + 1.0·σ₀. Here a_max = 0.4 m/s² and σ₀ excludes
     process noise. This holds for any obstacle whose acceleration stays below
     a_max: reversals, turns and stops included.
5. **Soft cost.** shortfall = max(0, 0.30 m + σ − g), cost = shortfall²/(1 + t).
   The trajectory's critic cost is the maximum over segments and tracks. So 0.30 m
   is the preferred clearance, widened by the forecast uncertainty, and near-term
   shortfalls weigh more.
6. **Reverse cost.** 0.5·max(0, −v) is added, so reversing is used only when it
   pays off.

For the chosen command, the critic publishes a `TrajectoryCheck` diagnostic on
`/crowd/dynamics`: nearest track ahead, time and lateral offset when in line,
minimum gap and its time, and the number of rejected candidates.

## 7. Layer 3: the safety supervisor

Code: `dynamic_avoidance/supervisor.py`. With the Layered controller, the launch
file remaps Nav2's output to `/cmd_vel_nav`, and the supervisor alone publishes
`/cmd_vel`. It ticks at 20 Hz and on every planner command.

**Why.** Stopping is not always safe: an obstacle can walk into a robot that waits
in its path. DWB cannot reverse faster than −0.10 m/s and only reasons about its
own soft costs. The supervisor is a small, independent check of the final command.

**Rollout.** Each candidate command is held for 2 s and simulated in 0.1 s steps
with a unicycle model from the current odometry state. It uses the same
acceleration limits as DWB (0.45 m/s², 4.0 rad/s²). The candidates are:

| Name | (v, ω) |
| --- | --- |
| planner | Nav2's command (or zero if it is older than 0.3 s) |
| stop | (0, 0) |
| forward, forward-left, forward-right | (0.22, 0), (0.22, ±0.9) |
| reverse, reverse-left, reverse-right | (−0.22, 0), (−0.22, ±0.9) |

**Forecast gap** at each step: the obstacle forecast is p + v·(age + t), clamped
inside the walls. Then gap = distance − 0.17 − r − 0.5·σ(t), where σ(t) is the
largest standard deviation of the forecast position covariance
H P Hᵀ + q·t³/3. The wall clearance of the robot itself also counts as a gap.

**Decision.**
1. If the planner command's minimum gap within the first 1.5 s is ≥ 0, pass it
   through.
2. Otherwise take over with the candidate whose minimum gap over 2 s is largest.
   It must beat the planner by at least 3 cm, which avoids switching on noise.
3. Hold a takeover for at least 0.6 s. Release it when the planner's own command
   has a gap of at least 6 cm again.
4. If tracks are older than 0.65 s, pass the planner command through: the planner
   itself then allows only stopping.

Each decision is published on `/crowd/supervisor` and logged in `trial.csv`. A
typical supervisor decision takes about 6 ms with 10 tracks.

## 8. The baseline: Predictive

`--controller predictive` is the earlier predictive design, kept as the
comparison. It uses the same LiDAR, association, critic code and route. It
differs as follows:

| | Predictive (baseline) | Layered |
| --- | --- | --- |
| Obstacle centre | cluster centroid | circle fit |
| Motion model | one constant-velocity KF, q = 0.10 | three-mode IMM, q = Σ μⱼ qⱼ |
| Path weights | PathAlign 18, PathDist 26, GoalDist 20 | 6, 8, 24 |
| Reversing | none (min v = 0) | down to −0.10 m/s, costed |
| Near-term hard check | reject if gap < min(0.12, σ) for t in (0.05, 0.8] s | bounded-acceleration reachable set up to 1.0 s |
| Forecast limited to the room | no | yes |
| Progress allowance | 36 s | 75 s |
| Safety supervisor | no | yes |

## 9. Evaluation and outputs

`python3 -m evaluation.run` (or `bash project.sh run`) creates
`runs/<controller>-<localization>-start<s>-XXXX/` and starts four things:
- the Gazebo/Nav2 launch (`simulation/environment.launch.py`);
- a ROS bag recorder;
- an independent Gazebo pose observer;
- the tracker/planner node (`planner.py`).

The run ends at the first of: goal reached, collision, Nav2 failure, or 170 s.

**Collision referee** (`evaluation/mixed_truth.py`). It reads obstacle and robot
poses directly from Gazebo, writes `obstacle_truth.csv`, and declares a collision
when a centre distance falls to 0.105 + 0.19 m. Its only ROS output is the
collision event. The robot also carries Gazebo contact sensors
(`simulation/reset_monitor.py`), but the referee covers contacts that the sensor
misses.

| File in the run folder | Content |
| --- | --- |
| `settings.json`, `controller.yaml`, `arena.sdf`, `burger.sdf` | Run arguments and the exact configuration used |
| `trial/trial.csv` | 10 Hz: odometry pose and speed, command, nearest LiDAR return, moving-track counts, goal distance, supervisor decision |
| `trial/tracks.csv` | Every published track per scan, with forecasts at 0, 0.5, 1, 1.5, 2, 3, 4 s, covariances, process noise and IMM mode probabilities |
| `trial/dynamics.csv` | The critic's diagnostic for each chosen command |
| `trial/result.json` | Outcome, start time, elapsed time, odometry distance |
| `truth.csv`, `obstacle_truth.csv` | Gazebo robot and obstacle poses (offline only) |
| `bag/` | ROS bag with scan, TF, odometry, IMU, tracks, commands and diagnostics |
| `metrics.json` | `evaluation/metrics.py`: outcome, low-speed time, minimum LiDAR return, localization RMSE against Gazebo |
| `mixed_report.json` | `evaluation/mixed_report.py`, see below |
| `replay.html` | `evaluation/replay.py`, see below |

**`evaluation/mixed_report.py`** reports, for each run:
- outcome and travel time;
- the smallest true footprint gap while driving, with the obstacle and time;
- the largest lateral offset from the route;
- seconds spent reversing;
- the number of supervisor takeovers and escape ticks;
- for IMM runs, the mean mode probabilities per true motion type (belt, harmonic,
  arc, stop-and-go moving, stop-and-go paused).

**`evaluation/replay.py`** turns a finished run into one self-contained HTML page
that needs no ROS or Gazebo to view. It shows:
- the true and believed robot pose;
- the true obstacle positions;
- tracks with 2σ ellipses and their 1 s and 2 s forecasts;
- raw LiDAR returns (read from the bag when ROS is sourced);
- the reference path;
- a timeline of true clearance and speed.

Generate replays with:

```bash
bash project.sh replay runs/<run>        # one run → runs/<run>/replay.html
bash project.sh replay runs              # all finished runs + runs/replay_index.html
bash project.sh replay runs --no-scan    # leave out raw LiDAR (smaller pages)
```

Without the launcher, source ROS 2 and `nav2/install/local_setup.bash`, then run
`python3 -m evaluation.replay <run or folder>`. The page is a single HTML file with
the data embedded. Under WSL, open it with
`explorer.exe "$(wslpath -w runs/replay_index.html)"`.

Controls:
- space plays and pauses;
- ←/→ steps 1 s, and Shift+←/→ steps 0.1 s;
- scroll zooms and drag pans;
- clicking the timeline seeks;
- "Jump to closest approach" goes to the smallest true clearance;
- the URL hash `#t=<s>` or `#closest` opens the page at a given moment.

Generate `mixed_report.json` the same way with `bash project.sh report runs/<run> …`.

## 10. Results

Paired runs, start times 4 s and 6 s, localization `imu`, code as in this
repository. Gap is the smallest true footprint gap while driving: robot radius
0.105 m plus obstacle radius 0.19 m subtracted from the centre distance, taken from
Gazebo poses. For a collision it is the last logged gap before the referee fired.

| Start | Controller | Outcome | Time (s) | Min true gap (m), obstacle, time | Max offset from route (m) | Reversing (s) | Supervisor takeovers (escape ticks) | Position RMSE vs Gazebo (m) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 4 s | Predictive | collision, harmonic lane 2 | 40.0 | −0.004, shm2, 40.0 s | 0.02 | 0 | – | 0.014 |
| 4 s | Layered | goal | 80.7 | 0.179, shm2, 40.5 s | 0.02 | 1.8 | 1 (reverse 15, reverse-right 2) | 0.020 |
| 6 s | Predictive | collision, harmonic lane 2 | 38.2 | 0.012, shm2, 38.1 s | 0.03 | 0 | – | 0.015 |
| 6 s | Layered | goal | 78.7 | 0.193, shm2, 38.5 s | 0.04 | 1.7 | 1 (reverse 14, reverse-right 3) | 0.010 |

Times are from the robot's start to the end of the run. Supervisor escape ticks
count 20 Hz ticks with that escape in control.

**What happens** (from `trial.csv`). Both pairs meet the same situation. The
robot crosses the belts and the first harmonic lane at full speed. It then reaches
the second harmonic lane (x = 7.8 m) while that obstacle sweeps toward the route at
up to 0.42 m/s.
- **Predictive** keeps driving and the sweep reaches it at x ≈ 7.6 m.
- **Layered** also drives at 0.22 m/s up to x ≈ 7.7 m. There DWB commands a stop,
  but the supervisor forecasts that even stopping leaves a negative gap
  (−0.16 m) within 1.5 s. It takes over and reverses at −0.22 m/s, mostly
  straight, briefly turning right, for about 1.7 s, back to x ≈ 7.3 m. The
  smallest true gap during this escape is 0.18–0.19 m. It hands control back when
  the planner's command is forecast clear by 6 cm. DWB waits about 1.5 s for the
  sweep to pass, then crosses behind it.

There are no further takeovers on the rest of the route.

**IMM mode probabilities** (Layered, mean over scans in which the track was
observed, start 4 s / 6 s):

| True motion | Stationary | Uniform | Maneuver | Scans |
| --- | --- | --- | --- | --- |
| Belt | 0.01 / 0.01 | 0.91 / 0.91 | 0.08 / 0.08 | 370 / 362 |
| Harmonic | 0.12 / 0.12 | 0.82 / 0.81 | 0.07 / 0.07 | 348 / 350 |
| Arc | 0.12 / 0.11 | 0.82 / 0.82 | 0.07 / 0.07 | 208 / 207 |
| Stop-and-go, moving | 0.06 / 0.06 | 0.76 / 0.76 | 0.17 / 0.17 | 101 / 100 |
| Stop-and-go, paused | 0.81 / 0.81 | 0.13 / 0.13 | 0.05 / 0.05 | 60 / 60 |

The paused walker is recognised as stationary, and the stop-and-go walker carries
the most maneuver probability while moving (it starts and stops every few
seconds). Smooth sweeps are mostly labelled uniform.

The per-run files are in [`results/`](results/): `metrics.json`,
`mixed_report.json`, `trial/result.json`, `settings.json`, and a `replay.html`
page for each run, with [`results/replay_index.html`](results/replay_index.html)
as the index. The full logs and bags stay in the local `runs/` folder (not in git).

## 11. Code map

| Path | Role |
| --- | --- |
| `project.sh` | Entry point: `check`, `test`, `run`, `report`, `replay`. It isolates the environment and builds on demand |
| `build_nav2.sh` | colcon build of `nav2/crowd_dwb` into `nav2/{build,install,log}` |
| `planner.py` | Starts `dynamic_avoidance.trial` |
| `dynamic_avoidance/trial.py` | Tracker node: scan → tracks, publishes `/crowd/tracks`, sends the FollowPath goal, writes CSVs |
| `dynamic_avoidance/tracking.py` | Segmentation, wall filter, Mahalanobis/Hungarian association, CV Kalman track, motion label |
| `dynamic_avoidance/imm.py` | Circle-fit centres and the three-mode IMM track |
| `dynamic_avoidance/supervisor.py` | Layer 3 safety supervisor |
| `dynamic_avoidance/heading_odom.py` | `/odom` from wheel + IMU heading or the EKF |
| `dynamic_avoidance/wheel_travel.py`, `pose_ekf.py` | The two corrected-odometry algorithms |
| `nav2/controller.yaml` | Nav2 controller server: `Predictive` and `Layered` DWB configurations, costmap, checkers |
| `nav2/crowd_dwb/` | C++ DWB critic plugin and the `Track`, `TrackArray`, `TrajectoryCheck` messages |
| `simulation/environment.launch.py` | Gazebo, robot, bridge, localization, Nav2, supervisor, referee |
| `simulation/world.py`, `mixed_motion.py`, `scenario.py` | Arena SDF, obstacle trajectories and the obstacle motion process |
| `simulation/reset_monitor.py`, `environment_process.py` | Contact monitor; clean process-group shutdown |
| `evaluation/run.py` | One complete trial |
| `evaluation/mixed_truth.py` | Gazebo truth logger and collision referee |
| `evaluation/metrics.py`, `mixed_report.py`, `replay.py` | Offline scoring and visualisation |
| `tests/` | Python unit tests; `nav2/crowd_dwb/test/` holds the C++ test |

## 12. Known limitations

- **Small sample.** The comparison uses two start times, one run each. ROS timing
  makes repeated runs differ slightly.
- **Waiting, not detouring.** The Layered robot stays within a few centimetres of
  the centreline in these runs (0.15 m at most in earlier sweeps). It avoids collisions by waiting and by short supervisor reverse
  escapes, not by driving around obstacles.
- **IMM labels.** The IMM separates paused from moving obstacles well. Smooth
  reversals and the arc are mostly labelled *uniform*: they change velocity slowly
  enough that the uniform mode explains each scan. The maneuver mode rises at
  starts, stops and turnarounds.
- **The supervisor uses the same forecasts as the planner.** It protects against
  the planner's choices, not against a wrong track.
- **Sensors.** The Gazebo IMU is nearly ideal, and the LiDAR is the stock 5 Hz
  model. Obstacles are kinematic cylinders moved by pose commands, not simulated
  people.
