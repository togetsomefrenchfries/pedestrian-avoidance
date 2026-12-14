# Layered dynamic-obstacle avoidance: detailed description

This document describes the whole system, from the simulated world to the scored
result. It explains each module's algorithm and gives every parameter. For a short
overview and the run commands, see [README.md](README.md).

Contents

1. [Current algorithm in one paragraph](#1-current-algorithm-in-one-paragraph)
2. [Data flow](#2-data-flow)
3. [The mixed8 scenario](#3-the-mixed8-scenario)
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
straight 15 m route at up to 0.22 m/s through eight lanes of moving obstacles.
**Layer 1** clusters each 2D LiDAR scan. It fits a circle of the pedestrian radius
to every cluster and tracks each obstacle with a three-mode interacting-multiple-model
(IMM) Kalman filter. The three modes are *stationary*, *uniform* (constant velocity)
and *maneuver* (constant velocity with large process noise). The more an obstacle
looks like it is changing its motion, the faster its forecast uncertainty grows.
A constant-turn-rate-and-velocity (CTRV) extended Kalman filter can replace the
IMM (`--tracker ekf`); it hands the planner the same interface.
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
    W[mixed8 world] --> M[mixed_motion: obstacle poses at 50 Hz]
    R[Burger: LiDAR 5 Hz, IMU 200 Hz, DiffDrive odometry]
  end
  R -- /scan --> T
  R -- "/odom or /wheel/odom, /imu" --> H[heading_odom: wheel / IMU heading / EKF]
  H -- "/odom, odom→base_footprint TF" --> T
  T["trial.py + tracking.py + ctrv_ekf.py / imm.py<br/>Layer 1: clusters → tracks"] -- /crowd/tracks --> C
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

## 3. The mixed8 scenario

The room is 19 m × 7.6 m. Its inner walls are at x = −1.86 m and 16.86 m, and at
y = ±3.68 m. The robot drives from (0, 0) to (15, 0). The goal tolerance is 0.18 m.
Eight lanes cross the route, 1.8 m apart. The 1.4 m between two lanes' obstacles is
enough room for the robot to wait. Each obstacle is a cylinder with radius 0.19 m
and height 0.60 m. Eleven or twelve of them are present at a time, five or six of
them on the two belts.

| Lane x (m) | Motion | Speed | Timing and extent |
| --- | --- | --- | --- |
| 1.2 | Conveyor belt, perpendicular to the route | 0.42 m/s constant | y = −3.4 → +3.4 m. A new cylinder spawns every 6 s (2.52 m apart) and lives 16.19 s |
| 3.0 | Conveyor belt, tilted 10° from perpendicular | 0.42 m/s constant | 6.905 m passage, lifetime 16.44 s, every 6 s, births offset by 3 s from belt 1 |
| 4.8 | Simple harmonic, transverse | 0.36 m/s peak | Amplitude 1.8 m, period 31.42 s, phase 0.7 rad |
| 6.6 | Simple harmonic, transverse | 0.42 m/s peak | Amplitude 1.8 m, period 26.93 s, phase 2.2 rad |
| 8.4 | Back and forth along a 45° arc, ends bent toward the start | 0.40 m/s peak | Radius 4.584 m, arc length 3.6 m (same as the harmonic span), period 28.27 s |
| 10.2 | Mirrored arc: same arc, ends bent toward the goal | 0.43 m/s peak | Same radius and arc length, period 26.30 s, phase 2.6 rad |
| 12.0 | Straight stop-and-go | 0.40 m/s moving | y = −1.8 → +1.8 m. 3 s pauses at y = 0 and at both ends; 30 s cycle |
| 13.8 | Variable-speed walker, fast–slow–fast | 0.42 → 0.10 → 0.42 m/s | One-way passages y = +3.4 → −3.4 m, one person at a time, 26.15 s each |

**The arcs.** The first arc's angle is θ(t) = (π/8)·sin(0.40/1.8·t + 1.1). Its
centre is at x = 8.4 − 4.584 m, so it passes through (8.4, 0) and its ends lean
0.35 m toward the start. The mirrored arc uses θ(t) = (π/8)·sin(0.43/1.8·t + 2.6),
with its centre at x = 10.2 + 4.584 m, so its ends lean 0.35 m toward the goal.

**The variable-speed walker.** Speed along a passage is
v(a) = 0.26 + 0.16·cos(2πa/D) at age a, with D = 6.8 m / 0.26 m/s = 26.15 s. The
walker enters fast (0.42 m/s), slows smoothly to 0.10 m/s exactly where it crosses
the route (y = 0), and speeds up again to 0.42 m/s at the exit. Its acceleration is
smooth and at most 0.038 m/s², and it never stops. Unlike the stop-and-go walker,
its velocity changes continuously, so a constant-velocity forecast is always
slightly wrong rather than suddenly wrong. When one passage leaves the room at
y = −3.4 m, the next one is spawned at y = +3.4 m.

The fastest obstacle moves at 0.43 m/s, almost twice the robot's top speed, and
below the 0.44 m/s cap the tests enforce.

Implementation (`simulation/mixed_motion.py`): obstacle positions are closed-form
functions of simulation time. A 50 Hz loop sends them to Gazebo with the
`UserCommands` services (`set_pose_vector`, `create`, `remove`). Belt and
variable-speed cylinders are spawned at the entry and removed at the exit, each
under a new model name. The belts and the variable-speed lane are prefilled at
t = 0. Because motion depends only on simulation time,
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

In this simulation the Gazebo IMU orientation is the true orientation, so `imu` and
`ekf` give almost the same pose. The `wheel` option shows what happens without the
IMU. All main results use `imu`.

**Optional IMU heading error** (`--imu-noise`, `dynamic_avoidance/imu_error.py`). A
real IMU heading drifts. With this option `heading_odom` adds a seeded error to the
IMU yaw before using it:

```text
error(t) = ∫ (b0 + b(t) + n(t)) dt + w(t)
b0    residual gyro bias after start-up calibration   0.005 °/s
b(t)  bias instability (random walk)                   0.0005 °/s/√s
n(t)  angle random walk (gyro white noise)             0.015 °/s/√Hz
w(t)  white noise on each heading reading              0.05 °
```

The figures are typical of a consumer MEMS gyro such as the ICM-20648 on the
Burger's OpenCR board. Over a 90 s run the bias alone turns the heading by about
0.45°. In the runs below the mean heading error rose from about 0.006° to 0.12°,
and the position error against Gazebo stayed at 1.5–2.7 cm RMSE.

## 5. Layer 1: LiDAR obstacle tracking

Code: `dynamic_avoidance/tracking.py` (segmentation, association, the constant-velocity
track used by the baseline), `dynamic_avoidance/imm.py` (circle fit, and the IMM
used by Layered) and `dynamic_avoidance/ctrv_ekf.py` (CTRV EKF, used by Layered with
`--tracker ekf`). The ROS node is `dynamic_avoidance/trial.py`. It runs a 10 Hz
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
  three mode probabilities. EKF tracks are published in the same constant-velocity
  form (see 5.5).

### 5.5 Motion models

**Constant velocity (baseline Predictive).** State [x, y, vx, vy]. Over dt:

```text
F = [[I, dt·I], [0, I]]       Q = q·[[dt³/3·I, dt²/2·I], [dt²/2·I, dt·I]],  q = 0.10 m²/s³
```

**IMM with three modes (Layered, default).** All modes share the state [x, y, vx, vy]:

| Mode | Transition | Process noise | Fits |
| --- | --- | --- | --- |
| stationary | position held, velocity forced to 0 | position 0.02² m²/s · dt, velocity 1e-4 | paused stop-and-go, waiting walkers |
| uniform | constant velocity | q = 0.003 m²/s³ | belts, the middle of harmonic and arc sweeps |
| maneuver | constant velocity | q = 1.0 m²/s³ | starts, stops, turnarounds |

Mode switching follows a continuous-time Markov chain. The rates per second (rows =
from, columns = to) are:

```text
              stationary  uniform  maneuver
stationary        –        0.10      0.60
uniform          0.10       –        0.10
maneuver         0.80      0.80       –
```

A steady walker rarely starts to maneuver (0.10/s), so belts keep a tight forecast.
A paused one often starts again (0.60/s), so its forecast widens while it waits. A
maneuver ends quickly (0.80/s). These values, and the process noises above, were
tuned offline against Gazebo truth on runs with 6 s belts: the forecast spread the
planner receives should match the real forecast error for each motion type, with
the 95 % ellipse still covering at least about 90 % of true positions up to 2 s
ahead.

For an interval dt, the switch probability is rate·dt, clipped to 0.45, with the
remainder on the diagonal. The initial mode probabilities are [0.4, 0.3, 0.3], and
the measurement noise is R = 0.04² I.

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

**CTRV extended Kalman filter (`--tracker ekf`, `dynamic_avoidance/ctrv_ekf.py`).**
State s = [x, y, v, θ, ω]: position, speed along the heading, heading, turn rate.
Prediction over dt follows a circular arc:

```text
x' = x + v/ω · (sin(θ + ω dt) − sin θ)
y' = y + v/ω · (cos θ − cos(θ + ω dt))
v' = v,   θ' = θ + ω dt,   ω' = ω
```

For |ω| < 1e-4 a second-order expansion in ω is used instead, so the model and its
Jacobian stay continuous through ω = 0. The covariance is propagated with the
analytic Jacobian, P' = F P Fᵀ + Q. Q comes from two white-noise inputs: a
longitudinal acceleration with density 0.02 m²/s³ (acting on the along-heading
position and on v) and a yaw acceleration with density 0.02 rad²/s³ (acting on θ
and ω). The measurement is the circle-fit centre, z = [x, y], with R = 0.03² I, so
the correction is the linear Kalman update (Joseph form). Speed may become
negative. A harmonic sweep therefore passes through zero speed when it turns round,
instead of flipping its heading by π.

A new track has no heading. Its second measurement re-initialises v and θ from the
displacement between the first two measurements (two-point start):
v = |Δp|/Δt, θ = atan2(Δp), with variances 2R/Δt² and 2R/|Δp|². If the
displacement is under 2 cm, the speed starts at 0 and the heading stays unknown
(variance π²).

The planner side (DWB critic and supervisor) still forecasts each track as constant
velocity, with the covariance grown by q·t³/3. Each EKF track is therefore published
in that form:

```text
state       [x, y, v cos θ, v sin θ]
covariance  J P Jᵀ,  J = ∂state/∂s
q           0.02 + 3/t³ · [ (v t²/2)² (ω² + σω²) + v² q_yaw t⁵/20 ],   t = 1.5 s
```

The extra term in q is the CTRV forecast spread that a constant-velocity forecast
misses: the turning bias, the turn-rate uncertainty, and the yaw-acceleration noise.
It is converted into the white-acceleration density that gives the same position
variance at 1.5 s. Straight walkers therefore keep a tight forecast, and turning
walkers get a wider one.

The two noise densities were chosen by replaying the `/scan` and `/odom` of four
runs on the earlier six-lane layout offline through the same tracker and scoring the forecast the planner
would receive against Gazebo truth (mean over all moving obstacles):

| Lead | IMM (earlier tuning) RMSE / mean σ / 95 % coverage | CTRV EKF RMSE / mean σ / 95 % coverage |
| --- | --- | --- |
| 0.5 s | 0.037 m / 0.068 m / 0.99 | 0.036 m / 0.060 m / 0.99 |
| 1.0 s | 0.070 m / 0.140 m / 0.99 | 0.068 m / 0.124 m / 0.99 |
| 2.0 s | 0.177 m / 0.333 m / 0.99 | 0.173 m / 0.299 m / 0.99 |

With these densities the EKF forecast was about as accurate as the IMM's (in its
earlier tuning) and slightly tighter. Its stop-and-go coverage at 1 s is 0.88 (moving) and 0.90 (paused),
against 0.91 and 0.85 for the IMM. With the first guess (0.10 and 0.30) the EKF
spread was about twice the IMM's at every lead, which would have made the planner
much more cautious.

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
| Motion model | one constant-velocity KF, q = 0.10 | three-mode IMM, q = Σ μⱼ qⱼ (or CTRV EKF with `--tracker ekf`) |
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
| `trial/tracks.csv` | Every published track per scan, with forecasts at 0, 0.5, 1, 1.5, 2, 3, 4 s, covariances, process noise, IMM mode probabilities (IMM runs) and turn rate (EKF runs) |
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

All runs use the eight-lane `mixed8` scenario and `imu` localization. Gap is the
smallest true footprint gap while driving: the centre distance minus the robot
radius (0.105 m) and the obstacle radius (0.19 m), from Gazebo poses. For a collision
it is reported as contact.

### 10.1 Main comparison: Predictive vs Layered (IMM)

| Start | Controller | Outcome | Time (s) | Min true gap (m), obstacle, time | Max offset from route (m) | Reversing (s) | Supervisor takeovers (escape ticks) | Position RMSE vs Gazebo (m) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 4 s | Predictive | collision, belt 1 | 9.6 | contact, belt 1, 9.5 s | 0.00 | 0 | – | 0.009 |
| 4 s | Layered (IMM) | goal | 83.4 | 0.144, tilted belt, 25.2 s | 0.13 | 2.0 | 3 (forward 41, reverse 18, forward-left 7, reverse-right 2) | 0.013 |
| 6 s | Predictive | collision, belt 1 | 7.8 | contact, belt 1, 7.8 s | 0.01 | 0 | – | 0.005 |
| 6 s | Layered (IMM) | goal | 97.5 | 0.143, harmonic sweep 2, 52.0 s | 0.14 | 5.1 | 7 (forward 55, reverse 47, forward-left 8, forward-right 4, reverse-right 2) | 0.047 |

Times are from the robot's start to the end of the run. Escape ticks count 20 Hz
ticks with that escape in control.

**Why Predictive fails.** Both collisions happen at the first conveyor belt
(x = 1.2 m), before the robot has covered 1.1 m.
1. Predictive crosses behind the previous belt person at 0.22 m/s. The next person,
   released 6 s later, is then about 1.1 m below the route, walking toward it at
   0.42 m/s.
2. The planner now rejects every forward trajectory, because each one meets the
   forecast of that person. It stops at x = 1.02 m (4 s) or 0.94 m (6 s), already
   inside the strip the belt's cylinders sweep (x = 0.905–1.495 m).
3. With a minimum velocity of 0 it cannot back out, and nothing checks whether
   standing still is safe. It waits about 2 s while the gap closes, until contact.

The tracker followed the approaching person the whole time, so perception was not
the cause. The failure is in the decision: once stopped inside the strip, stopping
is the only action left, and it ends in contact.

**How Layered handles the same moments.** Layered meets the same person at the same
time, and its planner also stops (x = 1.14 m and 1.07 m). The supervisor rolls out
the stop command against the IMM forecasts, finds a negative gap (−0.29 m at 4 s,
−0.16 m at 6 s), and reverses at 0.22 m/s for about 1.8 s to x ≈ 0.7 m. The
smallest true gap there is 0.21–0.22 m. It hands back once the planner's command is
forecast clear by 6 cm, and the robot crosses behind the person.

At 4 s this is followed by two short takeovers at the belts and a smooth run to the
goal. At 6 s the robot gets out of phase with the second belt (x ≈ 3.0 m) and then
meets the next lanes at awkward moments, with takeovers at x ≈ 3.0, 4.5, 6.7 and
8.1 m. It waits longer (about 19 s stopped in total against 11 s) and arrives
14 s later.

**IMM mode probabilities** (Layered, mean over scans in which the track was
observed, start 4 s / 6 s):

| True motion | Stationary | Uniform | Maneuver | Scans |
| --- | --- | --- | --- | --- |
| Belt | 0.02 / 0.02 | 0.96 / 0.96 | 0.02 / 0.02 | 898 / 1113 |
| Harmonic | 0.12 / 0.11 | 0.86 / 0.87 | 0.02 / 0.02 | 334 / 405 |
| Arc | 0.10 / 0.10 | 0.88 / 0.88 | 0.02 / 0.02 | 307 / 390 |
| Stop-and-go, moving | 0.07 / 0.07 | 0.88 / 0.88 | 0.05 / 0.05 | 90 / 102 |
| Stop-and-go, paused | 0.80 / 0.79 | 0.15 / 0.16 | 0.05 / 0.05 | 55 / 67 |
| Variable speed | 0.06 / 0.04 | 0.91 / 0.94 | 0.02 / 0.02 | 94 / 109 |

The paused walker is recognised as stationary about 80 % of the time. The smooth
motions are labelled uniform; the retuned maneuver mode (q = 1.0) is rarely
needed.

### 10.2 Supplementary: EKF tracker and IMU heading error

The same two start times with `--tracker ekf`, and with `--imu-noise` for both
trackers. The four `--imu-noise` runs ran at the same time on one machine.

| Start | Tracker | IMU | Outcome | Time (s) | Min true clearance (cm) | Takeovers | Stopped (s) | Position RMSE (m) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 4 s | IMM (main run) | ideal | goal | 83.4 | 14.5 | 3 | 11 | 0.013 |
| 4 s | EKF | ideal | goal | 81.8 | 15.8 | 3 | 9 | 0.025 |
| 4 s | EKF | heading error | goal | 99.7 | 15.0 | 7 | 20 | 0.018 |
| 4 s | IMM | heading error | goal | 99.9 | 12.2 | 8 | 21 | 0.027 |
| 6 s | IMM (main run) | ideal | goal | 97.5 | 14.3 | 7 | 19 | 0.047 |
| 6 s | EKF | ideal | goal | 79.9 | 16.4 | 3 | 8 | 0.028 |
| 6 s | EKF | heading error | goal | 97.7 | 16.8 | 7 | 18 | 0.015 |
| 6 s | IMM | heading error | goal | 97.8 | 14.3 | 7 | 19 | 0.020 |

All runs reach the goal. In every run the first takeovers are at the belts
(x ≈ 1.1–1.3 m and 2.9–3.0 m). What follows depends on whether the
robot gets across the second belt (x ≈ 3.0 m) before the next person:
- if it does, it reaches the goal in about 80–83 s with three takeovers;
- if it does not, it meets the following lanes at awkward moments (takeovers near
  x ≈ 4.5, 6.4, 8.0 and 10.3 m) and needs about 98–100 s.

The heading error itself is small: the mean heading error is about 0.12° and the
position error stays under 3 cm. Small changes in pose or timing are enough to tip
the robot into either outcome, and the IMM main run at 6 s took the slow branch
without any heading error. With two runs per case, the data does not show whether
the heading error or ordinary run-to-run variation (here also a busy machine)
caused the slower runs.

The per-run files are in [`results/`](results/) (main comparison) and
[`results/supplementary/`](results/supplementary/): `metrics.json`,
`mixed_report.json`, `trial/result.json`, `settings.json` and a `replay.html` page
for each run, with a `replay_index.html` in each folder. The IMM main runs were
recorded before the `--tracker` option existed, so their folders are named
`layered-imu-…`. The full logs and bags stay in the local `runs/` folder (not in
git).

## 11. Code map

| Path | Role |
| --- | --- |
| `project.sh` | Entry point: `check`, `test`, `run`, `report`, `replay`. It isolates the environment and builds on demand |
| `build_nav2.sh` | colcon build of `nav2/crowd_dwb` into `nav2/{build,install,log}` |
| `planner.py` | Starts `dynamic_avoidance.trial` |
| `dynamic_avoidance/trial.py` | Tracker node: scan → tracks, publishes `/crowd/tracks`, sends the FollowPath goal, writes CSVs |
| `dynamic_avoidance/tracking.py` | Segmentation, wall filter, Mahalanobis/Hungarian association, CV Kalman track, motion label |
| `dynamic_avoidance/imm.py` | Circle-fit centres and the three-mode IMM track (Layered default) |
| `dynamic_avoidance/ctrv_ekf.py` | CTRV extended Kalman filter track (`--tracker ekf`) |
| `dynamic_avoidance/supervisor.py` | Layer 3 safety supervisor |
| `dynamic_avoidance/heading_odom.py` | `/odom` from wheel + IMU heading or the EKF |
| `dynamic_avoidance/wheel_travel.py`, `pose_ekf.py` | The two corrected-odometry algorithms |
| `dynamic_avoidance/imu_error.py` | Optional MEMS-like IMU heading error (`--imu-noise`) |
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

- **Small sample.** Two start times, one main run each. ROS timing makes repeated
  runs differ, and on this scenario it decides whether the robot gets across the
  second belt in time, which changes the run time by up to 20 s.
- **Waiting, not detouring.** The Layered robot stays within 0.15 m of the
  centreline. It avoids collisions by waiting and by short supervisor escapes,
  not by driving around obstacles.
- **Fast obstacles.** The supervisor's reverse escape assumes obstacles slower than
  about 0.45 m/s. With transverse sweeps of up to 1.3 m/s (about six times the
  robot's speed) Layered also collided in a separate test: no escape kept a
  positive forecast gap.
- **IMM labels.** The IMM separates paused from moving obstacles well. Smooth
  reversals, the arcs and the variable-speed walker are mostly labelled *uniform*:
  they change velocity slowly enough that the uniform mode explains each scan.
- **The EKF's turn is not used for the forecast mean.** The critic and the
  supervisor extrapolate every track in a straight line. The EKF's turn rate only
  widens the forecast (through q). On this scenario the arc lanes turn at about
  0.09 rad/s, so the straight-line mean is off by only about 7 cm after 2 s. A
  tighter arc would need the turn passed through `/crowd/tracks` and used in the
  C++ forecast.
- **The supervisor uses the same forecasts as the planner.** It protects against
  the planner's choices, not against a wrong track.
- **Sensors.** The Gazebo IMU orientation is exact unless `--imu-noise` is used,
  and the LiDAR is the stock 5 Hz model. Obstacles are kinematic cylinders moved by pose commands, not simulated
  people.
