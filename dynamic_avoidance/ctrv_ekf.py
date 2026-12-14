"""Constant-turn-rate-and-velocity (CTRV) extended Kalman filter tracks.

An alternative to the IMM (dynamic_avoidance.imm) for layer 1. Each track
keeps one nonlinear state in odom,

    s = [x, y, v, theta, omega]      speed along heading, heading, turn rate

and predicts it along a circular arc:

    x' = x + v/omega (sin(theta + omega dt) - sin(theta))
    y' = y + v/omega (cos(theta) - cos(theta + omega dt))
    v' = v,  theta' = theta + omega dt,  omega' = omega

(the straight-line limit is used when |omega| is small). The covariance is
propagated with the analytic Jacobian F = ds'/ds, plus process noise from
white longitudinal acceleration (density ACCEL_NOISE) and white yaw
acceleration (density YAW_ACCEL_NOISE). The measurement is the circle-fit
centre [x, y], so the correction step is linear. Speed may go negative, which
lets a reversing walker (the harmonic sweeps) pass through zero speed
instead of spinning its heading by pi.

A new track has no heading, so the second measurement re-initialises speed
and heading from the displacement between the two (two-point start).

The planner side (DWB critic and supervisor) works with constant-velocity
tracks [x, y, vx, vy] and a white-acceleration density q. Each EKF track
therefore also publishes

    state       [x, y, v cos(theta), v sin(theta)]
    covariance  J P J^T,  J = d(state)/ds
    process_noise
                ACCEL_NOISE plus the extra density that makes the
                constant-velocity spread q t^3 / 3 match the CTRV forecast's
                turn-rate spread and turning bias at MATCH_LEAD_S

so the rest of the stack is unchanged.
"""
import math

import numpy as np

from .tracking import SWEEP_HISTORY_S, Track

ACCEL_NOISE = 0.02            # m^2/s^3, white longitudinal acceleration
YAW_ACCEL_NOISE = 0.02        # rad^2/s^3, white yaw acceleration
MEASUREMENT_VARIANCE = 0.03**2
INITIAL_POSITION_VARIANCE = 0.03**2
INITIAL_SPEED_VARIANCE = 0.4**2
INITIAL_HEADING_VARIANCE = math.pi**2
INITIAL_TURN_VARIANCE = 0.3**2
MIN_INIT_DISPLACEMENT_M = 0.02
MATCH_LEAD_S = 1.5
SMALL_TURN = 1e-4


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def ctrv_step(s, dt):
    """Predicted state and Jacobian F after dt seconds."""
    x, y, v, theta, omega = s
    s2, c2 = math.sin(theta + omega * dt), math.cos(theta + omega * dt)
    s1, c1 = math.sin(theta), math.cos(theta)
    f = np.eye(5)
    if abs(omega) > SMALL_TURN:
        dx, dy = v / omega * (s2 - s1), v / omega * (c1 - c2)
        f[0, 2] = (s2 - s1) / omega
        f[0, 3] = v / omega * (c2 - c1)
        f[0, 4] = v * dt * c2 / omega - v * (s2 - s1) / omega**2
        f[1, 2] = (c1 - c2) / omega
        f[1, 3] = v / omega * (s2 - s1)
        f[1, 4] = v * dt * s2 / omega - v * (c1 - c2) / omega**2
    else:
        # Second-order expansion in omega, so the model and F stay continuous.
        h = 0.5 * omega * dt**2
        dx, dy = v * (dt * c1 - h * s1), v * (dt * s1 + h * c1)
        f[0, 2], f[0, 3], f[0, 4] = dt * c1 - h * s1, -v * (dt * s1 + h * c1), -0.5 * v * dt**2 * s1
        f[1, 2], f[1, 3], f[1, 4] = dt * s1 + h * c1, v * (dt * c1 - h * s1), 0.5 * v * dt**2 * c1
    f[3, 4] = dt
    predicted = np.array([x + dx, y + dy, v, wrap(theta + omega * dt), omega])
    return predicted, f


def ctrv_noise(s, dt):
    """Process covariance from white longitudinal and yaw acceleration over dt."""
    theta = s[3]
    c, sn = math.cos(theta), math.sin(theta)
    q = np.zeros((5, 5))
    # Longitudinal: the 1-D white-acceleration block on (along-track position, v).
    a = ACCEL_NOISE
    along = np.array([c, sn])
    q[:2, :2] = a * dt**3 / 3 * np.outer(along, along)
    q[:2, 2] = q[2, :2] = a * dt**2 / 2 * along
    q[2, 2] = a * dt
    # Yaw: the same block on (theta, omega).
    b = YAW_ACCEL_NOISE
    q[3, 3] = b * dt**3 / 3
    q[3, 4] = q[4, 3] = b * dt**2 / 2
    q[4, 4] = b * dt
    return q


class EkfTrack(Track):
    """A Track whose prediction and correction run a CTRV EKF."""

    def __init__(self, state, last_seen, radius, identifier):
        super().__init__(np.asarray(state, dtype=float), last_seen, radius, identifier)
        self.ctrv = np.array([self.state[0], self.state[1], 0., 0., 0.])
        self.ctrv_covariance = np.diag([INITIAL_POSITION_VARIANCE, INITIAL_POSITION_VARIANCE,
                                        INITIAL_SPEED_VARIANCE, INITIAL_HEADING_VARIANCE,
                                        INITIAL_TURN_VARIANCE])
        self.first_seen = (last_seen, self.state[:2].copy())
        self.publish_state()

    # Constant-velocity view for association, motion labels and the planner.
    def publish_state(self):
        self.state, self.covariance = self.cv_view(self.ctrv, self.ctrv_covariance)

    @staticmethod
    def cv_view(s, p):
        _, _, v, theta, _ = s
        c, sn = math.cos(theta), math.sin(theta)
        j = np.zeros((4, 5))
        j[0, 0] = j[1, 1] = 1.
        j[2, 2], j[2, 3] = c, -v * sn
        j[3, 2], j[3, 3] = sn, v * c
        return np.array([s[0], s[1], v * c, v * sn]), j @ p @ j.T

    @property
    def turn_rate(self):
        return float(self.ctrv[4])

    @property
    def process_noise(self):
        """CV white-acceleration density matched to the CTRV spread at MATCH_LEAD_S.

        A CV forecast misses the turning bias v omega t^2 / 2 and the spread
        from turn-rate uncertainty v t^2 / 2 * sd(omega); the CTRV forecast
        also grows by v^2 YAW_ACCEL_NOISE t^5 / 20. Each is converted to the
        density whose position variance q t^3 / 3 equals it at MATCH_LEAD_S.
        """
        v, omega = self.ctrv[2], self.ctrv[4]
        t = MATCH_LEAD_S
        turn = (0.5 * v * t**2)**2 * (omega**2 + self.ctrv_covariance[4, 4])
        yaw = v**2 * YAW_ACCEL_NOISE * t**5 / 20
        return float(ACCEL_NOISE + 3 * (turn + yaw) / t**3)

    def predict(self, dt):
        if dt <= 0.:
            return
        self.ctrv, self.ctrv_covariance = self.forecast_ctrv(dt)
        self.publish_state()

    def forecast_ctrv(self, dt):
        if dt <= 0.:
            return self.ctrv.copy(), self.ctrv_covariance.copy()
        predicted, f = ctrv_step(self.ctrv, dt)
        covariance = f @ self.ctrv_covariance @ f.T + ctrv_noise(self.ctrv, dt)
        return predicted, 0.5 * (covariance + covariance.T)

    def forecast(self, dt):
        """CTRV forecast, in the constant-velocity view (for logs)."""
        return self.cv_view(*self.forecast_ctrv(dt))

    def correct(self, position, radius, stamp):
        position = np.asarray(position, dtype=float)
        if self.hits == 1:
            self.two_point_start(position, stamp)
        else:
            noise = np.eye(2) * MEASUREMENT_VARIANCE
            p = self.ctrv_covariance
            innovation_cov = p[:2, :2] + noise
            gain = np.linalg.solve(innovation_cov, p[:2, :]).T
            self.ctrv = self.ctrv + gain @ (position - self.ctrv[:2])
            self.ctrv[3] = wrap(self.ctrv[3])
            residual = np.eye(5)
            residual[:, :2] -= gain
            # Joseph form keeps the covariance symmetric and positive.
            self.ctrv_covariance = residual @ p @ residual.T + gain @ noise @ gain.T
        self.publish_state()
        self.last_seen = stamp
        self.observations.append((stamp, position.copy()))
        while stamp - self.observations[0][0] > SWEEP_HISTORY_S:
            self.observations.popleft()
        self.radius = 0.7 * self.radius + 0.3 * radius
        self.hits += 1
        self.update_motion_label()

    def two_point_start(self, position, stamp):
        """Speed and heading from the first two measurements."""
        first_stamp, first = self.first_seen
        dt = stamp - first_stamp
        shift = position - first
        distance = float(np.linalg.norm(shift))
        r = MEASUREMENT_VARIANCE
        speed_var = INITIAL_SPEED_VARIANCE
        if dt > 1e-3:
            speed_var = min(INITIAL_SPEED_VARIANCE, 2 * r / dt**2 + ACCEL_NOISE * dt)
        if dt > 1e-3 and distance > MIN_INIT_DISPLACEMENT_M:
            speed = distance / dt
            heading = math.atan2(shift[1], shift[0])
            heading_var = min(INITIAL_HEADING_VARIANCE, 2 * r / distance**2)
        else:
            speed, heading, heading_var = 0., 0., INITIAL_HEADING_VARIANCE
        self.ctrv = np.array([position[0], position[1], speed, heading, 0.])
        self.ctrv_covariance = np.diag([r, r, speed_var, heading_var, INITIAL_TURN_VARIANCE])
