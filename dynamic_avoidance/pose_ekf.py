"""Planar wheel/IMU EKF. State [x, y, yaw] in the known start frame."""
import math

import numpy as np

from .wheel_travel import wheel_increment


def wrap(angle):
    return math.remainder(angle, 2 * math.pi)


def motion(state, ds, turn):
    """Mid-heading motion model and Jacobians w.r.t. state and wheel input."""
    x, y, theta = state
    c, s = math.cos(theta + .5 * turn), math.sin(theta + .5 * turn)
    dx, dy = ds * c, ds * s
    predicted = np.array([x + dx, y + dy, wrap(theta + turn)])
    gx = np.array([[1., 0., -dy], [0., 1., dx], [0., 0., 1.]])
    gu = np.array([[c, -.5 * dy], [s, .5 * dx], [0., 1.]])
    return predicted, gx, gu


class PoseEKF:
    # Tuning assumptions, not fitted Gazebo ground truth. Yaw in radians.
    default_yaw_std = math.radians(.1)

    def __init__(self):
        self.state = np.zeros(3)
        self.covariance = np.zeros((3, 3))
        self.previous = None

    def predict(self, ds, turn, dt):
        self.state, gx, gu = motion(self.state, ds, turn)
        # Independent increment uncertainties grow with travel and rotation.
        # The time terms allow slow drift even at rest.
        q = np.diag([(.02 * ds)**2 + .0005**2 * dt,
                     (.25 * turn)**2 + (.01 * ds)**2 + .003**2 * dt])
        self.covariance = gx @ self.covariance @ gx.T + gu @ q @ gu.T

    def correct(self, heading, variance):
        # h(x) = theta, H = [0, 0, 1]. Use Joseph form for numerical stability.
        p = self.covariance
        gain = p[:, 2] / (p[2, 2] + variance)
        self.state += gain * wrap(heading - self.state[2])
        self.state[2] = wrap(self.state[2])
        residual = np.eye(3)
        residual[:, 2] -= gain
        p = residual @ p @ residual.T + variance * np.outer(gain, gain)
        self.covariance = .5 * (p + p.T)

    def update(self, stamp_ns, wheel, heading, yaw_variance=0.):
        """One synchronized sample. A zero IMU covariance means unknown."""
        if not math.isfinite(yaw_variance) or yaw_variance <= 0:
            yaw_variance = self.default_yaw_std**2
        if self.previous is None:
            self.state[2] = wrap(heading)
            self.covariance[2, 2] = yaw_variance
        else:
            previous_ns, previous_wheel = self.previous
            if stamp_ns <= previous_ns:
                raise ValueError('Wheel timestamps must increase')
            ds, turn = wheel_increment(previous_wheel, wheel)
            self.predict(ds, turn, (stamp_ns - previous_ns) * 1e-9)
            self.correct(heading, yaw_variance)
        self.previous = (stamp_ns, tuple(wheel))
        return tuple(self.state)

    def write_covariance(self, target):
        """Populate ROS 6x6 [x,y,z,roll,pitch,yaw] covariance, row-major."""
        for i, row in enumerate((0, 1, 5)):
            for j, col in enumerate((0, 1, 5)):
                target[6 * row + col] = float(self.covariance[i, j])
