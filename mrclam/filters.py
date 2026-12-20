"""Midpoint motion model and range-bearing EKF corrections."""

import numpy as np

PROCESS_RATE = np.diag([0.05**2, 0.05**2, 0.08**2])
SENSOR_STD = np.array([0.15, 0.08])
SENSOR_NOISE = np.diag(SENSOR_STD**2)
NIS_99 = -2 * np.log1p(-0.99)  # Chi-square quantile with two degrees of freedom.


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def predict(pose, covariance, speed, yaw_rate, dt):
    turn = yaw_rate * dt
    heading = pose[2] + turn / 2
    dx = speed * dt * np.cos(heading)
    dy = speed * dt * np.sin(heading)
    state = pose + [dx, dy, turn]
    state[2] = wrap(state[2])
    jacobian = np.array([[1., 0., -dy], [0., 1., dx], [0., 0., 1.]])
    return state, jacobian @ covariance @ jacobian.T + PROCESS_RATE * dt


class InnovationSaturation:
    """Fang, Haile & Wang, discrete IS-EKF, Eqs. (3), (9) and (10).

    State is per sensor channel, shared across landmarks of one robot.
    """

    def __init__(self):
        self.sigma = np.full(2, 9.0)
        self.epsilon = np.full(2, 0.5)
        self.clipped = 0

    def __call__(self, innovation):
        z = innovation / SENSOR_STD
        bound = np.sqrt(self.sigma)
        limited = np.clip(z, -bound, bound)
        self.clipped += int(np.any(z != limited))
        # Both recurrences use the previous auxiliary state and the raw residual.
        self.sigma = 0.98 * self.sigma + 0.4 * self.epsilon * np.exp(-self.epsilon)
        self.epsilon = 0.50 * self.epsilon + 0.4 * z**2
        return limited * SENSOR_STD


def correct(pose, covariance, landmark, measurement, *, gated=False, saturation=None):
    """Return posterior state, covariance and whether a correction was applied."""
    dx, dy = landmark - pose[:2]
    distance = np.hypot(dx, dy)
    if distance < 1e-8:
        return pose, covariance, False
    expected = np.array([distance, wrap(np.arctan2(dy, dx) - pose[2])])
    residual = measurement - expected
    residual[1] = wrap(residual[1])
    h = np.array([[-dx / distance, -dy / distance, 0.],
                  [dy / distance**2, -dx / distance**2, -1.]])
    cross = covariance @ h.T
    s = h @ cross + SENSOR_NOISE
    if gated and residual @ np.linalg.solve(s, residual) > NIS_99:
        return pose, covariance, False
    gain = np.linalg.solve(s, cross.T).T
    if saturation is not None:
        residual = saturation(residual)
    updated = pose + gain @ residual
    updated[2] = wrap(updated[2])
    # Joseph form keeps the covariance calculation numerically stable.
    a = np.eye(3) - gain @ h
    posterior = a @ covariance @ a.T + gain @ SENSOR_NOISE @ gain.T
    return updated, posterior, True
