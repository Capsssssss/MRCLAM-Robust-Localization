"""Additive-noise scaled UKF for planar range-bearing localization."""

import numpy as np

from .filters import PROCESS_RATE, SENSOR_NOISE, wrap

# n = 3, alpha = 1, beta = 2, kappa = 0. Lambda is zero.
N = 3
WM = np.full(2 * N + 1, 1 / (2 * N))
WM[0] = 0.0
WC = WM.copy()
WC[0] = 2.0


def sigma_points(pose, covariance):
    """Return rows ordered as the centre, positive offsets and negative offsets."""
    offsets = np.linalg.cholesky(N * covariance).T
    points = np.vstack((pose, pose + offsets, pose - offsets))
    points[:, 2] = wrap(points[:, 2])
    return points


def deviations(points, mean):
    delta = points - mean
    delta[:, -1] = wrap(delta[:, -1])
    return delta


def moments(points, noise):
    """The last coordinate is angular for both poses and observations."""
    mean = WM @ points
    angles = points[:, -1]
    mean[-1] = wrap(np.arctan2(WM @ np.sin(angles), WM @ np.cos(angles)))
    delta = deviations(points, mean)
    covariance = (delta.T * WC) @ delta + noise
    return mean, (covariance + covariance.T) * 0.5, delta


def predict(pose, covariance, speed, yaw_rate, dt):
    if dt == 0:
        return pose, covariance
    points = sigma_points(pose, covariance)
    turn = yaw_rate * dt
    heading = points[:, 2] + turn / 2
    points[:, 0] += speed * dt * np.cos(heading)
    points[:, 1] += speed * dt * np.sin(heading)
    points[:, 2] = wrap(points[:, 2] + turn)
    mean, prior, _ = moments(points, PROCESS_RATE * dt)
    return mean, prior


def correct(pose, covariance, landmark, measurement):
    # Regenerate after prediction so the observation sees the process noise too.
    points = sigma_points(pose, covariance)
    dx, dy = (landmark - points[:, :2]).T
    ranges = np.hypot(dx, dy)
    if np.any(ranges < 1e-8):
        return pose, covariance, False
    bearings = wrap(np.arctan2(dy, dx) - points[:, 2])
    predicted, s, dz = moments(np.column_stack((ranges, bearings)), SENSOR_NOISE)
    cross = (deviations(points, pose).T * WC) @ dz
    gain = np.linalg.solve(s, cross.T).T
    innovation = measurement - predicted
    innovation[1] = wrap(innovation[1])
    updated = pose + gain @ innovation
    updated[2] = wrap(updated[2])
    posterior = covariance - gain @ s @ gain.T
    return updated, (posterior + posterior.T) * 0.5, True
