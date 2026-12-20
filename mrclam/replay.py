"""Replay each estimator on the same control and landmark event stream."""

import numpy as np

from . import filters, ukf

METHODS = ("odometry", "ekf", "gated_99", "is_ekf", "ukf")


def replay(recording, method):
    """Keep the two-value interface for callers that only need scores."""
    _, error, metrics = replay_path(recording, method)
    return error, metrics


def replay_path(recording, method):
    if method not in METHODS:
        raise ValueError(f"Unknown estimator {method}")
    predict = ukf.predict if method == "ukf" else filters.predict
    times, speeds, rates = recording.controls.T
    observations = recording.observations
    pose = recording.initial_pose.copy()
    covariance = np.eye(3) * 0.05**2
    saturation = filters.InnovationSaturation() if method == "is_ekf" else None
    positions = np.empty((len(times), 2))
    accepted = index = 0
    for i, end in enumerate(times):
        previous = max(i - 1, 0)
        cursor = times[previous]
        speed, rate = speeds[previous], rates[previous]
        # Keep the same integration steps even for dead reckoning.
        while index < len(observations) and observations[index][0] <= end:
            stamp, landmark, measurement = observations[index]
            pose, covariance = predict(pose, covariance, speed, rate, stamp - cursor)
            if method == "ukf":
                pose, covariance, used = ukf.correct(pose, covariance, landmark, measurement)
                accepted += int(used)
            elif method != "odometry":
                pose, covariance, used = filters.correct(
                    pose, covariance, landmark, measurement,
                    gated=method == "gated_99", saturation=saturation,
                )
                accepted += int(used)
            cursor = stamp
            index += 1
        pose, covariance = predict(pose, covariance, speed, rate, end - cursor)
        positions[i] = pose[:2]

    error = np.linalg.norm(positions - recording.truth_xy, axis=1)
    supported = np.isfinite(recording.truth_xy).all(axis=1)
    if not np.isfinite(error[supported]).all():
        raise ArithmeticError(f"Non-finite position estimate for {method}")
    metrics = dict(method=method, samples=int(supported.sum()), observations=index,
                   updates=accepted, clipped=saturation.clipped if saturation else 0,
                   rmse_m=float(np.sqrt(np.mean(error[supported]**2))),
                   p95_m=float(np.percentile(error[supported], 95)))
    return positions, error, metrics
