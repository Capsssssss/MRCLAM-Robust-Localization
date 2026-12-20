"""Bootstrap particle filter with systematic resampling for planar localization."""

from dataclasses import dataclass

import numpy as np

from .filters import PROCESS_RATE, SENSOR_STD, wrap

DEFAULT_COUNT = 512
DEFAULT_SEED = 42
PROCESS_STD = np.sqrt(np.diag(PROCESS_RATE))


def systematic_indices(weights, rng):
    """Select parents using a single random offset and N evenly spaced draws."""
    n = len(weights)
    cdf = np.cumsum(weights)
    cdf /= cdf[-1]
    draws = (rng.random() + np.arange(n)) / n
    return np.minimum(np.searchsorted(cdf, draws, side="right"), n - 1)


@dataclass
class Snapshot:
    stamp: float
    xy: np.ndarray
    prior: np.ndarray
    posterior: np.ndarray
    copies: np.ndarray | None


class ParticleFilter:
    def __init__(self, initial, count=DEFAULT_COUNT, seed=DEFAULT_SEED):
        if count < 2 or seed < 0:
            raise ValueError("Use at least two particles and a nonnegative seed")
        self.rng = np.random.default_rng(seed)
        self.states = self.rng.normal(initial, 0.05, size=(count, 3))
        self.states[:, 2] = wrap(self.states[:, 2])
        self.weights = np.full(count, 1. / count)
        self.position = self.weights @ self.states[:, :2]
        self.ess = []
        self.resamples = 0
        self.snapshot = None

    def predict(self, speed, yaw_rate, dt):
        if dt == 0:
            return
        turn = yaw_rate * dt
        heading = self.states[:, 2] + turn / 2
        self.states[:, 0] += speed * dt * np.cos(heading)
        self.states[:, 1] += speed * dt * np.sin(heading)
        self.states[:, 2] += turn
        noise = self.rng.standard_normal(self.states.shape)
        self.states += noise * (PROCESS_STD * np.sqrt(dt))
        self.states[:, 2] = wrap(self.states[:, 2])
        self.position = self.weights @ self.states[:, :2]

    def correct(self, stamp, landmark, measurement):
        dx, dy = (landmark - self.states[:, :2]).T
        distance = np.hypot(dx, dy)
        valid = (distance >= 1e-8) & (self.weights > 0)
        if not valid.any():
            return False
        dr = (measurement[0] - distance) / SENSOR_STD[0]
        db = wrap(measurement[1] - np.arctan2(dy, dx) + self.states[:, 2]) / SENSOR_STD[1]
        log_w = np.full_like(self.weights, -np.inf)
        np.log(self.weights, out=log_w, where=valid)
        log_w -= 0.5 * (dr**2 + db**2)
        if not np.isfinite(log_w.max()):
            raise ArithmeticError("No finite particle likelihood")
        w = np.exp(log_w - log_w.max())
        w /= w.sum()
        # Estimate before drawing parents, avoiding extra sampling noise at this instant.
        self.position = w @ self.states[:, :2]
        ess = 1. / (w @ w)
        self.ess.append(ess)
        n = len(w)
        indices = systematic_indices(w, self.rng) if ess < n / 2 else None
        # Retain only the first resampling event, or the first update as a fallback.
        if self.snapshot is None or (indices is not None and self.resamples == 0):
            copies = None if indices is None else np.bincount(indices, minlength=n)
            self.snapshot = Snapshot(stamp, self.states[:, :2].copy(), self.weights.copy(),
                                     w.copy(), copies)
        if indices is None:
            self.weights = w
        else:
            self.states = self.states[indices]
            self.weights.fill(1. / n)
            self.resamples += 1
        return True
