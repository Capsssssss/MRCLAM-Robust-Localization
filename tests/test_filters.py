import unittest

import numpy as np

from mrclam.filters import InnovationSaturation, correct, predict, wrap


class FilterTests(unittest.TestCase):
    def setUp(self):
        self.x = np.zeros(3)
        self.p = np.eye(3) * .01
        self.landmark = np.array([2., 0.])

    def test_motion_uses_midpoint_and_wraps(self):
        x, p = predict(self.x, self.p, 2., np.pi, 1.)
        np.testing.assert_allclose(x, [0., 2., -np.pi], atol=1e-12)
        self.assertTrue(np.linalg.eigvalsh(p).min() > 0)
        self.assertAlmostEqual(wrap(2 * np.pi + .2), .2)

    def test_gate_rejects_outlier_without_changing_prior(self):
        z = np.array([12., .01])
        x, p, used = correct(self.x, self.p, self.landmark, z, gated=True)
        self.assertFalse(used)
        np.testing.assert_array_equal(x, np.zeros(3))
        np.testing.assert_array_equal(p, np.eye(3) * .01)

    def test_bearing_innovation_crosses_pi(self):
        x = np.array([0., 0., np.pi - .01])
        z = np.array([2., np.pi - .01])
        updated, p, used = correct(x, self.p, self.landmark, z, gated=True)
        self.assertTrue(used)
        self.assertLess(abs(wrap(updated[2] - x[2])), .02)
        np.testing.assert_allclose(p, p.T, atol=1e-14)
        self.assertGreater(np.linalg.eigvalsh(p).min(), 0)

    def test_zero_range_is_skipped(self):
        _, _, used = correct(self.x, self.p, self.x[:2], np.zeros(2))
        self.assertFalse(used)

    def test_saturation_updates_from_unclipped_innovation(self):
        sat = InnovationSaturation()
        np.testing.assert_allclose(sat(np.array([1.5, -.8])), [.45, -.24])
        np.testing.assert_allclose(sat.epsilon, [40.25, 40.25])
        np.testing.assert_allclose(sat.sigma, .98 * 9 + .2 * np.exp(-.5))
        self.assertEqual(sat.clipped, 1)

    def test_saturation_limits_state_correction(self):
        z = np.array([8., 0.])
        plain, p, _ = correct(self.x, self.p, self.landmark, z)
        limited, q, _ = correct(self.x, self.p, self.landmark, z,
                                saturation=InnovationSaturation())
        self.assertLess(abs(limited[0]), abs(plain[0]))
        np.testing.assert_allclose(p, q)
