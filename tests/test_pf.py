import unittest

import numpy as np

from mrclam.pf import ParticleFilter, systematic_indices


class ParticleTests(unittest.TestCase):
    def test_seed_replays_motion_and_zero_interval_preserves_rng(self):
        a, b = (ParticleFilter(np.zeros(3), 128, 7) for _ in range(2))
        a.predict(1., .1, 0.)
        for pf in (a, b):
            pf.predict(1., 7., .5)
        np.testing.assert_array_equal(a.states, b.states)
        self.assertTrue(np.all(np.abs(a.states[:, 2]) <= np.pi))
        self.assertGreater(np.std(a.states[:, 0]), .01)

    def test_posterior_retains_prior_and_wraps_bearing(self):
        pf = ParticleFilter(np.zeros(3), 2)
        pf.states[:] = [[0., 0., np.pi - .01], [.15, 0., np.pi - .01]]
        pf.weights[:] = [.6, .4]
        z = [2., np.pi - .01]
        for k in (1, 2):
            self.assertTrue(pf.correct(k, [2., 0.], z))
            ratio = (.4 / .6) * np.exp(-k / 2)
            np.testing.assert_allclose(pf.weights, np.array([1., ratio]) / (1 + ratio))
        self.assertEqual(pf.resamples, 0)

    def test_equivalent_angles_have_equal_likelihood(self):
        pf = ParticleFilter(np.zeros(3), 2)
        pf.states[:] = [[0., 0., np.pi - .01], [0., 0., -np.pi + .01]]
        pf.correct(0., [1., 0.], [1., np.pi])
        np.testing.assert_allclose(pf.weights, [.5, .5], atol=1e-12)
        self.assertAlmostEqual(pf.ess[-1], 2.)

    def test_underflow_resampling_and_snapshot(self):
        pf = ParticleFilter(np.zeros(3), 8)
        pf.states[:] = 0.
        pf.states[:, 0] = np.arange(8)
        pf.correct(1., [10., 0.], [1000., 0.])
        self.assertEqual(pf.resamples, 1)
        np.testing.assert_allclose(pf.ess, [1.])
        np.testing.assert_allclose(pf.weights, 1. / 8)
        np.testing.assert_array_equal(pf.snapshot.copies, [8, 0, 0, 0, 0, 0, 0, 0])
        np.testing.assert_allclose(pf.states, 0.)
        self.assertEqual(pf.snapshot.xy[-1, 0], 7.)

    def test_position_is_weighted_before_resampling(self):
        pf = ParticleFilter(np.zeros(3), 6)
        pf.states[:] = 0.
        pf.states[:, 0] = [0., .11, 2., 3., 4., 5.]
        pf.correct(.25, [8., 0.], [8., 0.])
        expected = .11 / (1 + np.exp(.5 * (.11 / .15)**2))
        self.assertEqual(pf.resamples, 1)
        pf.predict(0., 0., 0.)
        self.assertAlmostEqual(pf.position[0], expected)
        self.assertEqual(pf.snapshot.copies.sum(), 6)

    def test_systematic_counts_and_zero_weights(self):
        rng = np.random.default_rng(5)
        for _ in range(10):
            parents = systematic_indices(np.array([0., .25, .75, 0.]), rng)
            np.testing.assert_array_equal(parents, [1, 2, 2, 2])

    def test_no_valid_bearing_preserves_weights(self):
        pf = ParticleFilter(np.zeros(3), 16)
        pf.states[:] = 0.
        self.assertFalse(pf.correct(0., [0., 0.], [1., 1.]))
        self.assertEqual(pf.ess, [])
        np.testing.assert_allclose(pf.weights, 1. / 16)

    def test_invalid_parameters(self):
        for count, seed in ((1, 2), (10, -1)):
            with self.assertRaises(ValueError):
                ParticleFilter(np.zeros(3), count, seed)
