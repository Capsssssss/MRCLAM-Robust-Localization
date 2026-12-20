import unittest

import numpy as np

from mrclam import filters, ukf


class UKFTests(unittest.TestCase):
    def test_points_recover_correlated_covariance_across_pi(self):
        x = np.array([1., -2., np.pi - .01])
        factor = np.array([[.3, 0., 0.], [-.1, .2, 0.], [.02, -.03, .14]])
        p = factor @ factor.T
        points = ukf.sigma_points(x, p)
        self.assertEqual(points.shape, (7, 3))
        self.assertLess(points[:, 2].min(), -2.)
        mean, recovered, _ = ukf.moments(points, np.zeros_like(p))
        np.testing.assert_allclose(mean, x, atol=1e-14)
        np.testing.assert_allclose(recovered, p, atol=1e-14)

    def test_nonlinear_mean_on_straight_line(self):
        std = .3
        p = np.diag([.01, .01, std**2])
        x, _ = ukf.predict(np.zeros(3), p, 2., 0., .5)
        # Four off-centre points travel one metre along x. Two are rotated.
        expected = (2 + np.cos(np.sqrt(3) * std)) / 3
        np.testing.assert_allclose(x, [expected, 0., 0.], atol=1e-14)

    def test_stationary_prediction_accumulates_process_noise(self):
        p = np.eye(3) * .01
        x = np.array([0., 1., np.pi - .01])
        mean, prior = ukf.predict(x, p, 0., .1, .2)
        np.testing.assert_allclose(mean, [0., 1., -np.pi + .01], atol=1e-14)
        np.testing.assert_allclose(prior, p + filters.PROCESS_RATE * .2, atol=1e-14)

    def test_bearing_wrap_and_equivalent_observations(self):
        x = np.array([0., 0., np.pi - .01])
        p = np.eye(3) * .01
        landmark = np.array([2., 0.])
        a, q, used = ukf.correct(x, p, landmark, [2., np.pi - .01])
        b, _, _ = ukf.correct(x, p, landmark, [2., -np.pi - .01])
        self.assertTrue(used)
        np.testing.assert_allclose(a, b, atol=1e-14)
        self.assertLess(abs(filters.wrap(a[2] - x[2])), .02)
        self.assertGreater(np.linalg.eigvalsh(q).min(), 0.)

    def test_zero_range_at_a_sigma_point(self):
        x = np.zeros(3)
        p = np.eye(3) / 3
        for landmark in (np.zeros(2), np.array([1., 0.])):
            _, _, used = ukf.correct(x, p, landmark, [0., 0.])
            self.assertFalse(used)

    def test_repeated_updates_reduce_position_error(self):
        x = np.array([.4, -.3, .1])
        p = np.eye(3) * .1
        for _ in range(25):
            for point in (np.array([3., 0.]), np.array([0., 3.])):
                z = [3., np.arctan2(point[1], point[0])]
                x, p, _ = ukf.correct(x, p, point, z)
                np.testing.assert_allclose(p, p.T, atol=1e-14)
                np.linalg.cholesky(p)
        self.assertLess(np.linalg.norm(x), .02)


class EKFLinearizationTests(unittest.TestCase):
    def test_covariances_match_central_differences(self):
        x = np.array([1., -2., .5])
        p = np.diag([.05, .08, .03])
        step = 1e-6

        def derivative(fun):
            return np.column_stack([(fun(x + d) - fun(x - d)) / (2 * step)
                                    for d in np.eye(3) * step])

        f = derivative(lambda a: filters.predict(a, p, .7, -.2, .4)[0])
        _, prior = filters.predict(x, p, .7, -.2, .4)
        np.testing.assert_allclose(prior, f @ p @ f.T + .4 * filters.PROCESS_RATE, atol=1e-9)

        landmark = np.array([4., 2.])

        def sensor(a):
            dx, dy = landmark - a[:2]
            return np.array([np.hypot(dx, dy), np.arctan2(dy, dx) - a[2]])

        h = derivative(sensor)
        s = h @ p @ h.T + filters.SENSOR_NOISE
        k = np.linalg.solve(s, h @ p).T
        residual = np.array([.05, -.1])
        y, q, _ = filters.correct(x, p, landmark, sensor(x) + residual)
        np.testing.assert_allclose(y, x + k @ residual, atol=1e-9)
        np.testing.assert_allclose(q, p - k @ s @ k.T, atol=1e-9)
