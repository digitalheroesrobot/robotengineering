"""Executable tests and answer checks for Advanced Robotics Engineering."""
import unittest
import numpy as np

from course_07_advanced_algorithms import (
    FilteredPID, ScalarKalman, damped_least_squares_ik,
    evaluate_polynomial_trajectory, finite_difference_jacobian, fk_2r,
    jacobian_2r, manipulability, point_segment_distance, quintic_coefficients,
    rigid_transform_kabsch, rrt_2d, segment_intersects_circle,
    trapezoidal_profile,
)


class TestJacobianAndIK(unittest.TestCase):
    def test_finite_difference_matches_analytic(self):
        q = np.array([0.4, -0.7])
        numeric = finite_difference_jacobian(fk_2r, q)
        np.testing.assert_allclose(numeric, jacobian_2r(q), atol=1e-8)

    def test_dls_converges(self):
        target = fk_2r([0.7, -0.9])
        result = damped_least_squares_ik(target, [0.2, -0.3])
        self.assertTrue(result["success"])
        self.assertLess(result["residual"], 1e-8)
        np.testing.assert_allclose(fk_2r(result["q"]), target, atol=1e-8)

    def test_dls_reports_iteration_limit(self):
        result = damped_least_squares_ik([1.0, 0.8], [0.0, 0.0], max_iterations=1)
        self.assertFalse(result["success"])

    def test_singularity_manipulability(self):
        self.assertAlmostEqual(manipulability([0.2, 0.0]), 0.0, places=7)
        self.assertGreater(manipulability([0.2, 0.8]), 0.1)


class TestTrajectoryAlgorithms(unittest.TestCase):
    def test_trapezoidal_profile_endpoints(self):
        p = trapezoidal_profile(1.0, 0.6, 1.2)
        self.assertAlmostEqual(p["position"][0], 0)
        self.assertAlmostEqual(p["position"][-1], 1)
        self.assertAlmostEqual(p["velocity"][0], 0)
        self.assertAlmostEqual(p["velocity"][-1], 0)
        self.assertLessEqual(np.max(p["velocity"]), 0.6+1e-12)

    def test_triangular_profile(self):
        p = trapezoidal_profile(0.1, 10.0, 2.0)
        self.assertAlmostEqual(p["cruise_time"], 0.0)
        self.assertAlmostEqual(p["position"][-1], 0.1)

    def test_quintic_boundary_conditions(self):
        c = quintic_coefficients(0, 1, 0, 0, 0, 0, 2)
        q, qd, qdd = evaluate_polynomial_trajectory(c, np.array([0., 2.]))
        np.testing.assert_allclose(q, [0, 1], atol=1e-10)
        np.testing.assert_allclose(qd, [0, 0], atol=1e-10)
        np.testing.assert_allclose(qdd, [0, 0], atol=1e-10)


class TestCollisionAndPlanning(unittest.TestCase):
    def test_point_segment_distance(self):
        self.assertAlmostEqual(point_segment_distance([0.5, 1], [0, 0], [1, 0]), 1)

    def test_segment_circle_collision(self):
        self.assertTrue(segment_intersects_circle([0, 0], [1, 0], [0.5, 0.1], 0.2))
        self.assertFalse(segment_intersects_circle([0, 0], [1, 0], [0.5, 0.5], 0.2))

    def test_rrt_path_avoids_obstacle(self):
        obstacle = (np.array([0.5, 0.5]), 0.18)
        path = rrt_2d([0.1, 0.1], [0.9, 0.9], ((0, 1), (0, 1)), [(obstacle[0], obstacle[1])], seed=7)
        self.assertIsNotNone(path)
        for a, b in zip(path, path[1:]):
            self.assertFalse(segment_intersects_circle(a, b, obstacle[0], obstacle[1]))

    def test_rrt_rejects_invalid_start(self):
        with self.assertRaises(ValueError):
            rrt_2d([0.5, 0.5], [0.9, 0.9], ((0, 1), (0, 1)), [([0.5, 0.5], 0.2)])


class TestRegistrationAndEstimation(unittest.TestCase):
    def test_kabsch_recovers_transform(self):
        P = np.array([[0,0,0], [1,0,0], [0,1,0], [0,0,1], [1,1,1]], float)
        a = 0.6
        R0 = np.array([[np.cos(a), -np.sin(a), 0],
                       [np.sin(a), np.cos(a), 0], [0,0,1]])
        t0 = np.array([0.2, -0.4, 0.7])
        Q = (R0@P.T).T+t0
        R, t, rms = rigid_transform_kabsch(P, Q)
        np.testing.assert_allclose(R, R0, atol=1e-10)
        np.testing.assert_allclose(t, t0, atol=1e-10)
        self.assertLess(rms, 1e-10)

    def test_kabsch_rejects_bad_shape(self):
        with self.assertRaises(ValueError):
            rigid_transform_kabsch([[0,0], [1,0], [0,1]], [[0,0], [1,0], [0,1]])

    def test_scalar_kalman_moves_toward_measurement(self):
        kf = ScalarKalman(0, 1, 0.01, 0.1)
        result = kf.update(1)
        self.assertGreater(result["estimate"], 0)
        self.assertLess(result["estimate"], 1)
        self.assertLess(result["variance"], 1)

    def test_kalman_rejects_invalid_variance(self):
        with self.assertRaises(ValueError):
            ScalarKalman(0, -1, 0.1, 0.2)

    def test_filtered_pid_saturates(self):
        pid = FilteredPID(10, 5, 0, output_min=-1, output_max=1)
        for _ in range(20):
            out = pid.update(10, 0, 0.01)
        self.assertEqual(out, 1)
        self.assertLessEqual(abs(pid.integral), pid.integral_limit)


if __name__ == "__main__":
    unittest.main()
