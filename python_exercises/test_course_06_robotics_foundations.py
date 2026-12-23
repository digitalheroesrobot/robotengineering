"""Executable answer checks for the robotics foundations course."""
import math
import unittest
import numpy as np

from course_06_robotics_foundations import (
    PID, TwoLinkParameters, astar, back_project_depth_pixel, fk_2r,
    fuse_scalar_measurements, ik_2r, invert_transform, jacobian_2r,
    make_transform, quintic_trajectory, rotation_z, transform_point,
    two_link_dynamics,
)


class TestTransforms(unittest.TestCase):
    def test_round_trip(self):
        T = make_transform(rotation_z(math.pi/2), [1, 2, 0.5])
        p = np.array([0.2, -0.1, 0.3])
        np.testing.assert_allclose(transform_point(invert_transform(T), transform_point(T, p)), p, atol=1e-12)

    def test_reflection_rejected(self):
        with self.assertRaises(ValueError):
            make_transform(np.diag([1., 1., -1.]), np.zeros(3))


class TestKinematics(unittest.TestCase):
    def setUp(self):
        self.L, self.q = [1.0, 0.8], np.deg2rad([30, 60])

    def test_ik_fk_consistency(self):
        target = fk_2r(self.q, self.L)
        sols = ik_2r(target, self.L)
        self.assertEqual(len(sols), 2)
        for q in sols:
            np.testing.assert_allclose(fk_2r(q, self.L), target, atol=1e-10)

    def test_unreachable_target(self):
        with self.assertRaises(ValueError):
            ik_2r([3, 0], self.L)

    def test_fully_extended_arm_singular(self):
        self.assertAlmostEqual(np.linalg.det(jacobian_2r([0.2, 0.0], self.L)), 0.0, places=12)


class TestTrajectoryAndControl(unittest.TestCase):
    def test_quintic_endpoints(self):
        _, q, qd, qdd = quintic_trajectory(0, 1, 2)
        self.assertAlmostEqual(q[0], 0)
        self.assertAlmostEqual(q[-1], 1)
        np.testing.assert_allclose(qd[[0, -1]], 0, atol=1e-12)
        np.testing.assert_allclose(qdd[[0, -1]], 0, atol=1e-12)

    def test_pid_integral_clamp(self):
        pid = PID(1, 1, 0, integral_limit=0.25)
        for _ in range(100):
            pid.update(10, 0, 0.1)
        self.assertAlmostEqual(pid.integral, 0.25)

    def test_invalid_dt(self):
        with self.assertRaises(ValueError):
            PID(1, 0, 0).update(1, 0, 0)


class TestDynamics(unittest.TestCase):
    def test_finite_acceleration(self):
        result = two_link_dynamics([0.3, 0.5], [0.1, -0.2], [2, 1])
        self.assertEqual(result.shape, (2,))
        self.assertTrue(np.all(np.isfinite(result)))

    def test_gravity_compensation(self):
        p = TwoLinkParameters()
        q1, q2 = 0.3, 0.5
        g1 = (p.m1*p.lc1+p.m2*p.l1)*p.gravity*math.cos(q1)+p.m2*p.lc2*p.gravity*math.cos(q1+q2)
        g2 = p.m2*p.lc2*p.gravity*math.cos(q1+q2)
        np.testing.assert_allclose(two_link_dynamics([q1, q2], [0, 0], [g1, g2], p), [0, 0], atol=1e-10)


class TestPlanningAndPerception(unittest.TestCase):
    def test_astar_avoids_blocked_cells(self):
        grid = np.zeros((7, 9), int)
        grid[2:6, 4] = 1
        path = astar(grid, (0, 0), (6, 8))
        self.assertTrue(path)
        self.assertEqual(path[0], (0, 0))
        self.assertEqual(path[-1], (6, 8))
        for cell in path:
            self.assertEqual(grid[cell], 0)
        for a, b in zip(path, path[1:]):
            self.assertEqual(abs(a[0]-b[0])+abs(a[1]-b[1]), 1)

    def test_depth_back_projection(self):
        np.testing.assert_allclose(back_project_depth_pixel(400, 300, 1.2, 600, 600, 320, 240), [0.16, 0.12, 1.2])

    def test_weighted_fusion(self):
        estimate, variance = fuse_scalar_measurements([10, 14], [1, 4])
        self.assertAlmostEqual(estimate, 10.8)
        self.assertAlmostEqual(variance, 0.8)

    def test_invalid_variance(self):
        with self.assertRaises(ValueError):
            fuse_scalar_measurements([1, 2], [1, 0])


if __name__ == "__main__":
    unittest.main()
