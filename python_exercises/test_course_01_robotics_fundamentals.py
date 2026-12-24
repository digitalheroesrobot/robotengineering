"""Unit tests for the introductory robotics fundamentals laboratory."""
import math
import unittest
import numpy as np

from course_01_robotics_fundamentals import (
    degrees_to_radians, dh_transform, fk_2r, ik_2r, invert_transform,
    jacobian_2r, make_transform, millimeters_to_meters, quintic_trajectory,
    rotation_x, rotation_y, rotation_z, transform_point, vector_cross,
    vector_dot,
)


class TestUnitsAndVectors(unittest.TestCase):
    def test_conversions(self):
        self.assertAlmostEqual(millimeters_to_meters(425), .425)
        self.assertAlmostEqual(degrees_to_radians(90), math.pi/2)

    def test_dot_cross(self):
        a, b = [1, 2, 0], [0, 1, 3]
        self.assertAlmostEqual(vector_dot(a, b), 2)
        np.testing.assert_allclose(vector_cross(a, b), [6, -3, 1])

    def test_invalid_vectors(self):
        with self.assertRaises(ValueError):
            vector_dot([1, 2], [1])
        with self.assertRaises(ValueError):
            vector_cross([1, 2], [1, 2])


class TestTransforms(unittest.TestCase):
    def test_rotation_invariants(self):
        R = rotation_x(.3) @ rotation_y(-.7) @ rotation_z(1.2)
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(R), 1., places=12)

    def test_noncommutativity(self):
        self.assertFalse(np.allclose(rotation_x(math.pi/2) @ rotation_z(math.pi/2),
                                     rotation_z(math.pi/2) @ rotation_x(math.pi/2)))

    def test_round_trip(self):
        T = make_transform(rotation_z(math.pi/2), [1, 0, 0])
        p = np.array([.1, .2, .3])
        np.testing.assert_allclose(transform_point(invert_transform(T), transform_point(T, p)), p, atol=1e-12)

    def test_reflection_rejected(self):
        with self.assertRaises(ValueError):
            make_transform(np.diag([1., 1., -1.]), [0, 0, 0])


class TestKinematics(unittest.TestCase):
    def setUp(self):
        self.L, self.q = [1., .8], np.deg2rad([30., 60.])

    def test_fk(self):
        np.testing.assert_allclose(fk_2r(self.q, self.L), [.8660254038, 1.3], atol=1e-9)

    def test_ik_fk(self):
        target = fk_2r(self.q, self.L)
        solutions = ik_2r(target, self.L)
        self.assertEqual(len(solutions), 2)
        for solution in solutions:
            np.testing.assert_allclose(fk_2r(solution, self.L), target, atol=1e-10)

    def test_unreachable(self):
        with self.assertRaises(ValueError):
            ik_2r([3., 0.], self.L)

    def test_jacobian_finite_difference(self):
        eps = 1e-7
        numerical = np.column_stack([
            (fk_2r(self.q + np.eye(2)[i]*eps, self.L) -
             fk_2r(self.q - np.eye(2)[i]*eps, self.L))/(2*eps)
            for i in range(2)
        ])
        np.testing.assert_allclose(jacobian_2r(self.q, self.L), numerical, atol=1e-8)


class TestDHAndTrajectory(unittest.TestCase):
    def test_dh_identity(self):
        np.testing.assert_allclose(dh_transform(0, 0, 0, 0), np.eye(4), atol=1e-12)

    def test_dh_translation(self):
        np.testing.assert_allclose(dh_transform(.4, 0, .2, 0)[:3, 3], [.4, 0, .2], atol=1e-12)

    def test_quintic_endpoints(self):
        t, q, qd, qdd = quintic_trajectory(0, 1, 2)
        self.assertEqual(len(t), 101)
        self.assertAlmostEqual(q[0], 0)
        self.assertAlmostEqual(q[-1], 1)
        np.testing.assert_allclose(qd[[0, -1]], 0, atol=1e-12)
        np.testing.assert_allclose(qdd[[0, -1]], 0, atol=1e-12)

    def test_invalid_trajectory(self):
        with self.assertRaises(ValueError):
            quintic_trajectory(0, 1, 0)


if __name__ == "__main__":
    unittest.main()
