"""Course 15 tests: redundant kinematics, null-space, and impedance."""
import unittest
import numpy as np

from course_08_redundant_motion_control import (
    CartesianImpedance1D, adjoint, damped_pseudoinverse, finite_difference_position_jacobian,
    fk_space, joint_limit_avoidance_gradient, make_seven_dof_teaching_arm,
    nullspace_projector, position_jacobian, redundant_position_ik,
    revolute_screw, singularity_margin_gradient, smallest_singular_value,
    space_jacobian, twist_exp,
)


class TestScrewTheory(unittest.TestCase):
    def test_revolute_screw_definition(self):
        S = revolute_screw([0, 0, 2], [1, 0, 0])
        np.testing.assert_allclose(S, [0, 0, 1, 0, -1, 0])

    def test_twist_exponential_zero_is_identity(self):
        S = revolute_screw([0, 0, 1], [0, 0, 0])
        np.testing.assert_allclose(twist_exp(S, 0), np.eye(4), atol=1e-12)

    def test_adjoint_identity(self):
        np.testing.assert_allclose(adjoint(np.eye(4)), np.eye(6))

    def test_space_jacobian_matches_position_finite_difference(self):
        S, M, _, _ = make_seven_dof_teaching_arm()
        q = np.array([0.2, -0.3, 0.4, 0.1, -0.2, 0.15, -0.1])
        analytic = position_jacobian(S, M, q)
        numeric = finite_difference_position_jacobian(S, M, q)
        np.testing.assert_allclose(analytic, numeric, atol=2e-6)


class TestRedundancy(unittest.TestCase):
    def test_nullspace_projector_annihilates_jacobian(self):
        rng = np.random.default_rng(4)
        J = rng.normal(size=(3, 7))
        N = nullspace_projector(J)
        np.testing.assert_allclose(J @ N, np.zeros((3, 7)), atol=1e-10)
        np.testing.assert_allclose(N @ N, N, atol=1e-10)

    def test_damped_pseudoinverse_has_expected_shape(self):
        J = np.ones((3, 7))
        self.assertEqual(damped_pseudoinverse(J).shape, (7, 3))

    def test_joint_limit_gradient_points_inward(self):
        q = np.array([0.9, -0.9])
        lo, hi = np.array([-1., -1.]), np.array([1., 1.])
        grad = joint_limit_avoidance_gradient(q, lo, hi, margin=0.01)
        self.assertLess(grad[0], 0)
        self.assertGreater(grad[1], 0)

    def test_joint_limit_gradient_rejects_margin_violation(self):
        with self.assertRaises(ValueError):
            joint_limit_avoidance_gradient([0.99], [-1], [1], margin=0.02)

    def test_singular_value_and_gradient(self):
        J = np.diag([3.0, 2.0, 0.5])
        self.assertAlmostEqual(smallest_singular_value(J), 0.5)
        grad = singularity_margin_gradient(lambda q: np.diag([3.0, 2.0, 0.5+q[0]]), [0.0])
        self.assertAlmostEqual(grad[0], 1.0, places=6)


class TestRedundantIK(unittest.TestCase):
    def test_seven_dof_position_ik_reaches_target(self):
        S, M, lo, hi = make_seven_dof_teaching_arm()
        q_goal = np.array([0.25, -0.35, 0.45, 0.2, -0.3, 0.25, -0.15])
        target = fk_space(S, M, q_goal)[:3, 3]
        result = redundant_position_ik(S, M, target, np.zeros(7), lo, hi)
        self.assertTrue(result["success"], result)
        self.assertLess(result["residual"], 1e-5)
        self.assertTrue(np.all(result["q"] > lo))
        self.assertTrue(np.all(result["q"] < hi))

    def test_ik_rejects_seed_outside_limits(self):
        S, M, lo, hi = make_seven_dof_teaching_arm()
        with self.assertRaises(ValueError):
            redundant_position_ik(S, M, [0.5, 0, 0.2], hi, lo, hi)


class TestImpedance(unittest.TestCase):
    def test_impedance_moves_toward_setpoint(self):
        model = CartesianImpedance1D(1.0, 10.0, 50.0)
        for _ in range(500):
            model.step(0.1, 0.0, 0.002)
        self.assertGreater(model.position, 0.08)
        self.assertLess(model.position, 0.12)

    def test_invalid_impedance_step(self):
        model = CartesianImpedance1D(1.0, 10.0, 50.0)
        with self.assertRaises(ValueError):
            model.step(0.1, 0.0, 0.0)


if __name__ == "__main__":
    unittest.main()
