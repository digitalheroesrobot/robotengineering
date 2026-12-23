import unittest
import numpy as np
from course_09_robot_dynamics import (
    computed_torque, coriolis_matrix, forward_dynamics, gravity_compensation,
    gravity_vector, identify_joint_drive_parameters, inverse_dynamics_lagrange,
    inverse_dynamics_newton_euler_2r, mass_matrix, mpc_double_integrator_step,
    operational_space_inertia, planar_jacobian, simulate_computed_torque,
    wrench_to_joint_torque,
)


class TestDynamics(unittest.TestCase):
    def setUp(self):
        self.q = np.array([0.4, -0.7])
        self.qd = np.array([0.2, -0.1])
        self.qdd = np.array([0.5, 0.3])

    def test_mass_matrix_symmetric_positive_definite(self):
        M = mass_matrix(self.q)
        np.testing.assert_allclose(M, M.T, atol=1e-12)
        self.assertTrue(np.all(np.linalg.eigvalsh(M) > 0))

    def test_mass_matrix_configuration_dependent(self):
        self.assertFalse(np.allclose(mass_matrix([0, 0]), mass_matrix([0, np.pi])))

    def test_coriolis_zero_at_rest(self):
        np.testing.assert_allclose(coriolis_matrix(self.q, [0, 0]), np.zeros((2, 2)))

    def test_gravity_compensation(self):
        np.testing.assert_allclose(gravity_compensation(self.q), gravity_vector(self.q))

    def test_lagrange_equals_newton_euler(self):
        a = inverse_dynamics_lagrange(self.q, self.qd, self.qdd)
        b = inverse_dynamics_newton_euler_2r(self.q, self.qd, self.qdd)
        np.testing.assert_allclose(a, b, atol=1e-9)

    def test_forward_inverse_consistency(self):
        tau = inverse_dynamics_lagrange(self.q, self.qd, self.qdd)
        np.testing.assert_allclose(forward_dynamics(self.q, self.qd, tau), self.qdd, atol=1e-10)

    def test_invalid_parameter_rejected(self):
        with self.assertRaises(ValueError):
            mass_matrix(self.q, {"l1": -1})

    def test_computed_torque_finite(self):
        tau = computed_torque([0, 0], [0, 0], [0.2, -0.1], [0, 0], [0, 0])
        self.assertTrue(np.all(np.isfinite(tau)))

    def test_computed_torque_simulation_tracks(self):
        history = simulate_computed_torque([0.2, -0.4], [0, 0], [0.5, -0.8],
                                           duration=1.2, dt=0.002)
        self.assertLess(np.linalg.norm(history[-1][1]-[0.5, -0.8]), 0.02)

    def test_operational_inertia_symmetric_positive(self):
        q = [0.5, -0.8]
        value = operational_space_inertia(mass_matrix(q), planar_jacobian(q))
        np.testing.assert_allclose(value, value.T, atol=1e-10)
        self.assertTrue(np.all(np.linalg.eigvalsh(value) > 0))

    def test_operational_inertia_rejects_singular_jacobian(self):
        with self.assertRaises(ValueError):
            operational_space_inertia(np.eye(2), [[1, 0], [2, 0]])

    def test_virtual_work_mapping(self):
        result = wrench_to_joint_torque([[1, 0.2], [0, 1]], [3, 4])
        np.testing.assert_allclose(result, [3, 4.6])

    def test_mpc_respects_input_bound(self):
        u, predicted, sequence = mpc_double_integrator_step(
            [0, 0], [1, 0], max_acceleration=0.5, horizon=8
        )
        self.assertLessEqual(abs(u), 0.5+1e-12)
        self.assertTrue(np.all(np.abs(sequence) <= 0.5+1e-12))
        self.assertEqual(predicted.shape, (8, 2))

    def test_parameter_identification_recovers_coefficients(self):
        rng = np.random.default_rng(3)
        qd, qdd = rng.uniform(-2, 2, 500), rng.uniform(-3, 3, 500)
        truth = np.array([0.42, 0.08, 0.025])
        tau = truth[0]*qdd+truth[1]*qd+truth[2]*np.tanh(qd/1e-3)
        estimate, residual = identify_joint_drive_parameters(qd, qdd, tau)
        np.testing.assert_allclose(estimate, truth, atol=1e-8)
        self.assertLess(residual, 1e-8)

    def test_identification_rejects_unexcited_data(self):
        with self.assertRaises(ValueError):
            identify_joint_drive_parameters(np.ones(10), np.ones(10), np.ones(10))


if __name__ == "__main__":
    unittest.main()
