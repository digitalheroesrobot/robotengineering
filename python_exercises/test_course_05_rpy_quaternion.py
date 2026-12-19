import math
import unittest

from course_05_rpy_quaternion import (
    normalize_quaternion,
    quaternion_conjugate,
    quaternion_dot,
    quaternion_multiply,
    quaternion_to_rpy,
    rpy_to_quaternion,
    same_orientation,
)


class TestRPYQuaternionConversions(unittest.TestCase):
    def test_identity(self):
        self.assertTrue(same_orientation(
            rpy_to_quaternion(0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))

    def test_pure_roll(self):
        q = rpy_to_quaternion(math.pi / 2, 0.0, 0.0)
        self.assertAlmostEqual(q[0], math.sqrt(0.5), places=9)
        self.assertAlmostEqual(q[3], math.sqrt(0.5), places=9)

    def test_pure_pitch(self):
        q = rpy_to_quaternion(0.0, math.pi / 2, 0.0)
        self.assertAlmostEqual(q[1], math.sqrt(0.5), places=9)
        self.assertAlmostEqual(q[3], math.sqrt(0.5), places=9)

    def test_positive_and_negative_yaw(self):
        positive = rpy_to_quaternion(0.0, 0.0, math.pi / 2)
        negative = rpy_to_quaternion(0.0, 0.0, -math.pi / 2)
        self.assertAlmostEqual(positive[2], math.sqrt(0.5), places=9)
        self.assertAlmostEqual(negative[2], -math.sqrt(0.5), places=9)

    def test_general_round_trip(self):
        original = (math.radians(30), math.radians(-20), math.radians(90))
        recovered = quaternion_to_rpy(rpy_to_quaternion(*original))
        for actual, expected in zip(recovered, original):
            self.assertAlmostEqual(actual, expected, places=9)

    def test_full_turn_is_identity_orientation(self):
        q0 = rpy_to_quaternion(0.0, 0.0, 0.0)
        q360 = rpy_to_quaternion(0.0, 0.0, 2 * math.pi)
        self.assertTrue(same_orientation(q0, q360))

    def test_q_and_negative_q_are_same_orientation(self):
        q = rpy_to_quaternion(0.2, -0.4, 0.7)
        self.assertTrue(same_orientation(q, tuple(-v for v in q)))

    def test_normalization(self):
        q = normalize_quaternion((0.2, 0.3, 0.1, 0.9))
        self.assertAlmostEqual(math.sqrt(sum(v*v for v in q)), 1.0)

    def test_zero_quaternion_rejected(self):
        with self.assertRaises(ValueError):
            normalize_quaternion((0.0, 0.0, 0.0, 0.0))

    def test_non_finite_values_rejected(self):
        with self.assertRaises(ValueError):
            rpy_to_quaternion(float("nan"), 0.0, 0.0)
        with self.assertRaises(ValueError):
            normalize_quaternion((0.0, 0.0, float("inf"), 1.0))

    def test_quaternion_inverse(self):
        q = rpy_to_quaternion(0.3, -0.2, 0.8)
        identity = quaternion_multiply(q, quaternion_conjugate(q))
        self.assertTrue(same_orientation(identity, (0.0, 0.0, 0.0, 1.0)))

    def test_rotation_order_matters(self):
        qx = rpy_to_quaternion(math.pi / 2, 0.0, 0.0)
        qy = rpy_to_quaternion(0.0, math.pi / 2, 0.0)
        pitch_after_roll = quaternion_multiply(qy, qx)
        roll_after_pitch = quaternion_multiply(qx, qy)
        self.assertFalse(same_orientation(pitch_after_roll, roll_after_pitch))

    def test_dot_product_is_sign_invariant_for_orientation(self):
        q = rpy_to_quaternion(0.1, 0.2, 0.3)
        self.assertAlmostEqual(abs(quaternion_dot(q, tuple(-v for v in q))), 1.0)


if __name__ == "__main__":
    unittest.main()
