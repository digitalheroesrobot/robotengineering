import math
import unittest

from course_03_rpy_quaternion import (
    normalize_quaternion,
    quaternion_to_rpy,
    rpy_to_quaternion,
)


class TestRPYQuaternionConversions(unittest.TestCase):
    def test_zero_rotation(self):
        self.assertEqual(rpy_to_quaternion(0.0, 0.0, 0.0),
                         (0.0, 0.0, 0.0, 1.0))

    def test_yaw_90_degrees(self):
        q = rpy_to_quaternion(0.0, 0.0, math.pi / 2.0)
        self.assertAlmostEqual(q[0], 0.0, places=9)
        self.assertAlmostEqual(q[1], 0.0, places=9)
        self.assertAlmostEqual(q[2], math.sqrt(0.5), places=9)
        self.assertAlmostEqual(q[3], math.sqrt(0.5), places=9)

    def test_round_trip_general_orientation(self):
        original = (math.radians(30), math.radians(-20), math.radians(90))
        recovered = quaternion_to_rpy(rpy_to_quaternion(*original))
        for actual, expected in zip(recovered, original):
            self.assertAlmostEqual(actual, expected, places=9)

    def test_non_unit_quaternion_is_normalized(self):
        q = normalize_quaternion((0.2, 0.3, 0.1, 0.9))
        self.assertAlmostEqual(math.sqrt(sum(v * v for v in q)), 1.0)

    def test_zero_quaternion_is_rejected(self):
        with self.assertRaises(ValueError):
            normalize_quaternion((0.0, 0.0, 0.0, 0.0))

    def test_non_finite_rpy_is_rejected(self):
        with self.assertRaises(ValueError):
            rpy_to_quaternion(float("nan"), 0.0, 0.0)


if __name__ == "__main__":
    unittest.main()
