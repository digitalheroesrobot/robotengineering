import unittest

from vla_inference_adapter import proposal_from_prediction


class TestVLAInferenceAdapter(unittest.TestCase):
    def test_composes_relative_position_with_measured_tcp(self):
        proposal = proposal_from_prediction(
            robot_id="robot1", base_frame="base", tcp_frame="tcp",
            timestamp_s=2.0, current_position_m=(0.1, 0.2, 0.3),
            predicted_position_delta_m=(0.01, -0.02, 0.03),
            predicted_quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
        )
        for actual, expected in zip(proposal.position_m, (0.11, 0.18, 0.33)):\n            self.assertAlmostEqual(actual, expected)
        self.assertEqual(proposal.base_frame, "base")

    def test_phase_mapping_and_validation(self):
        stop = proposal_from_prediction(
            robot_id="r", base_frame="b", tcp_frame="t", timestamp_s=1.0,
            current_position_m=(0, 0, 0), predicted_position_delta_m=(0, 0, 0),
            predicted_quaternion_xyzw=(0, 0, 0, 1), predicted_phase=0)
        self.assertEqual(stop.phase, "stop")
        move = proposal_from_prediction(
            robot_id="r", base_frame="b", tcp_frame="t", timestamp_s=1.0,
            current_position_m=(0, 0, 0), predicted_position_delta_m=(0, 0, 0),
            predicted_quaternion_xyzw=(0, 0, 0, 1), predicted_phase=1)
        self.assertEqual(move.phase, "move")
        with self.assertRaises(ValueError):
            proposal_from_prediction(
                robot_id="r", base_frame="b", tcp_frame="t", timestamp_s=1.0,
                current_position_m=(0, 0, 0), predicted_position_delta_m=(0, 0, 0),
                predicted_quaternion_xyzw=(0, 0, 0, 1), predicted_phase=2)

    def test_rejects_non_finite_prediction(self):
        with self.assertRaises(ValueError):
            proposal_from_prediction(
                robot_id="r", base_frame="b", tcp_frame="t", timestamp_s=1.0,
                current_position_m=(0, 0, 0), predicted_position_delta_m=(float("nan"), 0, 0),
                predicted_quaternion_xyzw=(0, 0, 0, 1),
            )


if __name__ == "__main__":
    unittest.main()
