import unittest

import numpy as np

import vla_action_contract as contract


class TestVLAActionContract(unittest.TestCase):
    def setUp(self):
        self.workspace = contract.Workspace(
            lower_m=(-0.5, -0.5, 0.0),
            upper_m=(0.8, 0.5, 1.2),
        )
        self.limits = contract.ActionLimits(
            max_translation_step_m=0.10,
            max_rotation_step_rad=0.5,
            max_age_s=0.25,
        )
        self.proposal = contract.ActionProposal(
            robot_id="robot1",
            base_frame="robot1_base",
            tcp_frame="robot1_tcp",
            timestamp_s=10.0,
            position_m=(0.05, 0.0, 0.4),
            quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
        )

    def validate(self, proposal=None, **overrides):
        args = dict(
            expected_robot_id="robot1",
            expected_base_frame="robot1_base",
            expected_tcp_frame="robot1_tcp",
            current_position_m=(0.0, 0.0, 0.4),
            current_quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
            now_s=10.1,
            workspace=self.workspace,
            limits=self.limits,
        )
        args.update(overrides)
        return contract.validate_proposal(proposal or self.proposal, **args)

    def test_valid_proposal_is_accepted(self):
        result = self.validate()
        self.assertTrue(result.accepted)
        self.assertEqual(result.reason, "accepted")

    def test_robot_and_frame_mismatch_are_rejected(self):
        bad_robot = contract.ActionProposal(**{**self.proposal.__dict__, "robot_id": "robot2"})
        self.assertEqual(self.validate(bad_robot).reason, "robot_id_mismatch")
        bad_frame = contract.ActionProposal(**{**self.proposal.__dict__, "base_frame": "world"})
        self.assertEqual(self.validate(bad_frame).reason, "frame_mismatch")

    def test_stale_and_future_timestamps_are_rejected(self):
        self.assertEqual(self.validate(now_s=10.5).reason, "stale_proposal")
        self.assertEqual(self.validate(now_s=9.9).reason, "future_timestamp")

    def test_workspace_and_step_limits(self):
        outside = contract.ActionProposal(**{
            **self.proposal.__dict__, "position_m": (0.9, 0.0, 0.4)
        })
        self.assertEqual(self.validate(outside).reason, "outside_workspace")
        too_far = contract.ActionProposal(**{
            **self.proposal.__dict__, "position_m": (0.2, 0.0, 0.4)
        })
        self.assertEqual(self.validate(too_far).reason, "translation_step_exceeded")

    def test_quaternion_sign_equivalence(self):
        negative_identity = contract.ActionProposal(**{
            **self.proposal.__dict__, "quaternion_xyzw": (0.0, 0.0, 0.0, -1.0)
        })
        self.assertTrue(self.validate(negative_identity).accepted)

    def test_invalid_quaternion_and_nan_are_rejected(self):
        zero_quaternion = contract.ActionProposal(**{
            **self.proposal.__dict__, "quaternion_xyzw": (0.0, 0.0, 0.0, 0.0)
        })
        self.assertEqual(self.validate(zero_quaternion).reason, "invalid_quaternion")
        nan_position = contract.ActionProposal(**{
            **self.proposal.__dict__, "position_m": (np.nan, 0.0, 0.4)
        })
        self.assertEqual(self.validate(nan_position).reason, "invalid_proposal")

    def test_rotation_step_limit(self):
        quarter_turn = contract.ActionProposal(**{
            **self.proposal.__dict__,
            "quaternion_xyzw": (0.0, 0.0, np.sin(0.4), np.cos(0.4)),
        })
        self.assertEqual(self.validate(quarter_turn).reason, "rotation_step_exceeded")


if __name__ == "__main__":
    unittest.main()
