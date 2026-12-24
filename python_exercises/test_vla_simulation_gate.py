import unittest

from vla_action_contract import ActionProposal, ActionLimits, Workspace
from vla_simulation_gate import validate_and_plan, execute_in_simulation


class TestVLASimulationGate(unittest.TestCase):
    def setUp(self):
        self.proposal = ActionProposal("r1", "base", "tcp", 10.0,
                                       (0.05, 0.0, 0.4), (0.0, 0.0, 0.0, 1.0))
        self.args = dict(
            expected_robot_id="r1", expected_base_frame="base", expected_tcp_frame="tcp",
            current_position_m=(0.0, 0.0, 0.4),
            current_quaternion_xyzw=(0.0, 0.0, 0.0, 1.0), now_s=10.1,
            workspace=Workspace((-0.5, -0.5, 0.0), (0.8, 0.5, 1.2)),
            limits=ActionLimits(0.1, 0.5, 0.25),
            solve_ik=lambda proposal: {"joints": [0.0] * 6},
            check_endpoint=lambda solution: True,
            plan_full_path=lambda solution: {"trajectory": [0, 1]},
            validate_full_path=lambda plan: True,
        )

    def test_validates_complete_pipeline(self):
        result = validate_and_plan(self.proposal, **self.args)
        self.assertTrue(result.accepted)
        self.assertEqual(result.reason, "validated_for_simulation")

    def test_rejects_invalid_full_path(self):
        args = dict(self.args, validate_full_path=lambda plan: False)
        result = validate_and_plan(self.proposal, **args)
        self.assertFalse(result.accepted)
        self.assertEqual(result.reason, "full_path_invalid")

    def test_rejects_ik_and_endpoint_failures(self):
        args = dict(self.args, solve_ik=lambda proposal: None)
        self.assertEqual(validate_and_plan(self.proposal, **args).reason, "ik_failed")
        args = dict(self.args, check_endpoint=lambda solution: False)
        self.assertEqual(validate_and_plan(self.proposal, **args).reason, "endpoint_invalid")

    def test_stop_phase_does_not_enter_ik_or_planning(self):
        stop = ActionProposal("r1", "base", "tcp", 10.0,
                              (0.0, 0.0, 0.4), (0.0, 0.0, 0.0, 1.0), phase="stop")
        args = dict(self.args, solve_ik=lambda proposal: self.fail("IK must not run for stop"))
        result = validate_and_plan(stop, **args)
        self.assertTrue(result.accepted)
        self.assertEqual(result.reason, "stop_requested")

    def test_exceptions_fail_closed_and_simulator_only(self):
        args = dict(self.args, plan_full_path=lambda solution: (_ for _ in ()).throw(RuntimeError()))
        self.assertEqual(validate_and_plan(self.proposal, **args).reason, "validation_exception:RuntimeError")
        self.assertTrue(execute_in_simulation("plan", lambda plan: True).accepted)
        self.assertFalse(execute_in_simulation("plan", lambda plan: False).accepted)


if __name__ == "__main__":
    unittest.main()
