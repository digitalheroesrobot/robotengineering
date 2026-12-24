"""Adapter boundary: a learned proposal must pass deterministic checks before planning.

The injected callbacks must be backed by the actual robot model/planning scene in a
separate integration. This module never publishes ROS or vendor-controller commands.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

from vla_action_contract import (
    ActionProposal, ActionLimits, Workspace, validate_proposal,
)


@dataclass(frozen=True)
class GateResult:
    accepted: bool
    reason: str
    plan: object | None = None


def validate_and_plan(
    proposal: ActionProposal,
    *,
    expected_robot_id: str,
    expected_base_frame: str,
    expected_tcp_frame: str,
    current_position_m,
    current_quaternion_xyzw,
    now_s: float,
    workspace: Workspace,
    limits: ActionLimits,
    solve_ik: Callable[[ActionProposal], object | None],
    check_endpoint: Callable[[object], bool],
    plan_full_path: Callable[[object], object | None],
    validate_full_path: Callable[[object], bool],
) -> GateResult:
    """Fail closed at every stage; a valid endpoint is not proof of a safe path."""
    contract = validate_proposal(
        proposal,
        expected_robot_id=expected_robot_id,
        expected_base_frame=expected_base_frame,
        expected_tcp_frame=expected_tcp_frame,
        current_position_m=current_position_m,
        current_quaternion_xyzw=current_quaternion_xyzw,
        now_s=now_s,
        workspace=workspace,
        limits=limits,
    )
    if not contract.accepted:
        return GateResult(False, f"contract:{contract.reason}")
    if proposal.phase == "stop":
        return GateResult(True, "stop_requested")
    try:
        solution = solve_ik(proposal)
        if solution is None:
            return GateResult(False, "ik_failed")
        if not check_endpoint(solution):
            return GateResult(False, "endpoint_invalid")
        plan = plan_full_path(solution)
        if plan is None:
            return GateResult(False, "planning_failed")
        if not validate_full_path(plan):
            return GateResult(False, "full_path_invalid")
        return GateResult(True, "validated_for_simulation", plan)
    except Exception as exc:
        return GateResult(False, f"validation_exception:{type(exc).__name__}")


def execute_in_simulation(plan: object, simulator_execute: Callable[[object], bool]) -> GateResult:
    """Only invokes a caller-supplied simulation executor, never a hardware driver."""
    try:
        if simulator_execute(plan):
            return GateResult(True, "simulation_execution_complete", plan)
        return GateResult(False, "simulation_execution_failed")
    except Exception as exc:
        return GateResult(False, f"simulation_exception:{type(exc).__name__}")
