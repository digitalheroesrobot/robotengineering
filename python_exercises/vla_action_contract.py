"""Deterministic validation for a small VLA Cartesian action proposal.

This module deliberately does not call a robot, ROS, MoveIt, or a controller.
It validates a proposal's data contract and conservative geometric bounds.
IK, collision checking, and full-path planning belong in a separate adapter.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple
import numpy as np


@dataclass(frozen=True)
class Workspace:
    lower_m: Tuple[float, float, float]
    upper_m: Tuple[float, float, float]


@dataclass(frozen=True)
class ActionLimits:
    max_translation_step_m: float
    max_rotation_step_rad: float
    max_age_s: float


@dataclass(frozen=True)
class ActionProposal:
    robot_id: str
    base_frame: str
    tcp_frame: str
    timestamp_s: float
    position_m: Tuple[float, float, float]
    quaternion_xyzw: Tuple[float, float, float, float]
    phase: str = "move"


@dataclass(frozen=True)
class ValidationResult:
    accepted: bool
    reason: str


def _finite_vector(values, length: int, name: str) -> np.ndarray:
    array = np.asarray(values, dtype=float)
    if array.shape != (length,) or not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must contain {length} finite values")
    return array


def validate_proposal(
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
) -> ValidationResult:
    """Validate metadata, freshness, pose representation, and bounded step.

    The current and target orientations use xyzw quaternions. Quaternion
    sign is ignored when measuring the shortest angular distance.
    """
    try:
        if not isinstance(proposal, ActionProposal):
            return ValidationResult(False, "proposal_type")
        if not proposal.robot_id or proposal.robot_id != expected_robot_id:
            return ValidationResult(False, "robot_id_mismatch")
        if proposal.base_frame != expected_base_frame or proposal.tcp_frame != expected_tcp_frame:
            return ValidationResult(False, "frame_mismatch")
        if proposal.phase not in {"move", "stop"}:
            return ValidationResult(False, "invalid_phase")

        scalars = np.asarray([proposal.timestamp_s, now_s], dtype=float)
        if not np.all(np.isfinite(scalars)):
            return ValidationResult(False, "invalid_timestamp")
        if not np.isfinite(limits.max_age_s) or limits.max_age_s < 0:
            return ValidationResult(False, "invalid_age_limit")
        age = float(now_s - proposal.timestamp_s)
        if age < 0:
            return ValidationResult(False, "future_timestamp")
        if age > limits.max_age_s:
            return ValidationResult(False, "stale_proposal")

        target = _finite_vector(proposal.position_m, 3, "position_m")
        current = _finite_vector(current_position_m, 3, "current_position_m")
        q_target = _finite_vector(proposal.quaternion_xyzw, 4, "quaternion_xyzw")
        q_current = _finite_vector(current_quaternion_xyzw, 4, "current_quaternion_xyzw")

        lower = _finite_vector(workspace.lower_m, 3, "workspace.lower_m")
        upper = _finite_vector(workspace.upper_m, 3, "workspace.upper_m")
        if np.any(lower >= upper):
            return ValidationResult(False, "invalid_workspace")
        if np.any(target < lower) or np.any(target > upper):
            return ValidationResult(False, "outside_workspace")

        if not np.isfinite(limits.max_translation_step_m) or limits.max_translation_step_m < 0:
            return ValidationResult(False, "invalid_translation_limit")
        if not np.isfinite(limits.max_rotation_step_rad) or not 0 <= limits.max_rotation_step_rad <= np.pi:
            return ValidationResult(False, "invalid_rotation_limit")

        target_norm = float(np.linalg.norm(q_target))
        current_norm = float(np.linalg.norm(q_current))
        if target_norm < 1e-8 or current_norm < 1e-8:
            return ValidationResult(False, "invalid_quaternion")
        q_target /= target_norm
        q_current /= current_norm

        translation = float(np.linalg.norm(target - current))
        if translation > limits.max_translation_step_m:
            return ValidationResult(False, "translation_step_exceeded")

        # q and -q represent the same rotation.
        dot = float(np.clip(abs(np.dot(q_target, q_current)), 0.0, 1.0))
        rotation = 2.0 * float(np.arccos(dot))
        if rotation > limits.max_rotation_step_rad:
            return ValidationResult(False, "rotation_step_exceeded")

        return ValidationResult(True, "accepted")
    except (TypeError, ValueError, OverflowError):
        return ValidationResult(False, "invalid_proposal")
