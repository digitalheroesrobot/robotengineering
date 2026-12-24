"""Convert a model prediction into a typed proposal without bypassing validation."""
from __future__ import annotations

import math
from vla_action_contract import ActionProposal


def proposal_from_prediction(
    *,
    robot_id: str,
    base_frame: str,
    tcp_frame: str,
    timestamp_s: float,
    current_position_m,
    predicted_position_delta_m,
    predicted_quaternion_xyzw,
    predicted_phase: int = 1,
) -> ActionProposal:
    """Compose relative translation with measured TCP position.

    This function deliberately does not clamp values or declare the proposal safe.
    The deterministic action contract must still check freshness, workspace, and
    configured translation/rotation bounds; IK and full-path validation follow.
    """
    current = tuple(float(value) for value in current_position_m)
    delta = tuple(float(value) for value in predicted_position_delta_m)
    quaternion = tuple(float(value) for value in predicted_quaternion_xyzw)
    if len(current) != 3 or len(delta) != 3 or len(quaternion) != 4:
        raise ValueError("expected position vectors of length 3 and quaternion length 4")
    values = current + delta + quaternion + (float(timestamp_s),)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("prediction and metadata must be finite")
    if predicted_phase not in (0, 1):
        raise ValueError("predicted_phase must be 0 (stop) or 1 (continue)")
    target = tuple(current[i] + delta[i] for i in range(3))
    return ActionProposal(
        robot_id=robot_id,
        base_frame=base_frame,
        tcp_frame=tcp_frame,
        timestamp_s=float(timestamp_s),
        position_m=target,
        quaternion_xyzw=quaternion,
        phase="stop" if predicted_phase == 0 else "move",
    )
