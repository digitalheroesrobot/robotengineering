"""Metrics for held-out Cartesian target proposals; no robot execution."""
from __future__ import annotations

import math
import torch


@torch.no_grad()
def evaluate_cartesian(model, loader, device="cpu"):
    model.eval()
    position_errors = []
    orientation_errors = []
    for batch in loader:
        image = batch["image"].to(device)
        tokens = batch["tokens"].to(device)
        state = batch["state"].to(device)
        prediction = model(image, tokens, state)
        predicted_position = prediction["position_delta_m"]
        target_position = batch["position_delta"].to(device)
        position_errors.extend(torch.linalg.vector_norm(
            predicted_position - target_position, dim=-1).cpu().tolist())
        predicted_q = torch.nn.functional.normalize(prediction["quaternion_xyzw"], dim=-1)
        target_q = torch.nn.functional.normalize(batch["quaternion"].to(device), dim=-1)
        dot = torch.sum(predicted_q * target_q, dim=-1).abs().clamp(0.0, 1.0)
        orientation_errors.extend((2.0 * torch.acos(dot) * (180.0 / math.pi)).cpu().tolist())
    if not position_errors:
        raise ValueError("evaluation loader produced no samples")
    p = torch.tensor(position_errors, dtype=torch.float64)
    r = torch.tensor(orientation_errors, dtype=torch.float64)
    return {
        "position_mae_mm": float(p.mean() * 1000.0),
        "position_rmse_mm": float(torch.sqrt(torch.mean(p * p)) * 1000.0),
        "orientation_mean_deg": float(r.mean()),
        "sample_count": len(position_errors),
    }
