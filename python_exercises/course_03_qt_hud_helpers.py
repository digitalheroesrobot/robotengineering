"""Pure formatting helpers for the Course 3 Qt HUD exercises."""

import math


def clamp_percent(value: float) -> int:
    """Clamp a numeric progress value to the inclusive range 0..100."""
    if not math.isfinite(value):
        raise ValueError("progress must be finite")
    return max(0, min(100, round(value)))


def format_metric(value: float, unit: str, decimals: int = 1) -> str:
    """Format a finite metric for display; use '--' for unknown values."""
    if decimals < 0 or decimals > 6:
        raise ValueError("decimals must be between 0 and 6")
    if not math.isfinite(value):
        return "--"
    return f"{value:.{decimals}f} {unit}".strip()
