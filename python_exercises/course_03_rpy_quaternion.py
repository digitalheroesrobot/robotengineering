#!/usr/bin/env python3
"""Educational RPY <-> quaternion conversion example.

Convention: fixed-axis XYZ (extrinsic XYZ), equivalent to intrinsic ZYX.
Combined rotation: R = Rz(yaw) @ Ry(pitch) @ Rx(roll).
Quaternion order: (x, y, z, w), matching ROS geometry messages.
Angles passed to conversion functions are radians.
"""
import math
from typing import Tuple

Quaternion = Tuple[float, float, float, float]
RPY = Tuple[float, float, float]


def normalize_quaternion(q: Quaternion) -> Quaternion:
    """Return a unit quaternion in (x, y, z, w) order."""
    if len(q) != 4 or not all(math.isfinite(value) for value in q):
        raise ValueError("Quaternion must contain four finite values.")
    norm = math.sqrt(sum(value * value for value in q))
    if norm <= 1e-12:
        raise ValueError("A zero-length quaternion has no orientation.")
    return tuple(value / norm for value in q)


def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert RPY radians to a normalized quaternion (x, y, z, w)."""
    if not all(math.isfinite(value) for value in (roll, pitch, yaw)):
        raise ValueError("RPY angles must be finite.")
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    w = cr * cp * cy + sr * sp * sy
    return normalize_quaternion((x, y, z, w))


def quaternion_to_rpy(q: Quaternion) -> RPY:
    """Convert quaternion (x, y, z, w) to RPY radians.

    At pitch +/-90 degrees, Euler extraction is singular. Returned roll/yaw
    values are one valid representative and may differ from the input pair.
    """
    x, y, z, w = normalize_quaternion(q)
    roll = math.atan2(2.0 * (w * x + y * z),
                      1.0 - 2.0 * (x * x + y * y))
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sin_pitch)))
    yaw = math.atan2(2.0 * (w * z + x * y),
                     1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def main() -> None:
    roll_deg, pitch_deg, yaw_deg = 30.0, -20.0, 90.0
    rpy_rad = tuple(math.radians(a) for a in (roll_deg, pitch_deg, yaw_deg))
    q = rpy_to_quaternion(*rpy_rad)
    recovered_rad = quaternion_to_rpy(q)
    recovered_deg = tuple(math.degrees(a) for a in recovered_rad)

    print("Convention: fixed-axis XYZ / intrinsic ZYX")
    print("Input RPY (degrees):", (roll_deg, pitch_deg, yaw_deg))
    print("Quaternion (x, y, z, w):")
    print("  " + ", ".join(f"{value:.9f}" for value in q))
    print("Quaternion norm:", f"{math.sqrt(sum(v * v for v in q)):.9f}")
    print("Recovered RPY (degrees):")
    print("  " + ", ".join(f"{value:.6f}" for value in recovered_deg))
    print("\nNote: RPY values are not suitable for naive angle addition.")


if __name__ == "__main__":
    main()
