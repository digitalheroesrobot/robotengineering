#!/usr/bin/env python3
"""RPY and quaternion examples for robotics students.

Convention: fixed-axis XYZ (extrinsic XYZ), equivalent to intrinsic ZYX.
Combined matrix: R = Rz(yaw) @ Ry(pitch) @ Rx(roll).
Quaternion order: (x, y, z, w), matching ROS geometry messages.
Conversion functions accept radians. Examples display degrees.
"""
import math
import random
from typing import Tuple

Quaternion = Tuple[float, float, float, float]
RPY = Tuple[float, float, float]


def normalize_quaternion(q: Quaternion) -> Quaternion:
    """Return a unit quaternion in (x, y, z, w) order."""
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise ValueError("Quaternion must contain four finite values.")
    norm = math.sqrt(sum(v * v for v in q))
    if norm <= 1e-12:
        raise ValueError("A zero-length quaternion has no orientation.")
    return tuple(v / norm for v in q)


def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert RPY radians to normalized quaternion (x, y, z, w)."""
    if not all(math.isfinite(v) for v in (roll, pitch, yaw)):
        raise ValueError("RPY angles must be finite.")
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return normalize_quaternion((
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ))


def quaternion_to_rpy(q: Quaternion) -> RPY:
    """Convert quaternion (x, y, z, w) to RPY radians."""
    x, y, z, w = normalize_quaternion(q)
    roll = math.atan2(2 * (w * x + y * z),
                      1 - 2 * (x * x + y * y))
    sin_pitch = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2 * (w * z + x * y),
                     1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def quaternion_multiply(a: Quaternion, b: Quaternion) -> Quaternion:
    """Hamilton product for (x, y, z, w) quaternions.

    This function composes active rotations with the convention that a*b
    applies b first and then a. Verify frame semantics at call sites.
    """
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return normalize_quaternion((
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ))


def quaternion_conjugate(q: Quaternion) -> Quaternion:
    """Inverse of a unit quaternion."""
    x, y, z, w = normalize_quaternion(q)
    return -x, -y, -z, w


def quaternion_dot(a: Quaternion, b: Quaternion) -> float:
    a = normalize_quaternion(a)
    b = normalize_quaternion(b)
    return sum(x * y for x, y in zip(a, b))


def same_orientation(a: Quaternion, b: Quaternion,
                     tolerance: float = 1e-9) -> bool:
    """Compare physical orientations, treating q and -q as equivalent."""
    return abs(quaternion_dot(a, b)) >= 1.0 - tolerance


def format_degrees(values: RPY) -> str:
    return "(" + ", ".join(f"{math.degrees(v):8.3f}" for v in values) + ")"


def show_case(label: str, rpy_degrees: RPY) -> Quaternion:
    rpy_radians = tuple(math.radians(v) for v in rpy_degrees)
    q = rpy_to_quaternion(*rpy_radians)
    recovered = quaternion_to_rpy(q)
    print(f"\n{label}")
    print(f"  Input RPY degrees : {rpy_degrees}")
    print("  Quaternion x,y,z,w: " + ", ".join(f"{v:+.6f}" for v in q))
    print(f"  Recovered RPY deg : {format_degrees(recovered)}")
    print(f"  Quaternion norm   : {math.sqrt(sum(v*v for v in q)):.9f}")
    return q


def run_examples() -> None:
    print("RPY / QUATERNION ORIENTATION EXAMPLES")
    print("Convention: fixed-axis XYZ (extrinsic), equivalent intrinsic ZYX")
    print("Quaternion component order: x, y, z, w")

    show_case("1. Identity orientation", (0.0, 0.0, 0.0))
    show_case("2. Pure positive roll", (90.0, 0.0, 0.0))
    show_case("3. Pure negative roll", (-45.0, 0.0, 0.0))
    show_case("4. Pure positive pitch", (0.0, 90.0, 0.0))
    show_case("5. Pure negative pitch", (0.0, -30.0, 0.0))
    q_yaw_90 = show_case("6. Pure positive yaw", (0.0, 0.0, 90.0))
    show_case("7. Pure negative yaw", (0.0, 0.0, -90.0))
    show_case("8. Combined RPY", (30.0, -20.0, 90.0))
    q_yaw_360 = show_case("9. Full 360-degree yaw", (0.0, 0.0, 360.0))
    q_identity = rpy_to_quaternion(0.0, 0.0, 0.0)
    print("\n10. Full-turn equivalence")
    print(f"  abs(dot(q_0, q_360)) = {abs(quaternion_dot(q_identity, q_yaw_360)):.9f}")
    print(f"  Same physical orientation: {same_orientation(q_identity, q_yaw_360)}")

    raw = (0.2, 0.3, 0.1, 0.9)
    normalized = normalize_quaternion(raw)
    print("\n11. Normalize a measured/calculated quaternion")
    print("  Original :", raw)
    print("  Normalized:", tuple(round(v, 6) for v in normalized))

    print("\n12. Degree/radian conversion")
    print(f"  90 degrees = {math.radians(90):.9f} radians")

    print("\n13. Quaternion sign equivalence")
    q = q_yaw_90
    minus_q = tuple(-v for v in q)
    print(f"  abs(dot(q, -q)) = {abs(quaternion_dot(q, minus_q)):.9f}")
    print(f"  Same orientation: {same_orientation(q, minus_q)}")

    print("\n14. Rotation composition is order-dependent")
    q_roll = rpy_to_quaternion(math.radians(90), 0.0, 0.0)
    q_pitch = rpy_to_quaternion(0.0, math.radians(90), 0.0)
    roll_then_pitch = quaternion_multiply(q_pitch, q_roll)
    pitch_then_roll = quaternion_multiply(q_roll, q_pitch)
    print("  Pitch after roll:", tuple(round(v, 6) for v in roll_then_pitch))
    print("  Roll after pitch:", tuple(round(v, 6) for v in pitch_then_roll))
    print("  Same orientation:", same_orientation(roll_then_pitch, pitch_then_roll))
    print("  Therefore, adding RPY triples is not general rotation composition.")

    print("\n15. Pitch near gimbal lock")
    for pitch_deg in (89.0, 89.9, 90.0, 90.1):
        q = rpy_to_quaternion(math.radians(20), math.radians(pitch_deg),
                              math.radians(35))
        recovered = quaternion_to_rpy(q)
        print(f"  Input pitch {pitch_deg:5.1f} deg -> recovered RPY {format_degrees(recovered)}")

    print("\n16. Random round-trip orientation checks")
    rng = random.Random(7)
    worst_dot_error = 0.0
    for _ in range(1000):
        roll = math.radians(rng.uniform(-180, 180))
        pitch = math.radians(rng.uniform(-89, 89))
        yaw = math.radians(rng.uniform(-180, 180))
        q1 = rpy_to_quaternion(roll, pitch, yaw)
        q2 = rpy_to_quaternion(*quaternion_to_rpy(q1))
        worst_dot_error = max(worst_dot_error, 1.0 - abs(quaternion_dot(q1, q2)))
    print(f"  Worst 1 - abs(dot(q_original, q_roundtrip)): {worst_dot_error:.3e}")


if __name__ == "__main__":
    run_examples()
