"""Dependency-light JSONL dataset loader for the from-scratch VLA course.

Each manifest line describes one synchronized observation/action training sample.
Images are stored as paths relative to the dataset root. Pose units are metres and
quaternions use xyzw order. No robot commands are issued by this module.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Iterable, Optional


SCHEMA_VERSION = 1
_REQUIRED = {
    "schema_version", "episode_id", "frame_id", "timestamp_s", "image",
    "instruction", "robot_id", "base_frame", "tcp_frame", "joint_positions_rad",
    "current_tcp_position_m", "current_tcp_quaternion_xyzw",
    "target_tcp_position_m", "target_tcp_quaternion_xyzw",
    "calibration_id", "target_phase",
}


class DatasetValidationError(ValueError):
    """Raised when a manifest record violates the documented dataset contract."""


@dataclass(frozen=True)
class VLARow:
    schema_version: int
    episode_id: str
    frame_id: str
    timestamp_s: float
    image: str
    instruction: str
    robot_id: str
    base_frame: str
    tcp_frame: str
    joint_positions_rad: tuple[float, ...]
    current_tcp_position_m: tuple[float, float, float]
    current_tcp_quaternion_xyzw: tuple[float, float, float, float]
    target_tcp_position_m: tuple[float, float, float]
    target_tcp_quaternion_xyzw: tuple[float, float, float, float]
    calibration_id: str
    target_phase: int


def _finite_vector(value: Any, length: Optional[int], field: str) -> tuple[float, ...]:
    if not isinstance(value, list) or (length is not None and len(value) != length):
        expected = "a non-empty list" if length is None else f"a list of {length} numbers"
        raise DatasetValidationError(f"{field} must be {expected}")
    if not value or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in value):
        raise DatasetValidationError(f"{field} must contain finite numbers")
    return tuple(float(x) for x in value)


def parse_record(record: Any) -> VLARow:
    if not isinstance(record, dict):
        raise DatasetValidationError("each JSONL record must be an object")
    missing = sorted(_REQUIRED - record.keys())
    if missing:
        raise DatasetValidationError(f"missing required fields: {', '.join(missing)}")
    if isinstance(record["schema_version"], bool) or record["schema_version"] != SCHEMA_VERSION:
        raise DatasetValidationError(f"unsupported schema_version: {record['schema_version']!r}")
    string_fields = ("episode_id", "frame_id", "image", "instruction", "robot_id",
                     "base_frame", "tcp_frame", "calibration_id")
    for field in string_fields:
        if not isinstance(record[field], str) or not record[field].strip():
            raise DatasetValidationError(f"{field} must be a non-empty string")
    timestamp = record["timestamp_s"]
    if isinstance(timestamp, bool) or not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp) or timestamp < 0:
        raise DatasetValidationError("timestamp_s must be a finite non-negative number")
    joints = _finite_vector(record["joint_positions_rad"], None, "joint_positions_rad")
    current_q = _finite_vector(record["current_tcp_quaternion_xyzw"], 4, "current_tcp_quaternion_xyzw")
    target_q = _finite_vector(record["target_tcp_quaternion_xyzw"], 4, "target_tcp_quaternion_xyzw")
    for name, quat in (("current_tcp_quaternion_xyzw", current_q), ("target_tcp_quaternion_xyzw", target_q)):
        norm = math.sqrt(sum(x * x for x in quat))
        if norm < 1e-8 or abs(norm - 1.0) > 1e-3:
            raise DatasetValidationError(f"{name} must be normalized (xyzw)")
    phase = record["target_phase"]
    if isinstance(phase, bool) or not isinstance(phase, int) or phase not in (0, 1):
        raise DatasetValidationError("target_phase must be 0 (stop) or 1 (continue)")
    return VLARow(
        schema_version=SCHEMA_VERSION,
        episode_id=record["episode_id"], frame_id=record["frame_id"],
        timestamp_s=float(timestamp), image=record["image"],
        instruction=record["instruction"], robot_id=record["robot_id"],
        base_frame=record["base_frame"], tcp_frame=record["tcp_frame"],
        joint_positions_rad=joints,
        current_tcp_position_m=_finite_vector(record["current_tcp_position_m"], 3, "current_tcp_position_m"),
        current_tcp_quaternion_xyzw=current_q,
        target_tcp_position_m=_finite_vector(record["target_tcp_position_m"], 3, "target_tcp_position_m"),
        target_tcp_quaternion_xyzw=target_q, calibration_id=record["calibration_id"],
        target_phase=int(phase),
    )


def _resolve_image(root: Path, relative: str) -> Path:
    candidate = Path(relative)
    if candidate.is_absolute():
        raise DatasetValidationError("image path must be relative to dataset root")
    resolved_root = root.resolve()
    resolved = (resolved_root / candidate).resolve()
    if resolved != resolved_root and resolved_root not in resolved.parents:
        raise DatasetValidationError("image path escapes dataset root")
    return resolved


class VLADataset:
    """Read and validate a JSONL manifest; image decoding is optional and lazy."""

    def __init__(self, root: str | Path, manifest: str = "manifest.jsonl",
                 verify_images: bool = True) -> None:
        self.root = Path(root).resolve()
        manifest_path = _resolve_image(self.root, manifest)
        if not manifest_path.is_file():
            raise FileNotFoundError(manifest_path)
        self.rows: list[VLARow] = []
        last_time: dict[str, float] = {}
        seen_frames: set[tuple[str, str]] = set()
        dataset_signature = None
        with manifest_path.open("r", encoding="utf-8") as stream:
            for line_number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                try:
                    raw = json.loads(line)
                    row = parse_record(raw)
                    signature = (row.robot_id, row.base_frame, row.tcp_frame,
                                 len(row.joint_positions_rad), row.calibration_id)
                    if dataset_signature is None:
                        dataset_signature = signature
                    elif signature != dataset_signature:
                        raise DatasetValidationError(
                            "one manifest must use one robot ID, frame pair, joint count, and calibration ID"
                        )
                    key = (row.episode_id, row.frame_id)
                    if key in seen_frames:
                        raise DatasetValidationError("duplicate frame_id within episode")
                    if row.episode_id in last_time and row.timestamp_s <= last_time[row.episode_id]:
                        raise DatasetValidationError("timestamps must increase strictly within each episode")
                    image_path = _resolve_image(self.root, row.image)
                    if verify_images and not image_path.is_file():
                        raise DatasetValidationError(f"image file does not exist: {row.image}")
                    seen_frames.add(key)
                    last_time[row.episode_id] = row.timestamp_s
                    self.rows.append(row)
                except (json.JSONDecodeError, DatasetValidationError) as exc:
                    raise DatasetValidationError(f"{manifest}:{line_number}: {exc}") from exc
        if not self.rows:
            raise DatasetValidationError("manifest contains no samples")

    def __len__(self) -> int:
        return len(self.rows)

    def __getitem__(self, index: int) -> VLARow:
        return self.rows[index]

    def load_image(self, index: int, color: str = "RGB"):
        """Decode one image with OpenCV; returns a NumPy array."""
        try:
            import cv2
        except ImportError as exc:
            raise RuntimeError("Install opencv-python to decode dataset images") from exc
        path = _resolve_image(self.root, self.rows[index].image)
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            raise DatasetValidationError(f"OpenCV could not decode image: {path}")
        if color.upper() == "RGB":
            image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        elif color.upper() != "BGR":
            raise ValueError("color must be 'RGB' or 'BGR'")
        return image


def split_by_episode(rows: Iterable[VLARow], train: float = 0.7,
                     validation: float = 0.15, seed: int = 7) -> dict[str, list[int]]:
    """Deterministically split whole episodes, never adjacent frames."""
    if train <= 0 or validation < 0 or train + validation >= 1:
        raise ValueError("require train > 0, validation >= 0, and train + validation < 1")
    import random
    rows = list(rows)
    episodes = sorted({row.episode_id for row in rows})
    if len(episodes) < 3:
        raise ValueError("at least three distinct episodes are required for train/validation/test")
    random.Random(seed).shuffle(episodes)
    n_train = max(1, int(len(episodes) * train))
    n_validation = max(1, int(len(episodes) * validation))
    if n_train + n_validation >= len(episodes):
        n_train = len(episodes) - 2
        n_validation = 1
    assignment = {
        "train": set(episodes[:n_train]),
        "validation": set(episodes[n_train:n_train + n_validation]),
        "test": set(episodes[n_train + n_validation:]),
    }
    return {name: [i for i, row in enumerate(rows) if row.episode_id in ids]
            for name, ids in assignment.items()}
