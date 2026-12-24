import json
import tempfile
import unittest
from pathlib import Path

import vla_dataset as dataset


def sample(episode="ep1", frame="f1", timestamp=1.0, **changes):
    row = {
        "schema_version": 1, "episode_id": episode, "frame_id": frame,
        "timestamp_s": timestamp, "image": "images/frame.png",
        "instruction": "move to the marked target", "robot_id": "robot1",
        "base_frame": "robot1_base", "tcp_frame": "robot1_tcp",
        "joint_positions_rad": [0.0] * 6,
        "current_tcp_position_m": [0.1, 0.0, 0.3],
        "current_tcp_quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
        "target_tcp_position_m": [0.2, 0.0, 0.3],
        "target_tcp_quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
        "calibration_id": "camera-cal-001", "target_phase": 1,
    }
    row.update(changes)
    return row


class TestVLADataset(unittest.TestCase):
    def test_load_manifest_and_reject_missing_image(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "images").mkdir()
            (root / "images/frame.png").write_bytes(b"fixture")
            (root / "manifest.jsonl").write_text(json.dumps(sample()) + "\n", encoding="utf-8")
            loaded = dataset.VLADataset(root)
            self.assertEqual(len(loaded), 1)
            self.assertEqual(loaded[0].episode_id, "ep1")

    def test_monotonic_timestamps_and_duplicate_frames(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "images").mkdir()
            (root / "images/frame.png").touch()
            rows = [sample(), sample(frame="f2", timestamp=1.0)]
            (root / "manifest.jsonl").write_text("\n".join(map(json.dumps, rows)), encoding="utf-8")
            with self.assertRaisesRegex(dataset.DatasetValidationError, "timestamps"):
                dataset.VLADataset(root)
            rows = [sample(), sample(frame="f1", timestamp=2.0)]
            (root / "manifest.jsonl").write_text("\n".join(map(json.dumps, rows)), encoding="utf-8")
            with self.assertRaisesRegex(dataset.DatasetValidationError, "duplicate"):
                dataset.VLADataset(root)

    def test_reject_invalid_quaternion_and_path_traversal(self):
        bad = sample(current_tcp_quaternion_xyzw=[0, 0, 0, 0])
        with self.assertRaisesRegex(dataset.DatasetValidationError, "normalized"):
            dataset.parse_record(bad)
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "manifest.jsonl").write_text(json.dumps(sample(image="../outside.png")), encoding="utf-8")
            with self.assertRaisesRegex(dataset.DatasetValidationError, "escapes"):
                dataset.VLADataset(root, verify_images=False)

    def test_rejects_mixed_robot_calibration_metadata(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "images").mkdir()
            (root / "images/frame.png").touch()
            rows = [sample(), sample(episode="ep2", frame="f2", timestamp=2.0, robot_id="robot2")]
            (root / "manifest.jsonl").write_text("\\n".join(map(json.dumps, rows)), encoding="utf-8")
            with self.assertRaisesRegex(dataset.DatasetValidationError, "one manifest"):
                dataset.VLADataset(root)

    def test_episode_split_has_no_leakage_and_is_reproducible(self):
        rows = [dataset.parse_record(sample(episode=f"ep{i}", frame=f"f{j}", timestamp=float(j)))
                for i in range(10) for j in range(2)]
        first = dataset.split_by_episode(rows, seed=19)
        second = dataset.split_by_episode(rows, seed=19)
        self.assertEqual(first, second)
        sets = [{rows[i].episode_id for i in indexes} for indexes in first.values()]
        self.assertFalse(sets[0] & sets[1])
        self.assertFalse(sets[0] & sets[2])
        self.assertFalse(sets[1] & sets[2])


if __name__ == "__main__":
    unittest.main()
