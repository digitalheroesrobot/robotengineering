# VLA Demonstration Dataset Format

This is the canonical input format for the from-scratch VLA course. It stores synchronized observation/action samples in JSON Lines (one JSON object per line).

## Directory layout

    my_vla_dataset/
      manifest.jsonl
      images/
        episode_0001/frame_000001.png
        episode_0001/frame_000002.png
        episode_0002/frame_000001.png

## Required record

    {
      "schema_version": 1,
      "episode_id": "episode_0001",
      "frame_id": "frame_000001",
      "timestamp_s": 12.345,
      "image": "images/episode_0001/frame_000001.png",
      "instruction": "move the TCP to the marked target",
      "robot_id": "robot1",
      "base_frame": "robot1_base",
      "tcp_frame": "robot1_tcp",
      "joint_positions_rad": [0.0, -0.4, 0.8, 0.0, 0.5, 0.0],
      "current_tcp_position_m": [0.30, 0.10, 0.25],
      "current_tcp_quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
      "target_tcp_position_m": [0.35, 0.12, 0.27],
      "target_tcp_quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
      "target_phase": 1,
      "calibration_id": "camera_calibration_2026_01"
    }

target_phase is 0 for stop and 1 for continue. Positions are metres, joint angles radians, timestamps seconds, and quaternions normalized xyzw. base_frame and tcp_frame explicitly identify the robot coordinate convention. calibration_id identifies the camera-to-robot calibration used for capture.

One manifest is intentionally restricted to a single robot ID, base/TCP frame pair, joint count, and calibration ID; create separate manifests when any of these change. The loader checks required fields, schema version, finite numeric values, quaternion normalization, phase labels, image existence, path traversal, duplicate frame IDs, and strictly increasing timestamps within each episode. OpenCV decoding is lazy and optional until image access.

## Episode-level splitting

Never randomly split adjacent frames. split_by_episode assigns complete episodes to train, validation, and test sets. Keep sessions and physical objects disjoint too when possible. Fit the instruction vocabulary using training instructions only.

At least three distinct episodes are required. This is a code-level minimum, not a statistically adequate dataset size. A serious evaluation requires many independent episodes and a separately inspected golden set.

## Install and train

Install optional dependencies:

    python -m pip install numpy opencv-python torch

From the python_exercises directory:

    python train_vla.py --dataset /path/to/my_vla_dataset --epochs 40 --batch-size 16

The script initializes model weights from scratch, trains on training episodes, selects a checkpoint using validation loss, and reports held-out position MAE/RMSE in millimetres and orientation mean error in degrees. It also saves a metrics JSON file beside the checkpoint.

The model predicts a relative Cartesian position delta, a target orientation quaternion, and stop/continue logits. An application must combine the delta with the measured current TCP position, construct a typed proposal with correct robot/frame/timestamp metadata, and pass it through the deterministic action contract and complete path validator. Never execute a raw model tensor.

## Data quality and safety

- Verify camera calibration and timestamp synchronization before accepting a demonstration.
- Reject dropped/stale camera frames, stale robot states, invalid joint values, invalid transforms, and unsafe demonstrations before training.
- Preserve raw recordings and provenance; preprocessing must not overwrite source data.
- Do not include credentials, personal data, or production network details in manifests.
- A dataset label is not proof that a motion was safe. Hardware collection requires the manufacturer's procedures and a separately approved risk assessment.
