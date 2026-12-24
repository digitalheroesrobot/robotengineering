# Practise — 50 Integrated Robotics Engineering Exercises with Python Answers

## Purpose

This course converts the theory in Courses 0–21 into 50 small, executable engineering exercises. All tasks use a recurring robotic-painting scenario: a CAD-defined product on a conveyor, a robot base and TCP, a desired Cartesian coating path, and a controller trajectory that must be checked before any execution.

Every exercise has a reference answer in `python_exercises/practical_50_robotics.py` and a corresponding automated test in `python_exercises/test_practical_50_robotics.py`.

## Setup

Python 3.10.x and the pinned NumPy dependency in `requirements.txt` are the supported baseline. No robot, ROS 2, MoveIt, Open3D, CUDA, or hardware controller is required.

```bash
python -m pip install -r requirements.txt
python python_exercises/practical_50_robotics.py
python -m unittest discover -s python_exercises -p "test_practical_50_robotics.py" -v
```

Run these commands from the repository root. Students should first attempt each problem without reading the answer, then run its test, vary the input, and explain the result and assumptions.

## Part A — Coordinate frames and orientation (1–10)

| # | Practical problem | Reference answer |
|---:|---|---|
| 1 | Implement the X-axis rotation matrix and verify a positive quarter-turn. | `ex01_rot_x` |
| 2 | Implement the Y-axis rotation matrix and verify axis mapping. | `ex02_rot_y` |
| 3 | Implement the Z-axis rotation matrix and verify axis mapping. | `ex03_rot_z` |
| 4 | Compose roll-pitch-yaw using (R=R_zR_yR_x). | `ex04_rpy_matrix` |
| 5 | Build a homogeneous transform and reject invalid rotations. | `ex05_make_transform` |
| 6 | Invert a rigid transform using (R^T) and (-R^Tp). | `ex06_inverse_transform` |
| 7 | Transform a point between coordinate frames. | `ex07_transform_point` |
| 8 | Normalize an ([x,y,z,w]) quaternion and reject zero. | `ex08_quaternion_normalize` |
| 9 | Compose quaternions with the Hamilton product. | `ex09_quaternion_multiply` |
| 10 | Interpolate orientations with shortest-arc SLERP. | `ex10_slerp` |

## Part B — Kinematics and redundancy (11–18)

| # | Practical problem | Reference answer |
|---:|---|---|
| 11 | Implement one standard Denavit–Hartenberg transform. | `ex11_dh_transform` |
| 12 | Calculate planar 2R forward kinematics. | `ex12_fk_2r` |
| 13 | Derive the planar 2R geometric Jacobian. | `ex13_jacobian_2r` |
| 14 | Calculate (sqrt{\det(JJ^T)}) manipulability. | `ex14_manipulability` |
| 15 | Solve 2R inverse kinematics with elbow-branch selection. | `ex15_ik_2r` |
| 16 | Calculate a damped-least-squares IK update. | `ex16_dls_step` |
| 17 | Project a secondary velocity into the Jacobian null space. | `ex17_nullspace_velocity` |
| 18 | Penalize joint-limit proximity and reject violations. | `ex18_joint_limit_cost` |

## Part C — Cartesian paths and time parameterization (19–27)

| # | Practical problem | Reference answer |
|---:|---|---|
| 19 | Generate evenly spaced Cartesian line waypoints. | `ex19_line_path` |
| 20 | Calculate the arc length of a 3D polyline. | `ex20_polyline_length` |
| 21 | Implement quintic time scaling (10u^3-15u^4+6u^5). | `ex21_quintic` |
| 22 | Calculate quintic path velocity for a given duration. | `ex22_quintic_velocity` |
| 23 | Calculate quintic path acceleration for a given duration. | `ex23_quintic_acceleration` |
| 24 | Resample a Cartesian polyline at fixed spatial spacing. | `ex24_resample_by_spacing` |
| 25 | Estimate derivatives from uniformly sampled data. | `ex25_finite_difference` |
| 26 | Calculate peak joint velocity from a joint trajectory. | `ex26_joint_speed` |
| 27 | Calculate a global speed scale from joint velocity limits. | `ex27_speed_scale` |

## Part D — Geometry, collision, and calibration (28–36)

| # | Practical problem | Reference answer |
|---:|---|---|
| 28 | Detect overlap between two axis-aligned bounding boxes. | `ex28_aabb_overlap` |
| 29 | Test a line segment against an AABB using the slab method. | `ex29_segment_aabb` |
| 30 | Detect overlap between two spheres. | `ex30_sphere_overlap` |
| 31 | Estimate signed point-to-AABB clearance/penetration. | `ex31_point_aabb_clearance` |
| 32 | Estimate a rigid transform from corresponding 3D points using SVD. | `ex32_rigid_transform_fit` |
| 33 | Estimate a fixed tool pivot from measured TCP positions. | `ex33_pivot_calibration` |
| 34 | Downsample a point cloud using voxel centroids. | `ex34_voxel_centroids` |
| 35 | Calculate signed point-to-plane residuals. | `ex35_plane_residual` |
| 36 | Classify plane inliers using a distance threshold. | `ex36_plane_inlier_mask` |

## Part E — Dynamics and feedback control (37–43)

| # | Practical problem | Reference answer |
|---:|---|---|
| 37 | Build a simplified planar 2R mass matrix and check positive definiteness. | `ex37_mass_matrix_2r` |
| 38 | Calculate the planar 2R gravity torque vector. | `ex38_gravity_2r` |
| 39 | Calculate Coriolis/centrifugal torque and test zero velocity. | `ex39_coriolis_2r` |
| 40 | Combine mass, Coriolis, and gravity terms for inverse dynamics. | `ex40_inverse_dynamics_2r` |
| 41 | Calculate gravity-compensation torque. | `ex41_gravity_compensation` |
| 42 | Implement model-based computed-torque tracking. | `ex42_computed_torque` |
| 43 | Implement one discrete PID update and integral-state update. | `ex43_pid_step` |

## Part F — Conveyor painting, replay, and performance (44–50)

| # | Practical problem | Reference answer |
|---:|---|---|
| 44 | Transform a product-relative TCP pose into the robot base frame. | `ex44_product_pose_in_robot` |
| 45 | Rank sampled conveyor World-X stations by feasible-pose count. | `ex45_rank_axial_stations` |
| 46 | Check sampled joint position, velocity, and acceleration limits (AT2 concept). | `ex46_at2_joint_limit_check` |
| 47 | Reconstruct a cubic Hermite controller interpolation segment. | `ex47_cubic_hermite` |
| 48 | Check time monotonicity and adjacent position/velocity continuity. | `ex48_phase_boundary_check` |
| 49 | Vectorize planar 2R FK over a batch of joint configurations. | `ex49_batched_fk_2r` |
| 50 | Calculate measured speedup and fractional time saved. | `ex50_benchmark_speedup` |

## Integrated mini-project — Offline painting-segment validation

Build a small offline pipeline using the reference answers:

1. Generate a product-relative line path (19), transform it into the robot frame (44), and resample it by physical spacing (24).
2. Calculate path length (20), then generate quintic position, velocity, and acceleration profiles (21–23).
3. Solve the teaching 2R arm IK (15) and verify every result with FK (12).
4. Estimate joint velocity (26), apply the global speed scale (27), and check joint constraints (46).
5. Check simplified obstacle geometry (28–31) and rank candidate conveyor stations (45).
6. Reconstruct a controller interpolation sample (47), inspect phase continuity (48), and report measured performance (50).

The project report must include coordinate frames and transform order, Cartesian path and arc length, IK branch, joint-space samples, peak velocities/accelerations, collision assumptions, station ranking, interpolation checks, test output, benchmark method, and unresolved limitations.

## Important engineering distinctions and safety boundary

- A reachable pose is not proof of a continuous reachable path.
- A continuous kinematic path is not automatically collision-free.
- Collision-free geometry does not prove compliance with velocity, acceleration, jerk, torque, or process limits.
- ATX-style station ranking is sampled pose-feasibility analysis, not continuous path certification or execution authorization.
- The AT2-style limit checks here inspect supplied samples; they do not certify a real controller's interpolated trajectory.
- The AT4-style cubic interpolation is an educational example, not a controller emulator.
- A CPU/GPU speedup does not establish correctness, determinism, or safety.

**All 50 answers are offline educational code.** They do not command hardware or spray systems and do not replace MoveIt planning-scene validation, manufacturer limits, a certified controller, approved safety procedures, or qualified engineering review.
