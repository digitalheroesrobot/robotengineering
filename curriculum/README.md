# Academic Curriculum Map

## Purpose and scope

This guide organizes the repository as a coherent robotics engineering curriculum. It is designed for instructors, independent learners, and engineering teams who need a transparent progression from mathematical foundations to integrated robot systems.

It does not claim accreditation, institutional endorsement, or equivalence to a particular university. The label "undergraduate" or "graduate" below describes the intended level of prerequisite knowledge and intellectual depth, not formal academic credit.

## Programme-level learning outcomes

By completing an appropriately selected sequence of courses and projects, a learner should be able to:

1. **Model and reason mathematically:** use vectors, matrices, rotations, rigid transforms, differential calculus, numerical linear algebra, and uncertainty with explicit conventions and units.
2. **Represent a robot:** interpret links, joints, joint axes, limits, inertial properties, collision geometry, end effectors, and semantic planning groups.
3. **Analyze kinematics:** derive and evaluate forward kinematics, inverse kinematics, Jacobians, singularities, redundancy, and solution continuity.
4. **Plan motion:** distinguish configuration-space paths, Cartesian paths, and time-parameterized trajectories; evaluate constraints and collision risk.
5. **Understand physical behavior:** explain manipulator dynamics, actuator effort, feedback control, and the limits of simplified models.
6. **Build software systems:** use modular Python/C++ and ROS 2 concepts to integrate planning, perception, execution interfaces, and monitoring.
7. **Process perception data:** interpret camera geometry, point clouds, registration, calibration, timestamps, and sensor uncertainty.
8. **Evaluate intelligent methods:** train or use AI components while measuring uncertainty, generalization, latency, and failure modes.
9. **Validate engineering claims:** design tests, quantify residuals, document assumptions, distinguish simulation evidence from hardware evidence, and report limitations.
10. **Integrate a robotic application:** produce a reproducible, testable system design for a realistic task such as industrial painting.

## Curriculum architecture

The repository retains its established course paths. The following stages describe the recommended academic order, not a renumbering or replacement of existing files.

### Stage I — Mathematical, computational, and geometric foundations

**Prerequisites:** basic algebra and programming familiarity; calculus and linear algebra should be studied alongside the early robotics material.

- [Robotics Fundamentals — 12-lecture series](../courses/robotics_fundamentals_lecture_series.md) — sequenced foundations from robot mechanisms and mathematics through kinematics, dynamics, control, sensing, and validation.
- [Robotics Fundamentals Jupyter lab](../notebooks/robotics_fundamentals_lab.ipynb) — executable Python 3.10.x examples and verification.
- [Complete Robotics Engineering Crash Course](../courses/robotics_engineering_crash_course.md) — broad orientation and introductory mathematical models.
- [Coordinate-Frame Transformations](../courses/coordinate_frame_transformations.md) — homogeneous transforms and frame composition.
- [RPY and Quaternion practice](../python_exercises/course_05_rpy_quaternion.py) — executable orientation exercises and tests.
- [50 Integrated Robotics Exercises](../courses/practical_50_robotics_exercises.md) — broad practice and retrieval of foundational concepts.

**Mastery evidence:** derive a transform chain, state every frame and unit, convert orientations under a declared convention, and verify results using inverse/round-trip tests.

### Stage II — Robot modeling, calibration, and 3D data

- [Robot Modeling: URDF, Xacro, SRDF, and Simulation](../courses/robot_modeling_urdf_xacro_srdf_simulation.md)
- [Robot Calibration, TCP, and Tool Frames](../courses/robot_calibration_tcp_tool_frames.md)
- [Open3D Crash Course](../courses/open3d_crash_course.md)

**Mastery evidence:** explain the difference between visual and collision geometry, inspect joint axes and limits, validate a robot description, and transform a measured point through a calibrated frame chain.

### Stage III — Kinematics and numerical methods

- [Advanced Robotics Engineering](../courses/advanced_robotics_engineering.md)
- [Advanced Motion Planning and Control for Redundant Manipulators](../courses/advanced_robot_motion_control.md)
- [High-Performance IK, FK, and Cartesian Solving](../courses/high_performance_ik_fk_cartesian_solving.md)

**Mastery evidence:** implement or inspect FK/IK, verify IK with FK residuals, analyze Jacobian rank/conditioning, track solution branches, and explain failure near singularities.

### Stage IV — Planning, trajectories, and collision reasoning

- [Cartesian Path Planning](../courses/cartesian_path_planning.md)
- [Trajectory Generation and Optimization](../courses/trajectory_generation_optimization.md)
- [Collision Detection and Avoidance](../courses/collision_detection_avoidance.md)

**Mastery evidence:** distinguish path geometry from timing, compare joint-space and Cartesian planning, evaluate velocity/acceleration constraints, and explain why waypoint checks alone may not establish continuous collision freedom.

### Stage V — Dynamics, control, and system integration

- [Robot Dynamics and Advanced Torque Control](../courses/robot_dynamics_advanced_torque_control.md)
- [ROS 2 and MoveIt 2 Integration](../courses/ros2_moveit2_integration.md)
- [Multi-Robot Cell Planning and Integration](../courses/multi_robot_cell_integration.md)
- [PyQt6 / PySide6 HUD Design](../courses/qt_hud_design_crash_course.md)

**Mastery evidence:** explain the manipulator equation and model assumptions, separate planning from servo control, design ROS 2 interfaces appropriately, and identify synchronization and shared-workspace hazards.

### Stage VI — Perception, AI, and computational acceleration

- [From-Scratch AI and Robotics Engineering](../courses/from_scratch_ai_robotics_engineering.md) — 24 hands-on modules; OpenCV/PyTorch are permitted tools, while students implement and train the core models from random initialization.
- [2026 Robotics, AI, and Embodied AI](../courses/robotics_ai_2026.md) — current university course synthesis and practical foundations for Transformers, robot learning, VLA, world models, sim-to-real, and safety.
- [2026 AI and Robotics Jupyter lab](../notebooks/robotics_ai_2026_lab.ipynb) — NumPy-only executable lab and automated tests.
- [AI and Robotics Courses 23–47](../courses/ai_robotics_courses_23_47.md)
- [GPU Acceleration and CUDA Performance Engineering](../courses/gpu_acceleration_and_cuda_performance_engineering.md)

**Mastery evidence:** establish a deterministic baseline, measure data and model quality, report end-to-end latency, compare CPU and GPU implementations fairly, and independently validate learned or accelerated outputs.

### Stage VII — VLA and learned robot intelligence integration

- [From-Scratch Vision-Language-Action Robot Project](../projects/from_scratch_vla_robot_project.md) — train a compact multimodal policy from random initialization and validate its proposed Cartesian actions through a separate deterministic robotics layer.
- [VLA dataset schema and loader](../projects/vla_dataset_format.md) and [dataset implementation](../python_exercises/vla_dataset.py) — validated JSONL records, calibration/frame metadata, and episode-level splits.\n- [From-scratch tokenizer](../python_exercises/vla_tokenizer.py), [multimodal PyTorch policy](../python_exercises/vla_model.py), and [training entry point](../python_exercises/train_vla.py).\n- [VLA action contract](../python_exercises/vla_action_contract.py), [prediction adapter](../python_exercises/vla_inference_adapter.py), and [fail-closed simulation gate](../python_exercises/vla_simulation_gate.py) — deterministic proposal checks before IK and full-path validation.

**Mastery evidence:** reproduce training from random initialization, keep held-out episodes separate, validate proposals, check IK and the complete collision-aware path, and report failure cases and latency.

### Stage VIII — Industrial application and integration

- [AT2 Painting Trajectory Timing, Dynamics, and Certification](../courses/practise_at2_painting_trajectory_certification.md)
- [AT4 Timed Replay, Motion Preflight, and Simulation Execution](../courses/practise_at4_timed_replay_and_simulation_execution.md)
- [ATX Axial Pose Feasibility](../courses/practise_atx_axial_pose_feasibility.md)
- [Integrated Robotic Painting Capstone](../courses/robotic_painting_capstone.md)
- [Five AI Robotics Capstones](../projects/ai_robotics_integrated_projects.md)

**Mastery evidence:** produce a traceable simulation result with defined acceptance criteria, explicit failure reporting, and no unsupported claim that simulation or a preflight test certifies real-world operation.

## Suggested semester organization

A 14–15 week course can select a subset rather than rushing through every topic:

| Weeks | Focus | Typical deliverable |
|---|---|---|
| 1–2 | Python, vectors, rotations, transforms | Tested transform library |
| 3–4 | Robot models, FK, IK, Jacobians | Kinematics notebook and tests |
| 5–6 | Planning and collision checking | Planning comparison and failure analysis |
| 7–8 | Cartesian paths and trajectory timing | Constraint-checked trajectory |
| 9–10 | Dynamics, control, calibration | Model report and controlled simulation |
| 11–12 | ROS 2, MoveIt 2, perception | Integrated simulation pipeline |
| 13–14 | Industrial application / AI extension | Capstone demonstration and report |
| 15 | Review and examination | Technical defense and reproducibility audit |

The schedule is a teaching template, not a claim that every topic can be mastered in one semester. Instructors should adjust contact hours, prerequisites, and depth to the learners.

## Prerequisite dependencies

- Coordinate transforms precede reliable camera-to-robot and CAD-to-robot integration.
- Robot descriptions and joint conventions precede trustworthy FK, IK, and planning.
- FK and Jacobians support differential IK, singularity analysis, and Cartesian control.
- Collision geometry and planning-scene semantics precede meaningful collision-aware planning.
- A geometric path precedes time parameterization; time parameterization must respect the robot and process limits.
- Dynamics is needed for torque/effort reasoning; a kinematic model alone cannot establish actuator feasibility.
- Calibration, timestamps, and uncertainty are prerequisites for meaningful sensor fusion and metric perception.
- AI task proposals require typed interfaces, deterministic validation, and independent motion/safety constraints.

## How to use the course repository

1. Read the course prerequisites and learning outcomes.
2. Derive the equations before copying the reference implementation.
3. Run the examples in the documented environment.
4. Complete exercises without looking at the answer first.
5. Run the matching tests and add boundary/failure tests.
6. Record assumptions, units, coordinate conventions, dependency versions, and limitations.
7. Apply the method to a simulation or offline dataset before considering hardware integration.

For the expected structure of a new or revised lecture, use the [course authoring standard](course_template.md). For grading and evidence, use the [assessment framework](assessment_and_validation.md) and [technical accuracy policy](technical_accuracy_and_safety.md).
