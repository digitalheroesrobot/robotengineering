# Robotics Engineering — Academic Curriculum and Laboratory

[![Curriculum](https://img.shields.io/badge/curriculum-undergraduate%20%2B%20graduate-blue)](curriculum/README.md)
[![Language](https://img.shields.io/badge/language-Python%20%7C%20C%2B%2B-informational)](#)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

A structured, engineering-first learning repository for robotics. The curriculum connects mathematical foundations, robot modeling, kinematics, motion planning, dynamics, control, perception, AI, industrial integration, and a validated robotic-painting application.

> **Academic scope note:** This is an independent educational curriculum, not an accredited university programme or a claim of equivalence to any named institution. Course depth, learning outcomes, prerequisites, assessments, and engineering limitations are documented so instructors and students can evaluate the material transparently.

## Start here

- **[Academic curriculum map](curriculum/README.md)** — programme structure, learning progression, prerequisites, and course-to-resource mapping.
- **[Course authoring standard](curriculum/course_template.md)** — consistent structure for lectures, derivations, code labs, exercises, and instructor material.
- **[Assessment and validation framework](curriculum/assessment_and_validation.md)** — reproducible lab expectations, assessment rubrics, testing, and project evaluation.
- **[Technical accuracy and safety policy](curriculum/technical_accuracy_and_safety.md)** — assumptions, evidence, limitations, and the boundary between education, simulation, and hardware operation.

## Programme structure

| Stage | Academic focus | Existing repository resources |
|---|---|---|
| I. Mathematical and computational foundations | Python, linear algebra, calculus, numerical methods, 3D geometry | Robotics foundations crash course; coordinate-frame transformations; RPY/quaternions; Python practice |
| II. Robot modeling and spatial reasoning | CAD, URDF, Xacro, SRDF, transforms, calibration, TCP/tool frames | Robot modeling; coordinate-frame transformations; calibration; Open3D |
| III. Core robot kinematics | Forward/inverse kinematics, Jacobians, redundancy, singularities | Robotics foundations; advanced algorithms; redundant motion control |
| IV. Planning and trajectory generation | Configuration space, sampling-based planning, Cartesian paths, timing, collision checking | Cartesian path planning; trajectory generation; collision detection and avoidance |
| V. Dynamics and control | Rigid-body dynamics, torque, PID, operational-space concepts, constraints | Robot dynamics and advanced torque control; advanced motion control |
| VI. Robotics software and systems | Python/C++, ROS 2, MoveIt 2, simulation, Qt interfaces, multi-robot integration | ROS 2/MoveIt 2; URDF/Xacro/SRDF; Qt HUD; multi-robot cell integration |
| VII. Perception and intelligent robotics | Point clouds, vision, pose estimation, sensor fusion, learning, AI reliability | Open3D; AI and Robotics Courses 23–47 |
| VIII. Industrial robotics and research practice | Conveyor painting, process constraints, validation, GPU performance, integrated projects | AT2, AT4, ATX practice courses; GPU engineering; 50 exercises; capstones |
| IX. 2026 AI and embodied robotics | Robot learning, Transformers, VLA, world models, sim-to-real, reward models, robust evaluation | 2026 Robotics, AI, and Embodied AI lecture series |

### Recommended learning sequence

1. Establish Python, mathematical notation, units, and coordinate-frame conventions.
2. Build and inspect a correct robot description before relying on its kinematics.
3. Derive and test FK, IK, Jacobians, and orientation representations.
4. Separate geometric paths from time-parameterized trajectories.
5. Study collision-aware planning, calibration, dynamics, and control.
6. Integrate the algorithms with ROS 2, MoveIt 2, sensors, and simulation.
7. Add perception and AI as measured, testable components with explicit uncertainty.
8. Complete the industrial painting exercises and integrated capstones.

The detailed prerequisites and mapping are maintained in the [curriculum guide](curriculum/README.md). The course documents remain at their established paths so existing links and references continue to work.

## From-scratch AI engineering

- **[From-Scratch AI and Robotics Engineering](courses/from_scratch_ai_robotics_engineering.md)** — 24 practical modules covering NumPy implementations, OpenCV vision, student-built PyTorch models, Transformers, robot learning, VLA, and world models. Frameworks are allowed; pretrained checkpoints are not the core learning path.

## Teaching and engineering principles

- **Derive before using:** explain the mathematical model and assumptions behind an algorithm.
- **Frame and unit discipline:** every spatial quantity must have an explicit frame, unit, and convention.
- **Reproducible computation:** provide runnable examples, deterministic tests where practical, and stated dependencies.
- **Independent verification:** check numerical outputs with residuals, invariants, round trips, and independent methods.
- **Failure-aware engineering:** teach singularities, unreachable targets, stale sensor data, collisions, numerical conditioning, and recovery.
- **No false guarantees:** an IK result is not a path certificate; a planned path is not an execution result; simulation is not hardware certification.
- **Safety by architecture:** AI proposals and ordinary application code must not bypass controller limits or independent safety functions.

## Practical work

- [Robotics Fundamentals — 12-lecture series](courses/robotics_fundamentals_lecture_series.md) — mathematical, mechanical, kinematic, dynamic, sensing, and control foundations with a Python 3.10.x lab.
- [Robotics Fundamentals Jupyter lab](notebooks/robotics_fundamentals_lab.ipynb) — executable companion notebook.
- [2026 Robotics, AI, and Embodied AI](courses/robotics_ai_2026.md) — 18 lectures covering deep learning, Transformers, perception, state estimation, robot learning, VLA models, world models, sim-to-real, and safety.
- [2026 AI and Robotics Python lab](notebooks/robotics_ai_2026_lab.ipynb) — NumPy-only examples, metrics, action validation, and reproducible tests.

- [Jupyter robotics reference laboratory](notebooks/robotics_reference_labs.ipynb) — runnable notebook demonstrations using the same reference implementation and Python 3.10.x environment as the automated tests.

- [50 integrated robotics exercises](courses/practical_50_robotics_exercises.md) — Python reference answers and matching tests.
- [Five AI robotics capstones](projects/ai_robotics_integrated_projects.md) — project pipelines, milestones, metrics, and safety boundaries.
- [Complete robotics engineering crash course](courses/robotics_engineering_crash_course.md) — cross-disciplinary foundations and an integrated painting assignment.
- [AI and Robotics Courses 23–47](courses/ai_robotics_courses_23_47.md) — AI foundations through reliability and assurance.

## Python version and environment

**Standard interpreter: Python 3.10.x** (the latest available 3.10 patch release is recommended). The automated reference-test workflow and the Jupyter laboratory use Python 3.10. Do not use Python 3.11+ as the baseline when reproducing the documented environment.

From the repository root:

```bash
python3.10 --version
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

For the interactive Jupyter environment:

```bash
python -m pip install -r requirements-notebook.txt
python -m ipykernel install --user --name robotics-py310 --display-name "Python 3.10 (Robotics)"
jupyter lab
```

Open [the executable robotics reference notebook](notebooks/robotics_reference_labs.ipynb) in JupyterLab. Select the **Python 3.10 (Robotics)** kernel. The notebook imports the same tested reference functions used by the command-line exercises. GitHub Actions executes the notebook under Python 3.10.x and publishes the executed `.ipynb` as a workflow artifact named `executed-robotics-jupyter-lab-python-3.10`.

## Running the lightweight reference tests

Run from the repository root with the activated Python 3.10.x virtual environment. For the NumPy-based exercises:

```bash
for pattern in \
  "test_course_00*.py" \
  "test_course_01*.py" \
  "test_course_03*.py" \
  "test_course_05*.py" \
  "test_course_06*.py" \
  "test_course_07*.py" \
  "test_course_08*.py" \
  "test_course_09*.py" \
  "test_ai_robotics_courses_23_47.py" \
  "test_practical_50_robotics.py"
do
  python -m unittest discover -s python_exercises -p "$pattern" -v || exit 1
done
```

Open3D's dedicated test suite is optional and requires installing Open3D separately (`test_course_02_open3d.py`). Some course examples also require optional packages or a sourced ROS 2 environment. Read each course's environment section before running it. A passing educational unit test validates only the tested behavior; it does not validate a complete robot cell or authorize hardware operation.

---

## Existing detailed course index and teaching material (preserved)

The original README content follows this line without removal. The academic front matter above adds a coherent entry point; the detailed explanations, examples, images, course links, and existing material below are retained.

---

# robotengineering
This is basic course of a robot engineering.

**Recommended starting point:** Begin with [Course 0 — Robot Modeling, URDF, Xacro, SRDF, and Simulation](courses/robot_modeling_urdf_xacro_srdf_simulation.md). Build and validate the robot description before studying IK, motion planning, or dynamics.


## 1. IK (Inverse Kinematics)
Inverse Kinematics (IK) calculates the joint angles required to move a robot's TCP (Tool Center Point) to a desired position and orientation.

For example, suppose you want the robot's TCP to reach:
- X = 0.35 m
- Y = 0.65 m
- Z = 0.40 m
- Roll = -71.85°
- Pitch = -23.82°
- Yaw = 0°
The IK solver calculates the required angles for all seven robot joints.

<img width="829" height="840.5" alt="image" src="https://github.com/user-attachments/assets/64604d62-157e-49a6-bc86-37e6f577255f" />

Think of IK as answering this question:

How should the robot bend and rotate its joints to reach the target position?

## 2. Open3D Crash Course

Learn practical 3D data processing for robotics with Open3D: point clouds, triangle meshes, filtering, voxel downsampling, surface normals, RANSAC plane segmentation, DBSCAN clustering, bounding boxes, rigid transformations, and point-cloud registration.

**Key application:** Process and inspect depth-camera or scanned product geometry before calibration, collision modeling, and robot motion planning.

[Start the Open3D Crash Course](courses/open3d_crash_course.md)

## 3. PyQt6 and PySide6 HUD Design Crash Course

Learn to build professional desktop robot-control HUDs with Python and Qt 6. Topics include dark operator dashboards, reusable widgets, responsive layouts, Qt Style Sheets, signals and slots, QTimer, worker threads, Qt Designer, and optional PyQtGraph visualization.

**Key application:** Build a responsive simulation dashboard for robot status, joint positions, trajectory progress, alarms, and process telemetry without coupling the user interface to the robot-control loop.

[Start the PyQt6 / PySide6 HUD Design Course](courses/qt_hud_design_crash_course.md)

## 4. Motion Planning
Motion Planning determines how the robot should move from its current position to its target position.

Unlike IK, which calculates the joint configuration for a target point, Motion Planning calculates a path between two configurations.

For example:
- Starting point: Current TCP position.
- Destination: Painting start position.
- Obstacles: Product, surrounding structures, and other objects.
- Constraints: Joint limits and collision avoidance.

<img width="829" height="840.5" alt="image" src="https://github.com/user-attachments/assets/30ad5faa-fec6-4491-b1af-963a88b8362b" />


The planner searches for a collision-free path that allows the robot to reach its destination.

Common motion-planning algorithms include:
- RRT (Rapidly-exploring Random Tree)
- RRT*
- PRM (Probabilistic Roadmap)
- OMPL (Open Motion Planning Library)
Think of Motion Planning as answering this question:

What is the safest and most suitable path for the robot to reach its destination?

## The key difference:
- IK determines whether the robot can reach a particular pose and calculates the required joint angles.
- Motion Planning determines how the robot can move from its starting configuration to its target configuration.

## Example 
- STEP 1
Load CSV Painting Trajectory

Read the TCP positions and orientations from the CSV file.

- STEP 2
Inverse Kinematics (IK)

Calculate the corresponding joint angles for every TCP waypoint.

- STEP 3
Motion Planning

Find a feasible path while considering joint limits and collision avoidance.

- STEP 4
Trajectory Execution

Send the calculated joint trajectory to the robot controller for execution.

## Two different planning approaches.

### A. Initial Approach Movement

Use conventional Joint-Space Motion Planning, such as RRT or RRTConnect.

The robot moves from its current position to the painting start position while avoiding obstacles.

### B. Actual Painting Movement

Use Cartesian Path Planning.

The TCP follows the specified painting trajectory while maintaining the required distance and orientation relative to the product surface.

During painting, the TCP must follow the product surface accurately. Ordinary joint-space planning does not necessarily preserve the desired TCP path.

Therefore, Cartesian planning is generally more appropriate for the actual painting process.
#### One important technical distinction: 

IK alone does not guarantee a continuous, collision-free trajectory. 

Every waypoint may be reachable individually while the movement between consecutive waypoints is not feasible. Therefore, continuous-path validation is essential.

#### what is a path in joint space?

A path in joint space is the sequence of joint angles that a robot follows to move from its starting position to its destination.

Instead of describing the robot's movement using TCP coordinates (X, Y, Z, Roll, Pitch, Yaw), we describe it using the angles of its seven joints.

- There are two ways to describe a robot's movement.

  1. Cartesian Space

Describes where the TCP is located and which direction it faces.

Example: X = 0.35 m, Y = 0.65 m, Z = 0.40 m.

  2. Joint Space

Describes the rotation angle of every robot joint.

Example: J1 = 20°, J2 = -35°, J3 = 45°, etc.


##### Joint-space movement

The joints move along planned angular changes. The TCP may follow a curved path.

##### Cartesian movement

The TCP follows a specified geometric path, such as a straight line.

- Initial approach: Joint-space planning is appropriate. The robot can choose a collision-free movement to reach the painting starting point.
  
- Actual painting: Cartesian path planning is preferable because the TCP must follow the exact painting trajectory along the product surface.
  
- Execution: Both approaches ultimately produce joint-space trajectories for the robot controller.

Cartesian Space describes where the robot's tool should move. Joint Space describes how the robot's joints must move to achieve that movement.

---

## 5. Coordinate-Frame Transformations

Learn how to transform positions and complete poses between the World, Robot Base, and CAD/Product coordinate frames.

This course includes homogeneous transformation matrices, rotation and translation, inverse transformations, multi-robot examples, practical Python/NumPy code, and exercises.

**Key application:** Convert a CAD-generated painting trajectory into the coordinate frame of the selected robot before running IK and motion planning.

[Start the Coordinate-Frame Transformations Course](courses/coordinate_frame_transformations.md)

---


## 15. Robotics Fundamentals — Modern Lecture Series

A structured 12-lecture introduction to robot mechanisms, mathematical foundations, spatial geometry, FK/IK, Jacobians, statics, dynamics, trajectories, control, sensing, and engineering validation.

[Start the Robotics Fundamentals Lecture Series](courses/robotics_fundamentals_lecture_series.md)

**Python lab:** python_exercises/course_01_robotics_fundamentals.py

**Automated tests:** python_exercises/test_course_01_robotics_fundamentals.py

**Jupyter lab:** notebooks/robotics_fundamentals_lab.ipynb

## 13. Complete Robotics Engineering Crash Course

A Python-first engineering course connecting mathematics, coordinate frames, kinematics, Jacobians, motion planning, dynamics, control, 3D perception, sensor fusion, ROS 2/MoveIt 2, simulation, industrial robotics, and AI. Includes derivations, a NumPy lab, exercises, a 25-question examination, and executable answer tests.

[Start the Complete Robotics Engineering Crash Course](courses/robotics_engineering_crash_course.md)

**Python lab:** python_exercises/course_06_robotics_foundations.py

**Executable answer tests:** python_exercises/test_course_06_robotics_foundations.py

~~~bash
python python_exercises/course_06_robotics_foundations.py
python -m unittest discover -s python_exercises -p "test_course_06*.py" -v
~~~

# Complete Robot Engineering Curriculum

This curriculum progresses from fundamental robot kinematics to a validated, integrated robotic painting system. Each course builds on the concepts introduced earlier.

## Learning path

| Course | Subject | Main outcome |
|---|---|---|
| 1 | [Inverse Kinematics (IK)](#1-ik-inverse-kinematics) | Calculate joint configurations for desired TCP poses. |
| 2 | [Open3D Crash Course](courses/open3d_crash_course.md) | Process point clouds, meshes, and 3D geometry for robotics. |
| 3 | [PyQt6 and PySide6 HUD Design](courses/qt_hud_design_crash_course.md) | Build responsive Python desktop interfaces for robot monitoring and simulation. |
| 4 | [Motion Planning](#4-motion-planning) | Plan feasible robot movement between configurations. |
| 5 | [Coordinate-Frame Transformations](courses/coordinate_frame_transformations.md) | Convert positions and complete poses between World, Robot Base, and Product frames. |
| 6 | [Cartesian Path Planning](courses/cartesian_path_planning.md) | Generate and validate the TCP path for painting. |
| 7 | [Trajectory Generation and Optimization](courses/trajectory_generation_optimization.md) | Convert a geometric path into a smooth, time-parameterized trajectory. |
| 8 | [Collision Detection and Avoidance](courses/collision_detection_avoidance.md) | Validate robot motion against itself and the work cell. |
| 9 | [Robot Calibration, TCP, and Tool Frames](courses/robot_calibration_tcp_tool_frames.md) | Define and validate the physical tool and work-cell frames. |
| 10 | [ROS 2 and MoveIt 2 Integration](courses/ros2_moveit2_integration.md) | Build a complete planning and execution software workflow. |
| 11 | [Multi-Robot Cell Planning and Integration](courses/multi_robot_cell_integration.md) | Coordinate multiple robots sharing one work cell. |
| 12 | [Integrated Robotic Painting Capstone](courses/robotic_painting_capstone.md) | Design, validate, simulate, and document the complete painting workflow. |
| 13 | [Complete Robotics Engineering Crash Course](courses/robotics_engineering_crash_course.md) | Connect core robotics disciplines through Python labs, examinations, and an integrated engineering assignment. |
| 14 | [Advanced Robotics Engineering: Mathematics to Working Algorithms](courses/advanced_robotics_engineering.md) | Derive and implement Jacobians, iterative IK, trajectory profiles, RRT, registration, estimation, and robust PID in Python. |
| 0 | [Robot Modeling, URDF, Xacro, SRDF, and Simulation](courses/robot_modeling_urdf_xacro_srdf_simulation.md) | Build a robot description from CAD, validate links/joints/inertias, configure Xacro and SRDF, and visualize/simulate it with ROS 2, RViz, Gazebo, and MoveIt 2. |
| 15 | [Advanced Robot Motion Planning and Control for Redundant Manipulators](courses/advanced_robot_motion_control.md) | Implement 7-DOF screw-theory kinematics, null-space optimization, singularity and joint-limit avoidance, sampling-based planning, impedance concepts, and real-time architecture. |
| 16 | [Robot Dynamics and Advanced Torque Control](courses/robot_dynamics_advanced_torque_control.md) | Derive and implement Lagrangian and Newton–Euler dynamics, mass matrices, gravity compensation, computed torque, operational-space dynamics, MPC, and parameter identification. |
| 17 | [Practise — AT2 Painting Trajectory Timing, Dynamics, and Certification](courses/practise_at2_painting_trajectory_certification.md) | Connect the AT2 implementation to path parameterization, controller interpolation, joint limits, Jacobian-based TCP/surface speed, adaptive timing, geometry validation, collision checks, recovery, and diagnostics. |
| 18 | [Practise — AT4 Timed Replay, Motion Preflight, and Simulation Execution](courses/practise_at4_timed_replay_and_simulation_execution.md) | Understand paired paint exports, global conveyor timing, controller polynomial reconstruction, FK geometry verification, C2 approach/transfer/braking phases, moving-scene collision checks, strict preflight, and fake-controller result verification. |
| 19 | [Practise — ATX Axial Pose Feasibility Across Conveyor Positions](courses/practise_atx_axial_pose_feasibility.md) | Study product-to-robot transforms, axial IK, conservative reach-envelope screening, World-X station ranking, CAD identity checks, collision validation, sampled feasibility intervals, and unresolved-result semantics. |
| 20 | [Practise — High-Performance IK, FK, and Cartesian Solving](courses/high_performance_ik_fk_cartesian_solving.md) | Study analytic Jacobians, damped least squares, warm starts, branch tracking, batched FK, optional CUDA proposals, parallel IK, sparse optimizer Jacobians, Cartesian continuity, and independent validation. |
| 21 | [Practise — GPU Acceleration and CUDA Performance Engineering for Robotics](courses/gpu_acceleration_and_cuda_performance_engineering.md) | Study GPU/CPU workload partitioning, CUDA memory transfers, batched FK/Jacobians/DLS, optional backend and CPU fallback, crossover thresholds, numerical precision, profiling, and end-to-end benchmarking. |
| 22 | [Practise — 50 Integrated Robotics Engineering Exercises with Python Answers](courses/practical_50_robotics_exercises.md) | Complete 50 executable tasks covering frames, quaternions, FK/IK, Jacobians, trajectories, collision geometry, calibration, dynamics, control, point clouds, conveyor painting validation, and performance. |

## 50 integrated practical exercises

The new [50-exercise practice course](courses/practical_50_robotics_exercises.md) consolidates the mathematics and engineering from Courses 0–21 into 50 problems. Each problem has a runnable NumPy reference answer and a matching unit test.

**Answer code:** `python_exercises/practical_50_robotics.py`

**50 automated tests:**
```bash
python -m unittest discover -s python_exercises -p "test_practical_50_robotics.py" -v
```

## How the courses connect

The complete engineering pipeline is:

0. Build and validate the robot description from CAD using URDF/Xacro, define MoveIt semantics in SRDF, and verify the model in RViz and simulation.
1. Define the robot, tool, product, and coordinate frames.
2. Convert the desired product path into the selected robot's planning frame.
3. Generate Cartesian TCP poses along the required painting geometry.
4. Solve IK as a continuous sequence and check reachability.
5. Plan the approach and retreat movements.
6. Validate the complete path against joint limits, singularities, and collision constraints.
7. Generate a time-parameterized trajectory that respects robot and process limits.
8. Execute through ROS 2 and the configured robot controller.
9. Monitor execution and handle failures.
10. For multi-robot systems, coordinate shared frames, collision checking, scheduling, and moving products.

## Important engineering distinctions

- **IK** calculates joint configurations for target poses.
- **Motion planning** finds feasible movement through configuration space.
- **Coordinate transformations** express the same physical pose in a different reference frame.
- **Cartesian path planning** defines the desired TCP geometry.
- **Trajectory generation** assigns timing, velocity, and acceleration to a path.
- **Collision checking** evaluates whether robot geometry intersects prohibited objects.
- **Execution** sends an accepted trajectory to a controller and monitors the result.

A successful IK result is not proof of a continuous, collision-free trajectory. A successful planning result is not proof that the physical robot completed the motion. Every stage needs its own validation.

## Recommended teaching method

Use the same OpenArmX robotic painting example throughout the curriculum. Students should work with real robot coordinate frames, TCP poses, painting-path data, collision objects, and trajectory validation rather than treating each topic as an unrelated theory exercise.

For each course:
- Study the core concepts and equations.
- Work through the numerical examples.
- Complete the exercises and verify the answers.
- Apply the method to the painting workflow.
- Record assumptions, validation results, and failure cases.

The capstone should be completed in simulation before any hardware commissioning. Hardware work must follow the robot manufacturer's requirements and the site's approved safety procedures.

## Python practice labs

Courses 0, 2–3, 5–16, and 22 include hands-on Python labs, student tasks, and implementation exercises. The examples cover:

- URDF/SRDF XML validation, robot-link/joint consistency, and description checks.
- URDF/SRDF XML validation, robot-link/joint consistency, and robot-description checks.
- Open3D point-cloud processing, filtering, segmentation, registration, and 3D geometry inspection.
- PyQt6/PySide6 HUD construction, layouts, styling, signals/slots, and timer-driven simulated telemetry.
- RPY/quaternion conversion, composition, and orientation validation.
- Cartesian position interpolation and quaternion SLERP.
- Quintic trajectory profiles and velocity/acceleration checks.
- Basic AABB collision geometry and clearance tests.
- Least-squares pivot calibration for TCP estimation.
- A ROS 2 joint-state subscriber using `rclpy`.
- Homogeneous-transform calculations for multiple robot bases.
- An integrated painting-path validation scaffold with unit tests.
- Planar 2R inverse/forward dynamics, Newton–Euler cross-checks, computed-torque simulation, operational-space inertia, MPC, and dynamic parameter identification.
- Fifty integrated, independently tested practical answers spanning transforms, kinematics, trajectory timing, collision geometry, calibration, dynamics/control, point-cloud fundamentals, conveyor-painting checks, controller interpolation, and performance.
- Planar 2R inverse/forward dynamics, Newton–Euler cross-checks, computed-torque simulation, operational-space inertia, MPC, and dynamic parameter identification.

Most mathematical exercises use Python and NumPy. The Open3D lab additionally requires the `open3d` package. The HUD lab requires either `PySide6` or `PyQt6`. The ROS 2 exercise requires a sourced ROS 2 environment. Educational geometry examples are explicitly identified as simplified exercises, not replacements for production motion-planning, collision-checking, calibration, or safety systems.

Students should run the scripts, modify parameters, complete the exercises, and add tests. See the Python lab sections in each course document. Course 5's standalone RPY/quaternion script and tests are in `python_exercises/`.



# AI and Robotics Engineering — Courses 23–47

This advanced track adds AI to validated classical robotics. AI outputs remain proposals; coordinate transforms, kinematics, motion planning, collision checks, controller limits, and independent safety functions remain authoritative.

## Course index

| Course | Title | Course material |
|---:|---|---|
| 23 | Python for AI Engineering | [Open course](courses/ai_robotics_courses_23_47.md#course-23--python-for-ai-engineering) |
| 24 | Machine Learning Fundamentals for Robotics | [Open course](courses/ai_robotics_courses_23_47.md#course-24--machine-learning-fundamentals-for-robotics) |
| 25 | Deep Learning with PyTorch | [Open course](courses/ai_robotics_courses_23_47.md#course-25--deep-learning-with-pytorch) |
| 26 | Reinforcement Learning for Robot Control | [Open course](courses/ai_robotics_courses_23_47.md#course-26--reinforcement-learning-for-robot-control) |
| 27 | Imitation Learning and Learning from Demonstration | [Open course](courses/ai_robotics_courses_23_47.md#course-27--imitation-learning-and-learning-from-demonstration) |
| 28 | Computer Vision with OpenCV | [Open course](courses/ai_robotics_courses_23_47.md#course-28--computer-vision-with-opencv) |
| 29 | Deep Learning for Object Detection and Segmentation | [Open course](courses/ai_robotics_courses_23_47.md#course-29--deep-learning-for-object-detection-and-segmentation) |
| 30 | 3D Computer Vision and RGB-D Geometry | [Open course](courses/ai_robotics_courses_23_47.md#course-30--3d-computer-vision-and-rgb-d-geometry) |
| 31 | 6D Object Pose Estimation and Registration | [Open course](courses/ai_robotics_courses_23_47.md#course-31--6d-object-pose-estimation-and-registration) |
| 32 | Visual Servoing for Robot Manipulation | [Open course](courses/ai_robotics_courses_23_47.md#course-32--visual-servoing-for-robot-manipulation) |
| 33 | Large Language Models for Robotics | [Open course](courses/ai_robotics_courses_23_47.md#course-33--large-language-models-for-robotics) |
| 34 | Vision-Language Models for Robotics | [Open course](courses/ai_robotics_courses_23_47.md#course-34--vision-language-models-for-robotics) |
| 35 | Vision-Language-Action Models | [Open course](courses/ai_robotics_courses_23_47.md#course-35--vision-language-action-models) |
| 36 | AI-Based Task Planning and Hierarchical Robotics | [Open course](courses/ai_robotics_courses_23_47.md#course-36--ai-based-task-planning-and-hierarchical-robotics) |
| 37 | Multimodal Robotics and Sensor Synchronization | [Open course](courses/ai_robotics_courses_23_47.md#course-37--multimodal-robotics-and-sensor-synchronization) |
| 38 | SLAM and Autonomous Navigation | [Open course](courses/ai_robotics_courses_23_47.md#course-38--slam-and-autonomous-navigation) |
| 39 | Sensor Fusion and State Estimation | [Open course](courses/ai_robotics_courses_23_47.md#course-39--sensor-fusion-and-state-estimation) |
| 40 | AI-Based Motion Planning and Trajectory Optimization | [Open course](courses/ai_robotics_courses_23_47.md#course-40--ai-based-motion-planning-and-trajectory-optimization) |
| 41 | Multi-Robot Systems and Task Allocation | [Open course](courses/ai_robotics_courses_23_47.md#course-41--multi-robot-systems-and-task-allocation) |
| 42 | Digital Twins and Virtual Commissioning | [Open course](courses/ai_robotics_courses_23_47.md#course-42--digital-twins-and-virtual-commissioning) |
| 43 | ROS 2 for AI Robotics | [Open course](courses/ai_robotics_courses_23_47.md#course-43--ros-2-for-ai-robotics) |
| 44 | GPU Computing and Inference Optimization for Robotics | [Open course](courses/ai_robotics_courses_23_47.md#course-44--gpu-computing-and-inference-optimization-for-robotics) |
| 45 | Edge AI Deployment for Robotics | [Open course](courses/ai_robotics_courses_23_47.md#course-45--edge-ai-deployment-for-robotics) |
| 46 | Sim-to-Real Transfer and Domain Randomization | [Open course](courses/ai_robotics_courses_23_47.md#course-46--sim-to-real-transfer-and-domain-randomization) |
| 47 | Robot Safety, Assurance, and AI Reliability | [Open course](courses/ai_robotics_courses_23_47.md#course-47--robot-safety-assurance-and-ai-reliability) |

All 25 full course outlines, learning outcomes, concepts, labs, assessment guidance, and reliability boundaries are in [AI and Robotics Engineering — Courses 23–47](courses/ai_robotics_courses_23_47.md).

## Five integrated AI robotics projects

1. [AI Pick-and-Place Robot](projects/ai_robotics_integrated_projects.md#project-1--ai-pick-and-place-robot) — ai_pick_and_place_robot.
2. [AI Industrial Painting Robot](projects/ai_robotics_integrated_projects.md#project-2--ai-industrial-painting-robot) — ai_industrial_painting_robot.
3. [Learning-Based Robot Control](projects/ai_robotics_integrated_projects.md#project-3--learning-based-robot-control) — learning_based_robot_control.
4. [Natural-Language Robot Assistant](projects/ai_robotics_integrated_projects.md#project-4--natural-language-robot-assistant) — natural_language_robot_assistant.
5. [Autonomous Smart Factory](projects/ai_robotics_integrated_projects.md#project-5--autonomous-smart-factory) — autonomous_smart_factory.

See [the integrated project specifications](projects/ai_robotics_integrated_projects.md) for pipelines, technology stacks, evaluation metrics, milestones, and safety boundaries.

## Python reference labs

Reference answers for Courses 23–47: `python_exercises/ai_robotics_courses_23_47.py`.

Automated tests: `python_exercises/test_ai_robotics_courses_23_47.py`.

```bash
python -m pip install numpy
python python_exercises/ai_robotics_courses_23_47.py
python -m unittest discover -s python_exercises -p "test_ai_robotics_courses_23_47.py" -v
```

Optional advanced dependencies include PyTorch, OpenCV, Open3D, ROS 2, MoveIt 2, Nav2, ONNX Runtime, TensorRT, Gymnasium, and a simulator. They are not required for the lightweight reference tests.
