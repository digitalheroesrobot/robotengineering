# Complete Robotics Engineering Crash Course

This Python-first course connects the mathematics, mechanics, perception, planning, control, software, and validation used in real robotic systems. It complements the repository's detailed courses on coordinate frames, RPY/quaternions, Open3D, Qt HUDs, Cartesian planning, trajectories, collision checking, calibration, ROS 2/MoveIt 2, multi-robot systems, and robotic painting.

## Outcomes

Students will be able to validate transforms and units; explain FK, IK, Jacobians, singularities, paths and trajectories; understand planning, collision checking, dynamics and control; back-project depth pixels; explain sensor fusion, ROS 2, MoveIt 2 and simulation; and design testable industrial robot workflows with appropriate AI validation.

## Environment

Python 3.10+ and NumPy:

~~~bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install numpy
python python_exercises/course_06_robotics_foundations.py
python -m unittest discover -s python_exercises -p "test_course_06*.py" -v
~~~

## Complete robotics pipeline

**Perception → State estimation → Coordinate transformation → Kinematics → Motion planning → Trajectory generation → Control → Execution → Monitoring.**

IK is not motion planning. A path is not a trajectory. A planned trajectory is not proof of successful physical execution.

# 1. Mathematics for Robotics

Robotics relies on vectors, matrices, calculus, geometry, and numerical methods. Every vector must have a known frame and unit. Dot products support projections and angle calculations; cross products support rotational geometry.

A proper rotation matrix satisfies:

$$R^T R=I, \\qquad \\det(R)=+1$$

For rotation about Z:

$$
R_z(\\theta)=
\\begin{bmatrix}
\\cos\\theta&-\\sin\\theta&0\\\\
\\sin\\theta&\\cos\\theta&0\\\\
0&0&1
\\end{bmatrix}
$$

Use radians unless an API explicitly specifies degrees. Validate dimensions, finite values, units, orthogonality, and determinant. A mathematically plausible answer can still be physically wrong if its frame or unit is wrong.

**Exercises:** calculate a vector angle; verify a rotation matrix; explain why determinant -1 is a reflection; rotate a point by 90 degrees.

# 2. Coordinate Frames and Rigid-Body Transformations

Robots use World, robot-base, link, flange, TCP, camera, fixture, and product/CAD frames. A pose must identify its reference frame.

We use $ {}^{A}T_B $ to mean the transform converting coordinates in frame B into frame A:

$$ {}^{A}\\tilde p={}^A T_B\\,{}^B\\tilde p $$

A homogeneous transform is:

$$
{}^{A}T_B=
\\begin{bmatrix}
{}^{A}R_B&{}^{A}t_B\\\\
0&1
\\end{bmatrix}
$$

Composition follows frame cancellation:

$$ {}^{A}T_C={}^A T_B\\,{}^B T_C $$

For a CAD target:

$$ {}^{R}T_{TCP}=({}^{W}T_R)^{-1}\\,{}^{W}T_C\\,{}^{C}T_{TCP} $$

Never add Euler angles as if they were position coordinates. Compose rotations using matrices or quaternions and state the Euler convention. See the detailed Coordinate-Frame and RPY/Quaternion courses for full derivations.

**Exercise:** transform a point CAD → World → Robot Base and back. Explain how to detect a reversed transform or incorrect multiplication order.

# 3. Robot Kinematics

Kinematics describes motion without modeling the forces that cause it.

For a planar two-link arm:

$$x=L_1\\cos q_1+L_2\\cos(q_1+q_2)$$
$$y=L_1\\sin q_1+L_2\\sin(q_1+q_2)$$

Forward kinematics maps joint coordinates to end-effector pose. Inverse kinematics solves for joint coordinates that achieve a target pose. A target may have zero, one, or multiple solutions; every solution needs joint-limit, collision, singularity, and continuity checks.

For the planar arm:

$$\\cos q_2=\\frac{x^2+y^2-L_1^2-L_2^2}{2L_1L_2}$$

The two signs of sin(q2) generally produce elbow-up and elbow-down solutions.

The Jacobian relates joint velocity to end-effector velocity:

$$\\dot{x}=J(q)\\dot{q}$$

For a planar two-link arm:

$$
J(q)=
\\begin{bmatrix}
-L_1\\sin q_1-L_2\\sin(q_1+q_2)&-L_2\\sin(q_1+q_2)\\\\
L_1\\cos q_1+L_2\\cos(q_1+q_2)&L_2\\cos(q_1+q_2)
\\end{bmatrix}
$$

A singularity occurs when the Jacobian loses rank. Near singularities, some Cartesian directions require very large joint velocities or become unavailable.

**Exercises:** calculate FK; find both IK solutions; verify each with FK; evaluate the Jacobian at a fully extended arm; explain why reachable individual waypoints may not form a feasible continuous path.

# 4. Motion Planning and Collision Avoidance

A robot configuration is q = [q1, ..., qn]. Configuration space (C-space) contains possible joint configurations. Workspace obstacles induce forbidden regions in C-space.

- A*: graph search for discrete grids and occupancy maps.
- PRM: samples valid configurations and connects nearby samples into a roadmap.
- RRT / RRT-Connect: incrementally explores high-dimensional configuration spaces.
- Cartesian path generation: follows required end-effector geometry.
- Optimization-based planning: optimizes clearance, smoothness, or task costs under constraints.

Collision checks must consider self-collision, robot-versus-product, fixtures, tools, hoses, cables, and required clearance. A simplified point or circle model is educational, not a production collision checker.

A path describes geometric configurations. A trajectory adds time:

$$q=q(t),\\quad \\dot q(t),\\quad \\ddot q(t)$$

Waypoint-only checks can miss collisions between samples. Use continuous or sufficiently conservative swept-volume validation for demanding applications.

**Exercises:** explain workspace versus C-space; why a straight TCP line can collide; compare A*, PRM, and RRT; explain why sampled checks can miss collisions.

# 5. Trajectory Generation

A quintic time-scaling function is:

$$s(u)=10u^3-15u^4+6u^5,\\quad u\\in[0,1]$$

For a scalar joint moving from q0 to qf over duration T:

$$q(t)=q_0+(q_f-q_0)s(t/T)$$

It has zero endpoint velocity and acceleration. Real trajectories may also need jerk, torque, curvature, synchronization, and controller interpolation constraints.

**Exercises:** compare peak velocity when duration doubles; check velocity and acceleration limits; extend the profile to multiple joints; explain why shorter duration increases dynamic demand.

# 6. Robot Dynamics

A common manipulator equation is:

$$M(q)\\ddot q+C(q,\\dot q)\\dot q+g(q)+\\tau_f=\\tau$$

M is joint-space inertia, C represents Coriolis and centrifugal effects, g is gravity torque, tau_f models friction, and tau is applied torque.

The Python lab implements a simplified planar two-link rigid-body model. It omits motor electrical dynamics, backlash, compliance, detailed friction, thermal effects, and controller behavior. It is a numerical teaching model, not a hardware controller.

**Exercises:** verify inertia symmetry; compare gravity torque at different configurations; explain payload effects; explain why kinematics alone cannot predict actuator torque.

# 7. Robot Control

A controller compares desired and measured state: e(t) = r(t) - y(t).

$$u(t)=K_p e(t)+K_i\\int e(t)dt+K_d\\frac{de(t)}{dt}$$

Proportional action responds to present error; integral action to accumulated error; derivative action to error rate and can amplify noise. Practical controllers need output limits, anti-windup, derivative filtering, correct sample time, and a clear controlled variable.

The Python lab includes discrete PID with integral clamping. It is not a motor driver, safety controller, or substitute for vendor-approved control software. Separate task planning, trajectory generation, joint servo control, motor drives, and independent safety-rated functions. Heavy UI and perception work must not block a hard real-time control loop.

**Exercises:** explain Kp; describe integral windup; why filter derivative action; why use measured sample time; distinguish task planning from joint servo control.

# 8. Computer Vision, 3D Perception, and Sensors

Common sensors include RGB/RGB-D cameras, LiDAR, encoders, IMUs, force/torque sensors, and tactile sensors.

For a pinhole camera, a depth pixel (u,v) with depth Z is back-projected as:

$$X=(u-c_x)Z/f_x,\\quad Y=(v-c_y)Z/f_y$$

The point is in the camera optical frame, not automatically the robot base frame. Apply a calibrated camera-to-robot transform. Check depth units, invalid pixels, intrinsics, distortion, timestamps, and calibration.

Point clouds are 3D samples; meshes represent surfaces using vertices and faces. Filtering, downsampling, segmentation, normal estimation, registration, and geometric inspection are common. See the Open3D course for practical code.

A simple inverse-variance weighted scalar estimate is:

$$\\hat x=\\frac{\\sum_i x_i/\\sigma_i^2}{\\sum_i 1/\\sigma_i^2}$$

This assumes compatible measurements and independent, unbiased Gaussian errors. Real systems may require Kalman filters, extended/unscented Kalman filters, or factor graphs.

**Exercises:** back-project a depth pixel; explain intrinsic versus extrinsic calibration; fuse two scalar measurements; explain timestamp mismatch.

# 9. Robotics Software: Python, C++, ROS 2, and MoveIt 2

ROS 2 communication primitives:
- Nodes: logical processing components.
- Topics: asynchronous message streams.
- Services: short request/response operations.
- Actions: long-running tasks with feedback, cancellation, and results.
- TF2: time-aware coordinate transforms.
- URDF/Xacro: robot links, joints, and geometry.
- ros2_control: controller and hardware-interface architecture.

MoveIt 2 uses the robot model, planning group, end-effector link, current state, planning scene, kinematics plugin, and planning pipeline to compute candidate motions.

Before planning, verify robot description, joint limits, planning group, TCP, fresh joint states, TF frames, timestamps, and collision objects. Before execution, validate the trajectory, controller availability, joint-name ordering, and operational preconditions. Monitor feedback and handle cancellation and errors.

A planning success is not an execution success. Keep mathematical code independent of ROS adapters, validate external data at system boundaries, and log frames, units, timestamps, and failure reasons.

**Exercises:** choose topic/service/action for example interactions; explain stale joint states; design testable painting-robot modules; list planning-failure log fields.

# 10. Simulation and Digital Twins

Gazebo, MuJoCo, and Isaac Sim support testing robot models, sensors, collision geometry, trajectories, and application logic. Model quality depends on joint axes, limits, link geometry, mass properties, TCP, collision models, sensor placement, and timing assumptions.

The sim-to-real gap can arise from friction, backlash, compliance, payload, calibration, latency, contact physics, and sensor noise. Simulation reduces risk; it does not guarantee physical behavior.

**Exercises:** identify five sim-to-real mismatch sources; explain visual versus collision geometry; design a painting simulation checklist; explain why tool changes require revalidation.

# 11. Industrial Robotics and Applications

Applications include painting, welding, pick-and-place, assembly, inspection, machine tending, and conveyor tracking.

For painting, consider product pose, TCP stand-off, spray direction, Cartesian path accuracy, process speed, overlap, reachability, robot/tool/hose clearance, conveyor timing, paint-system interlocks, repeatability, and coating-quality measurements.

A geometrically correct path may still be unsuitable if spray angle, distance, velocity, or process timing is wrong. Multi-robot cells add shared-frame calibration, robot-to-robot collision checking, scheduling, resource arbitration, and recovery planning.

**Exercises:** why path accuracy alone does not guarantee paint quality; what constraints a moving conveyor adds; how individually reachable robots can conflict; define measurable acceptance criteria.

# 12. AI and Intelligent Robotics

AI supports object recognition, pose proposals, scene understanding, anomaly detection, grasp proposals, and task planning. Deep learning detects semantic features; calibrated geometry estimates metric pose; planners enforce motion constraints; learned policies propose actions.

AI does not remove the need for correct frames, units, physical constraints, collision checking, or runtime safety. Track confidence and uncertainty, validate model outputs, test out-of-distribution cases, record model versions, and keep safety interlocks independent of model output.

**Exercises:** give three AI applications; why a bounding box is not a calibrated 6D pose; validate a learned grasp proposal; explain why safety must not depend solely on a learned policy.

# 13. Integrated Python Laboratory

The companion script implements rotation and homogeneous-transform validation, planar two-link FK/IK/Jacobian, quintic trajectories, discrete PID with integral clamping, simplified two-link dynamics, A* on a 2D occupancy grid, depth-pixel back-projection, and inverse-variance sensor fusion.

The companion test file is the executable answer key. Implement exercises independently before using the reference implementation.

~~~bash
python python_exercises/course_06_robotics_foundations.py
python -m unittest discover -s python_exercises -p "test_course_06*.py" -v
~~~

# 14. Integrated Assignment — Validated Robotic Painting Cell

Build a simulation-only workflow:
1. Define World, robot base, product, camera, and TCP frames.
2. Generate TCP target poses on a product surface.
3. Transform targets into the robot planning frame.
4. Solve IK and verify each solution using FK.
5. Check joint limits and singularity metrics.
6. Plan approach and process motion using suitable representations.
7. Check robot, tool, product, fixture, and environment collision geometry.
8. Time-parameterize the path under configured limits.
9. Simulate tracking error.
10. Report the first failed waypoint and reason.
11. Add tests for transform round trips, IK residuals, limits, and collision edge cases.
12. Document model limitations before proposing hardware deployment.

Deliver readable Python modules, unit tests, frame/unit documentation, test results, visualization, and at least three deliberately introduced faults with failure analysis. Hardware commissioning is outside this assignment.

# 15. Examination

Answer before consulting the executable answer tests.

## Concepts
1. What information must accompany a 3D point to make it unambiguous?
2. Explain FK versus IK.
3. Why can a valid IK solution still produce an infeasible motion?
4. What does the Jacobian represent?
5. What is a kinematic singularity?
6. Distinguish a path from a trajectory.
7. Why is C-space useful for collision planning?
8. What physical effects appear in the manipulator dynamics equation?
9. What is integral windup?
10. Why must a depth point be transformed before use as a robot-base target?
11. When is a ROS 2 action preferable to a service?
12. Why does simulation not guarantee real-world success?
13. Give two AI applications and two constraints that must be independently validated.
14. Why is painting path accuracy insufficient to guarantee coating quality?

## Numerical and coding
15. For L1=1.0 m, L2=0.8 m, q1=30 degrees, q2=60 degrees, calculate end-effector XY.
16. Recover an IK solution and verify it with FK.
17. Evaluate the Jacobian determinant at q2=0 and explain the result.
18. Generate a quintic trajectory from 0 to 1 radian over 2 seconds and check endpoint velocity and acceleration.
19. Fuse measurements 10 (variance 1) and 14 (variance 4).
20. Find an A* path around an obstacle and verify no returned cell is occupied.

## Engineering judgment
21. A planner succeeds but the robot does not move. Which integration layers do you inspect?
22. A simulated painting path misses the physical surface. List at least six possible causes.
23. A camera target shifts after wrist rotation. Which calibration or transform errors do you investigate?
24. Why are collision-free sampled waypoints insufficient proof of continuous collision freedom?
25. Propose staged validation from offline tests through simulation to approved commissioning.

The numerical and coding answers are verified by the companion test file. Conceptual answers should be graded for reasoning, assumptions, units, and separation of planning from execution. These educational models are not substitutes for full rigid-body simulation, continuous collision checking, production planning, calibrated hardware, safety-rated systems, or manufacturer-approved commissioning.
