# Advanced Robot Motion Planning and Control for Redundant Manipulators

**Course 15 | Advanced undergraduate / graduate / robotics engineer**  
**Primary language:** Python 3.10+  
**Core dependency:** NumPy  
**Prerequisites:** Courses 1–14, rigid transforms, matrix calculus, numerical optimization, basic control theory.

This course studies how to make a redundant industrial manipulator move safely and smoothly while satisfying a task. The running example is a 7-DOF arm performing a Cartesian painting task near joint limits, singularities, and obstacles.

> **Central engineering idea:** a robot must not merely reach the target. It must reach it with a well-conditioned configuration, preserve task accuracy, respect constraints, avoid collisions, and remain controllable throughout the motion.

## Learning outcomes

By the end, students should be able to:
1. Explain kinematic redundancy and the dimension of a manipulator's null space.
2. Derive a geometric Jacobian from screw axes and implement forward kinematics for a serial revolute chain.
3. Use a pseudoinverse or damped least squares for differential inverse kinematics.
4. Project secondary objectives into the null space without intentionally changing the primary task to first order.
5. Build joint-limit and singularity-margin objectives and understand their numerical limitations.
6. Explain and implement the main ideas behind RRT-Connect and RRT*.
7. Optimize a path while preserving collision clearance and task constraints.
8. Distinguish position control, impedance control, and force control.
9. Design a real-time control architecture with bounded computation and explicit failure behavior.
10. Validate a complete Cartesian painting path before any hardware execution.

## Setup

~~~bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install numpy
python python_exercises/course_08_redundant_motion_control.py
python -m unittest discover -s python_exercises -p "test_course_08*.py" -v
~~~

The reference code intentionally uses NumPy and small, inspectable examples. It is an educational foundation, not a certified robot controller or a replacement for a vendor kinematics, collision, or safety stack.

# 1. What is kinematic redundancy?

A manipulator is kinematically redundant for a task when it has more independent joint degrees of freedom than the task requires locally.

For a 7-DOF arm:
- A position-only task has 3 task dimensions. Away from singularities, the instantaneous self-motion dimension is \(7-3=4\).
- A full pose task has 6 task dimensions. Away from singularities, the instantaneous self-motion dimension is \(7-6=1\).

More generally:

\[
\dim(\mathcal{N}(J))=n-\operatorname{rank}(J)
\]

where \(J\in\mathbb{R}^{m\times n}\) is the task Jacobian and \(\mathcal{N}(J)\) is its null space.

Redundancy does not mean the robot can move arbitrarily while keeping its TCP fixed. Only joint velocities in the Jacobian null space preserve the selected task to first order:

\[
J(q)\dot q=0
\]

**Important:** rank can drop at singular configurations. The null-space dimension can therefore change. A 7-DOF arm is not guaranteed to have a one-dimensional full-pose null space at every configuration.

### Exercise 1

For a 7-DOF arm, calculate the generic null-space dimension for position-only and full-pose tasks. Then explain what happens if the Jacobian rank falls by one.

# 2. Product-of-exponentials kinematics and the geometric Jacobian

A revolute joint axis can be represented by a unit direction \(\omega\) and a point \(p\) on the axis. Its space screw axis is:

\[
S=\begin{bmatrix}\omega\\v\end{bmatrix},\qquad v=-\omega\times p
\]

For a serial manipulator with home end-effector transform \(M\), the product-of-exponentials formula is:

\[
T(q)=e^{[S_1]q_1}e^{[S_2]q_2}\cdots e^{[S_n]q_n}M
\]

For a revolute screw with unit \(\omega\), Rodrigues' formula gives the rotation:

\[
R=I+\sin\theta[\omega]_\times+(1-\cos\theta)[\omega]_\times^2
\]

and the translation:

\[
t=(I\theta+(1-\cos\theta)[\omega]_\times+
(\theta-\sin\theta)[\omega]_\times^2)v
\]

The space Jacobian column for joint \(i\) is the screw axis transformed by the adjoint of all preceding joint transforms:

\[
J_{s,i}=\operatorname{Ad}_{T_{i-1}}S_i
\]

For a space twist ordered as \([\omega;v]\), the adjoint is:

\[
\operatorname{Ad}_{T}=
\begin{bmatrix}R&0\\[t]_\times R&R\end{bmatrix}
\]

The reference Python lab implements these equations and returns the translational Jacobian rows for a position-only task. The implementation assumes revolute joints and normalized axis directions.

### Exercise 2

1. Derive \(v=-\omega\times p\).
2. Verify the Jacobian with central finite differences.
3. Explain why a position-only Jacobian has three rows, while a full spatial geometric Jacobian has six.
4. Explain why mixing the \([\omega;v]\) and \([v;\omega]\) conventions silently corrupts calculations.

# 3. Differential IK: pseudoinverse and damped least squares

For a desired Cartesian velocity \(\dot x_d\):

\[
\dot x=J(q)\dot q
\]

The minimum-norm solution for a full-row-rank Jacobian is:

\[
\dot q=J^\dagger\dot x_d
\]

Near singularities, the pseudoinverse can produce very large joint velocities. Damped least squares uses:

\[
J^\#_\lambda=J^T(JJ^T+\lambda^2I)^{-1}
\]

\[
\dot q=J^\#_\lambda\dot x_d
\]

Damping limits amplification in poorly conditioned directions. It also introduces task-space error: \(JJ^\#_\lambda\) is not generally the identity.

Do not call the damped matrix an exact null-space projector. For an exact orthogonal projector at a chosen numerical rank, use the Moore–Penrose pseudoinverse:

\[
N=I-J^\dagger J
\]

Then \(JN\approx0\), within numerical tolerance and the selected singular-value cutoff.

### Exercise 3

Plot joint-velocity norm against the smallest singular value for both pseudoinverse and damped least-squares solutions. Explain the trade-off between tracking accuracy and bounded joint motion.

# 4. Null-space optimization

A redundant robot can use its remaining degrees of freedom to improve a secondary objective while preserving the primary task to first order:

\[
\dot q=J^\dagger\dot x_d + kN\nabla h(q)
\]

Here \(h(q)\) is a scalar objective to maximize, \(k\) is a gain, and \(N=I-J^\dagger J\).

Possible objectives include:
- distance from joint limits;
- manipulability or minimum singular-value margin;
- clearance from obstacles;
- preferred elbow posture;
- cable or hose management;
- reduced energy or joint motion.

The projector is local. Finite steps, changing Jacobians, active constraints, damping, and numerical rank thresholds can cause task drift. Always recompute FK and validate the task after integrating a joint update.

## 4.1 Joint-limit avoidance

One illustrative barrier-like objective is:

\[
h_{lim}(q)=-\sum_i\left(
\frac{1}{(q_i-l_i)^2}+\frac{1}{(u_i-q_i)^2}
\right)
\]

for \(l_i<q_i<u_i\). Its gradient points away from either limit. This function becomes extremely steep near a boundary, so a real implementation must enforce a safety margin, bound the gradient, and handle infeasible or already-invalid states explicitly.

## 4.2 Singularity avoidance

A useful local metric is the smallest singular value:

\[
h_{sing}(q)=\sigma_{min}(J(q))
\]

Increasing it can improve the weakest instantaneous task direction. However:
- it depends on task scaling and units;
- singular values can be nonsmooth when values coincide;
- a finite-difference gradient is sensitive to step size;
- maximizing it alone may pull the arm away from a useful posture or obstacle clearance.

A production objective should normalize task dimensions and balance multiple goals.

### Exercise 4

Implement a weighted objective combining joint-limit margin and singularity margin. Compare:
- primary task only;
- primary task plus joint-limit avoidance;
- primary task plus both secondary objectives.

Measure TCP error after each finite update. Do not assume the projector makes a large finite step task-invariant.

# 5. Joint constraints and constrained optimization

A null-space gradient is not a hard constraint. It does not guarantee that a finite update stays within joint limits.

A constrained differential IK problem can be written as a quadratic program:

\[
\min_{\dot q}\frac12\|J\dot q-\dot x_d\|_W^2+
\frac{\mu}{2}\|\dot q\|^2
\]

subject to velocity and position-derived bounds:

\[
\dot q_{min}\le\dot q\le\dot q_{max}
\]

\[
q_{min}+m\le q+\Delta t\dot q\le q_{max}-m
\]

where \(m\) is a joint-limit safety margin.

Collision avoidance can add linearized distance constraints. If \(d(q)\) is a signed distance and \(\dot d=\nabla d(q)^T\dot q\), one common local safety condition is:

\[
\nabla d(q)^T\dot q\ge-\alpha(d(q)-d_{safe})
\]

This is a local approximation. It relies on a meaningful distance gradient and does not replace continuous collision checking.

**Teaching requirement:** students must identify which constraints are hard constraints and which are merely soft penalties. Clipping a joint update after solving an unconstrained optimization problem can invalidate the task solution.

# 6. Singularity analysis for a 7-DOF arm

Use the singular value decomposition:

\[
J=U\Sigma V^T
\]

The singular values quantify local motion capability in orthogonal task directions. A small \(\sigma_{min}\) means at least one task direction requires large joint motion for a unit task displacement.

A condition number \(\sigma_{max}/\sigma_{min}\) is meaningful only when \(\sigma_{min}>0\), and it can be misleading if task units are mixed. For a full-pose Jacobian, translational rows use metres while rotational rows use radians. Introduce a characteristic length or task weighting before interpreting singular values.

### Exercise 5

Create a singularity monitor that records \(\sigma_{min}\), condition number, and the direction associated with the smallest singular value. Define a warning threshold based on a documented robot-specific validation process, not an arbitrary universal number.

# 7. RRT-Connect: bidirectional exploration

RRT-Connect grows two trees: one from the start and one from the goal. Each iteration:
1. Sample a configuration.
2. Extend one tree toward the sample.
3. Attempt to connect the other tree toward the new node.
4. Swap the tree roles.
5. Reconstruct a path if the trees connect.

The algorithm can find a feasible path efficiently in many high-dimensional spaces, but it is not asymptotically optimal. Its success depends on sampling, distance metrics, interpolation, collision checking, and problem geometry.

For a robot, a configuration is a joint vector \(q\), not an end-effector point. The configuration-space collision checker must include robot links, self-collision, tool, payload, and environment.

# 8. RRT*: improving path cost

RRT* adds neighborhood-based parent selection and rewiring:
- choose a low-cost collision-free parent among nearby nodes;
- add the new node;
- attempt to rewire nearby nodes through the new node if cost improves.

Under suitable assumptions, RRT* is asymptotically optimal. That theoretical property does not guarantee a good path in a finite runtime budget, nor does it guarantee that a path is smooth, dynamically feasible, or safe under model uncertainty.

### Exercise 6

Compare RRT-Connect and RRT* using the same configuration-space distance, collision checker, random seeds, and time budget. Report success rate, path cost, number of collision checks, and runtime. Do not compare only the shortest successful path.

# 9. Trajectory optimization and path smoothing

A geometric path is not yet an executable trajectory. Optimization may improve:
- path length;
- clearance;
- smoothness;
- joint velocity and acceleration;
- distance from singularities;
- process consistency.

A generic objective can combine terms:

\[
J_{total}=w_lJ_{length}+w_sJ_{smooth}
+w_cJ_{clearance}+w_mJ_{manipulability}
\]

Weights have units and scaling implications. Normalize terms or define their units before tuning weights.

A smoothed path must be revalidated. Collision-free waypoints do not imply collision-free interpolation between them. A trajectory must additionally satisfy velocity, acceleration, jerk, torque, and controller constraints.

For painting, geometric fidelity is itself a hard process constraint: smoothing must not move the TCP away from the required surface path or change the spray orientation beyond the process tolerance.

### Exercise 7

Implement a shortcutting operation for a collision-free path. Every proposed shortcut must be checked along the entire segment. Compare path length and clearance before and after. Then add a maximum Cartesian deviation constraint for a painting path.

# 10. Cartesian impedance and force control

Position control asks the robot to follow a desired pose. Impedance control specifies a relationship between position error and interaction force:

\[
F=M_d\ddot e+D_d\dot e+K_de
\]

where \(M_d,D_d,K_d\) are desired inertia, damping, and stiffness matrices. This equation describes a target mechanical behavior; it is not by itself a complete robot torque controller.

A common task-space wrench relation is:

\[
\tau=J^TF
\]

This maps a Cartesian wrench to joint torques through virtual work, subject to the chosen Jacobian convention and model assumptions. Gravity, Coriolis, friction, actuator dynamics, torque limits, and contact stability still matter.

Force control regulates measured contact force. Hybrid position/force control can constrain position in some task directions and force in others. It requires calibrated force/torque sensing, correct frame transforms, filtering, contact detection, and robust safety limits.

**Painting application:** spray painting is often primarily a non-contact process. Do not assume contact-force control is needed for spraying. Impedance/force methods are relevant to contact tasks such as surface following with a probe, sanding, polishing, or controlled tool contact. For non-contact spraying, stand-off distance and orientation are usually managed through geometry and motion control.

### Exercise 8

Simulate a one-dimensional mass-spring-damper impedance response. Vary stiffness and damping, and explain the effect on overshoot and settling. Then explain why the simulation does not establish safe hardware gains.

# 11. Real-time motion control architecture

A robust architecture separates:
- perception and scene updates;
- task and path generation;
- planning and validation;
- trajectory time parameterization;
- real-time controller;
- independent safety-rated functions;
- telemetry, diagnostics, and fault handling.

The real-time loop should have a bounded execution budget. Expensive global planning, mesh processing, or unbounded optimization should not run in a hard real-time servo callback.

At each control cycle, the system needs:
- a monotonic timestamp and measured sample interval;
- fresh, frame-consistent robot state;
- validated command limits;
- a defined response to stale or invalid data;
- bounded computation and memory behavior;
- explicit fault and stop handling.

A missed deadline is a control-system event, not merely a log message. The response must be defined by the robot and safety architecture. Python is excellent for education, prototyping, orchestration, and offline analysis, but a standard Python process is not automatically hard real-time.

# 12. Integrated 7-DOF robotic painting capstone

Build a simulation-only pipeline:

1. Load the robot's calibrated kinematic model and joint limits.
2. Transform the CAD painting path into the robot base frame.
3. Generate TCP positions and orientations along the surface.
4. Solve each waypoint using differential IK with a continuity-aware seed.
5. Use null-space objectives to improve joint-limit and singularity margins.
6. Validate every joint-space edge against self-collision and work-cell geometry.
7. Plan approach and retreat motions with a sampling-based planner.
8. Time-parameterize the path under velocity and acceleration constraints.
9. Verify TCP deviation, stand-off, spray direction, and process speed.
10. Record metrics and the first failed stage for every rejected path.

### Required report

- Robot model, frame convention, units, and calibration assumptions.
- Joint and velocity limits, with safety margins.
- Jacobian convention and numerical rank threshold.
- Null-space objectives, gains, and task-drift measurements.
- Singular-value profile along the complete trajectory.
- Collision geometry and continuous-validation resolution or method.
- Planner settings, random seed, runtime, and collision-check count.
- Trajectory limits and measured peak values.
- Failure cases and reproducible test inputs.

**No physical execution is part of this capstone.** Hardware commissioning requires the manufacturer's supported stack, validated robot and tool models, site risk assessment, safety-rated protective functions, and approved procedures.

# 13. Examination

1. Define kinematic redundancy and derive the generic null-space dimension for a 7-DOF arm doing a position task.
2. Derive a revolute joint's screw axis from its axis direction and a point on the axis.
3. Explain the product-of-exponentials forward-kinematics formula.
4. Derive the space Jacobian columns using the adjoint transformation.
5. Explain the difference between the Moore–Penrose pseudoinverse and damped least squares.
6. Why is \(I-J^\dagger J\) an orthogonal projector under the usual numerical-rank assumptions?
7. Why is a damped inverse not an exact null-space projector?
8. Derive the gradient of the joint-limit barrier objective.
9. Explain how singularity avoidance can conflict with obstacle clearance or preferred posture.
10. Why does a null-space velocity not guarantee exact task preservation after a finite integration step?
11. Distinguish a soft joint-limit penalty from a hard joint-limit constraint.
12. Formulate a velocity-level QP for differential IK with joint position and velocity bounds.
13. Explain the role of a signed-distance gradient in a local collision-avoidance constraint.
14. Describe the SVD interpretation of a robot Jacobian.
15. Explain why a full-pose Jacobian needs task scaling before comparing singular values.
16. Describe the two-tree strategy used by RRT-Connect.
17. Explain parent selection and rewiring in RRT*.
18. Why is asymptotic optimality not a guarantee of a good finite-time path?
19. Why must a smoothed path be collision-checked again?
20. Distinguish geometric path planning from trajectory generation.
21. Explain the physical meaning of Cartesian impedance.
22. Derive the joint-torque mapping \(\tau=J^TF\) using virtual work.
23. Distinguish position, force, and impedance control.
24. Why is non-contact spray painting not automatically a force-control problem?
25. Explain why a global planner should not execute inside a hard real-time servo callback.
26. Define a safe response to stale robot state and missed control deadlines.
27. Design a validation report for a 7-DOF painting path that includes singularity, collision, process, and timing metrics.

**Suggested grading:** 25% derivations, 25% implementation, 25% tests and experimental evidence, 25% engineering report. Full credit requires explicit assumptions, units, frames, failure handling, and reproducibility.

## Safety statement

All code and exercises are offline educational material. They are not certified motion planners, safety functions, torque controllers, or commissioning procedures. Never connect the examples directly to a physical robot. Real deployment requires validated hardware-specific models, supported control interfaces, safety-rated systems, risk assessment, and qualified commissioning.
