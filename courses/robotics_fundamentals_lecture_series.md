# Robotics Fundamentals — Modern Lecture Series

**Level:** introductory undergraduate to early graduate  
**Prerequisites:** algebra, trigonometry, and basic programming; calculus and linear algebra are developed alongside the course  
**Environment:** Python 3.10.x and NumPy  
**Structure:** 12 lectures, worked derivations, exercises, and a tested Python laboratory

This is the foundational entry point to the repository. It complements, rather than replaces, the existing integrated crash course and specialized courses.

> **Conventions:** right-handed frames, SI units, column vectors, radians in mathematics, and active rotations unless stated otherwise. The transform {}^A T_B maps coordinates in frame B into frame A: {}^A p={}^A T_B {}^B p. Every spatial quantity must identify its frame and unit.

## Learning outcomes

Students will be able to:
1. Explain robot mechanisms, actuators, sensors, and task specifications.
2. Use units, vectors, matrices, and numerical linear algebra.
3. Represent and compose 3D rotations and rigid-body poses.
4. Explain links, joints, degrees of freedom, workspace, and configuration space.
5. Derive homogeneous transformations and simple FK/IK equations.
6. Explain Jacobians, singularities, statics, and dynamics.
7. Distinguish paths, trajectories, feedback control, and execution.
8. Build a small tested Python model and state its limitations.

---

# Lecture 1 — Robot Systems, Mechanisms, and Tasks

A robot is a physical system, not merely a manipulator. Separate its mechanism (links, joints, bearings, transmissions, end effector), actuation (motors and drives), sensing (encoders, cameras, force/torque sensors, IMUs), computation (controller and application software), environment (fixtures, products, people, obstacles), and task.

A serial manipulator is a chain of rigid links connected by joints:
- **Revolute (R):** one rotational coordinate.
- **Prismatic (P):** one translational coordinate.
- **Fixed:** no relative motion.

A seven-joint arm has seven joint coordinates, but a rigid-body pose has at most six independent dimensions: three translations and three rotations. Joint count, mechanism DoF, actuated DoF, and task-space DoF are not interchangeable.

A task specification should define target geometry and frame, position/orientation tolerances, speed, payload, tool properties, forbidden regions, sensing assumptions, acceptance criteria, and recovery behavior.

**Worked example — painting:** a valid painting operation needs a surface-relative TCP pose, stand-off distance, tool-axis direction, path speed, overlap, collision constraints, process timing, and a validated execution interface. “Reach this point” is not a complete process specification.

**Exercises:** Explain why a reachable pose may still be unsuitable. Distinguish a robot arm from a complete robot cell. Identify the physical and software elements needed for a painting task.

# Lecture 2 — Units, Vectors, and Coordinate Geometry

Use SI units: position m, angle rad, linear velocity m/s, angular velocity rad/s, acceleration m/s², force N, torque N·m, mass kg, time s. CAD files often use millimeters while robot models use meters: 1 mm = 0.001 m.

Dimensional analysis rejects invalid equations. Velocity is distance divided by time; adding a length to a time is meaningless.

A 3D vector is expressed relative to a declared basis:
\[
p=\begin{bmatrix}x\\y\\z\end{bmatrix}.
\]
The dot product $a\cdot b=a^Tb=\|a\|\|b\|\cos\theta$ supports projections and angle calculations. The cross product $a\times b$ is perpendicular to both vectors under the right-hand rule.

A point and a free vector behave differently under translation. For a rigid transform $(R,t)$:
\[
p_A=Rp_B+t,\qquad v_A=Rv_B.
\]
Translation affects a point but not a free direction vector.

**Worked example:** rotate point $[0.2,0.1,0]^T$ by +90° around Z, then translate by $[1,0,0]^T$ m. Result: $[0.9,0.2,0]^T$ m.

**Lab:** implement unit conversions, dot/cross products, and point transforms. Verify the right-hand rule and dimensional consistency.

# Lecture 3 — Linear Algebra and Numerical Methods

Matrices represent rotations, Jacobians, inertia, calibration systems, and least-squares estimation. Matrix multiplication is generally noncommutative: $AB\ne BA$.

Many robotics problems reduce to $Ax=b$. For a square, well-conditioned system, use a numerical solver rather than explicitly computing $A^{-1}$. For noisy, overdetermined measurements:
\[
x^*=\arg\min_x\|Ax-b\|_2^2.
\]
This is a foundation for calibration and parameter estimation.

Rank measures independent rows/columns. Singular values reveal directions of amplification or loss. The condition number estimates sensitivity to perturbations. A matrix may be invertible but poorly conditioned.

**Worked exercise:** solve two linear equations, perturb one measurement, and compare the solution change. Explain why sensor noise can be amplified by a poorly conditioned calibration problem.

# Lecture 4 — Rotations and Orientation in 3D

A proper rotation matrix satisfies $R^TR=I$ and $\det(R)=+1$. The determinant condition distinguishes a rotation from a reflection.

\[
R_z(\theta)=
\begin{bmatrix}
\cos\theta&-\sin\theta&0\\
\sin\theta&\cos\theta&0\\
0&0&1
\end{bmatrix}.
\]
Rotations about different axes do not generally commute.

Euler angles and RPY are convention-dependent. Always state intrinsic/extrinsic interpretation, axis sequence, active/passive interpretation, and units. Unit quaternions avoid Euler coordinate singularities but require unit norm; $q$ and $-q$ represent the same rotation. Quaternion component ordering differs between libraries.

**Related practical material:** [RPY and Quaternion exercises](../python_exercises/course_05_rpy_quaternion.py).

**Lab:** compose rotations in two different orders; verify orthogonality and determinant; compare Euler and quaternion representations while respecting each library's convention.

# Lecture 5 — Rigid-Body Pose and Homogeneous Transforms

A point has position; a rigid-body pose includes position and orientation. A homogeneous transform is:
\[
{}^AT_B=\begin{bmatrix}{}^AR_B&{}^At_B\\0&1\end{bmatrix},
\qquad {}^A\tilde p={}^AT_B\,{}^B\tilde p.
\]
Composition:
\[
{}^AT_C={}^AT_B\,{}^BT_C.
\]
The rightmost transform acts first. For a proper rigid transform:
\[
T^{-1}=\begin{bmatrix}R^T&-R^Tt\\0&1\end{bmatrix}.
\]

If product frame C and robot base R are both known in world frame W:
\[
{}^RT_C=({}^WT_R)^{-1}{}^WT_C,\qquad
{}^RT_{TCP}={}^RT_C\,{}^CT_{TCP}.
\]
Do not add or subtract RPY components as a substitute for rotation composition.

**Lab:** compose a CAD → World → Robot Base transform chain. Verify inverse consistency, point round-trips, and frame cancellation.

# Lecture 6 — Robot Mechanisms, DoF, Workspace, and C-space

A robot configuration is represented by generalized coordinates $q=[q_1,\ldots,q_n]^T$. Revolute coordinates are angles; prismatic coordinates are translations. Joint limits constrain the allowed configurations.

- **Workspace:** physical space reachable by a point on the robot, often the TCP.
- **Configuration space:** set of possible robot joint configurations.
- **Reachable workspace:** positions or poses attainable under the model and constraints.

Closed chains and mechanical constraints can reduce independent DoF. Collision checking must account for the robot's full geometry and swept motion, not just the TCP point.

**Exercise:** sketch a planar 2R workspace; identify extended and folded configurations; explain why a point inside a rough workspace boundary may not be reachable at a requested orientation.

# Lecture 7 — Forward Kinematics and Robot Geometry

Forward kinematics maps joint coordinates to end-effector pose: $T_{TCP}=f(q)$.

For a planar two-link arm:
\[
x=L_1\cos q_1+L_2\cos(q_1+q_2),\quad
y=L_1\sin q_1+L_2\sin(q_1+q_2).
\]

The standard Denavit–Hartenberg (DH) transform is:
\[
A_i=R_z(\theta_i)T_z(d_i)T_x(a_i)R_x(\alpha_i).
\]
The four parameters are $(a_i,\alpha_i,d_i,\theta_i)$. Standard and modified DH conventions differ; never combine parameters from one with a matrix from the other.

An alternative is product of exponentials:
\[
T(q)=e^{[S_1]q_1}\cdots e^{[S_n]q_n}M.
\]
It uses joint screw axes and the matrix exponential.

**Lab:** implement planar FK and a standard-DH transform. Check the zero-configuration case and compare analytic output to numerical code.

# Lecture 8 — Inverse Kinematics

Inverse kinematics solves $f(q)=T_{desired}$. A target can have no solution, one solution, or multiple solutions. Every candidate must be checked for position/orientation residual, joint limits, collision, singularity, and continuity.

For a planar 2R arm:
\[
c_2=\frac{x^2+y^2-L_1^2-L_2^2}{2L_1L_2},\quad
q_2=\operatorname{atan2}(\pm\sqrt{1-c_2^2},c_2),
\]
\[
q_1=\operatorname{atan2}(y,x)-
\operatorname{atan2}(L_2\sin q_2,L_1+L_2\cos q_2).
\]
A solution exists only when $|c_2|\le1$ within numerical tolerance.

A numerical update may use $\Delta q=J^+\Delta x$. Damped least squares uses:
\[
\Delta q=J^T(JJ^T+\lambda^2I)^{-1}\Delta x.
\]
Damping can improve local numerical behavior; it does not guarantee global convergence, collision freedom, or task success.

**Lab:** calculate both elbow branches, reconstruct each with FK, reject unreachable targets, and report residuals.

# Lecture 9 — Jacobians, Differential Kinematics, and Singularities

The Jacobian maps joint velocity to end-effector velocity: $\dot{x}=J(q)\dot{q}$. Its exact meaning depends on whether the output is planar velocity, geometric velocity, or spatial twist, and on the chosen frame.

A singularity occurs when the Jacobian loses rank. Some instantaneous Cartesian directions become unavailable; other directions may require very large joint rates. For general Jacobians, use rank, singular values, and condition number rather than relying on a determinant.

Manipulability summarizes local motion capability, but depends on task-space scaling and the selected metric. Mixing meters and radians without scaling can make a condition number misleading.

**Lab:** calculate singular values across a grid of 2R configurations and identify the singular boundary.

# Lecture 10 — Statics, Forces, and Wrenches

Force is measured in newtons and torque in newton-metres. The moment of a force about point O is:
\[
\tau_O=r\times F.
\]
Under consistent twist/wrench and Jacobian conventions, virtual work gives:
\[
\tau=J^TF.
\]
The wrench reference point and coordinate frame must match the Jacobian convention.

Static equilibrium balances gravity, external loads, and other modeled effects. A kinematic model alone cannot establish required actuator torque.

**Worked example:** a 10 N force perpendicular to a 0.25 m lever arm produces 2.5 N·m of moment.

# Lecture 11 — Dynamics, Actuators, and Physical Limits

A common manipulator model is:
\[
M(q)\ddot q+C(q,\dot q)\dot q+g(q)+\tau_f=\tau+\tau_{ext}.
\]
Here $M$ is the mass matrix, $C\dot q$ velocity-dependent terms, $g$ gravity, $\tau_f$ friction, and $\tau$ actuator torque. State the sign convention for external torque.

Physical systems also include motor/gear inertia, transmission efficiency, backlash, current/voltage/thermal limits, compliance, vibration, cable forces, payload uncertainty, and drive bandwidth.

Rotary mechanical power is $P=\tau\omega$. Motor selection requires torque, speed, power, duty cycle, and thermal analysis over the complete motion, not just peak torque.

**Exercise:** calculate power from torque and angular velocity; explain why a peak motor rating is not a continuous rating.

# Lecture 12 — Paths, Trajectories, Control, Sensors, and Validation

A **path** is geometric. A **trajectory** adds time: $q(t),\dot q(t),\ddot q(t)$. A geometric path can violate velocity, acceleration, jerk, torque, or process constraints when time-parameterized.

A teaching PID model is:
\[
e(t)=q_d(t)-q(t),\quad
u(t)=K_pe(t)+K_i\int e(t)dt+K_d\dot e(t).
\]
Real control must address sampling, filtering, saturation, integral windup, delay, noise, stability margins, and controller architecture. This is not a hardware tuning prescription.

Encoders measure joint motion; cameras provide image/depth data; force sensors measure interaction; IMUs measure inertial signals. Measurements have noise, bias, latency, calibration error, and timestamps. State estimation combines models and measurements but does not eliminate uncertainty.

**Validation ladder:** unit tests → property tests → offline data → simulation → hardware-in-the-loop → controlled physical validation under approved procedures. Passing an earlier stage does not certify a later one.

**Final lab:** build a small 2R pipeline: FK → IK → Jacobian → quintic trajectory → numerical checks. Submit assumptions, units, residuals, singularity discussion, test evidence, and limitations.

---

## Companion Python laboratory

[Reference implementations](../python_exercises/course_01_robotics_fundamentals.py) cover unit conversion, vector operations, rotations, homogeneous transforms, standard DH, 2R FK/IK/Jacobian, and quintic trajectories.

Run from the repository root in the Python 3.10.x environment:

~~~bash
python python_exercises/course_01_robotics_fundamentals.py
python -m unittest discover -s python_exercises -p "test_course_01*.py" -v
~~~

Tests include transform round-trips, rotation invariants, FK/IK consistency, unreachable targets, finite-difference Jacobian verification, DH checks, and trajectory boundary conditions. They validate only the tested educational functions.

## Exercises

1. Convert 425 mm to meters and 90 degrees to radians.
2. For $a=[1,2,0]^T$ and $b=[0,1,3]^T$, calculate dot and cross products.
3. Explain why rotations about different axes do not generally commute.
4. Derive the inverse of a homogeneous rigid transform.
5. For $L_1=1.0$ m, $L_2=0.8$ m, $q=[30^\circ,60^\circ]$, calculate 2R FK.
6. Solve IK for that position and verify both branches with FK.
7. Explain the physical meaning of a Jacobian singular value approaching zero.
8. Distinguish a path from a time-parameterized trajectory.
9. Calculate the moment from a 10 N perpendicular force on a 0.25 m lever.
10. List five physical effects omitted by an ideal rigid-link kinematic model.

## Selected answers and checks

- 425 mm = 0.425 m; 90° = $\pi/2$ rad.
- $a\cdot b=2$ and $a\times b=[6,-3,1]^T$.
- The 2R FK position is approximately $(0.8660,1.3000)$ m.
- A 10 N perpendicular force at 0.25 m produces 2.5 N·m.
- Verify each IK branch by substituting it into FK and calculating the Cartesian residual.

## Primary references and further study

The lecture text is independently written; these sources are recommended for deeper study, not reproduced here.

- [Stanford Engineering Everywhere — CS223A](https://see.stanford.edu/Course/CS223A) — geometry, kinematics, statics, dynamics, planning, and control.
- [Princeton — Introduction to Robotics](https://irom-lab.princeton.edu/intro-to-robotics/) — planning, feedback control, state estimation, and learning.
- [University of Freiburg — Introduction to Robotics, 2026/27](https://rl.informatik.uni-freiburg.de/teaching/ws26/ws26/robotics/) — transforms, trajectories, sensing, mapping, FK/IK, Jacobians, dynamics, and control.
- [Modern Robotics — online book resources](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) — screw theory, kinematics, dynamics, trajectories, planning, and control.
- [ROS 2 Jazzy tutorials](https://docs.ros.org/en/jazzy/Tutorials.html) — nodes, topics, services, actions, TF2, URDF, RViz, testing, and simulation.
