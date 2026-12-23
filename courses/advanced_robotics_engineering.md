# Advanced Robotics Engineering: Mathematics to Working Algorithms

**Level:** Advanced undergraduate / graduate / robotics software engineer  
**Language:** Python 3.10+  
**Dependencies:** NumPy only  
**Prerequisites:** Linear algebra, calculus, coordinate transforms, introductory FK/IK, and basic Python.

This course extends the Complete Robotics Engineering Crash Course. Students derive, implement, test, and critique the algorithms rather than treating robotics libraries as black boxes.

## Learning contract

For every algorithm, students must submit:
1. A derivation with stated assumptions and units.
2. A readable Python implementation.
3. A numerical example with expected behavior.
4. Unit tests for normal, boundary, and failure cases.
5. A short explanation of numerical conditioning and limitations.
6. An application to a robotic painting cell.

The reference implementation is in \`python_exercises/course_07_advanced_algorithms.py\`; its executable answer checks are in \`python_exercises/test_course_07_advanced_algorithms.py\`.

~~~bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install numpy
python python_exercises/course_07_advanced_algorithms.py
python -m unittest discover -s python_exercises -p "test_course_07*.py" -v
~~~

# 1. Numerical foundations: conditioning, residuals, and stability

Robotics algorithms solve approximate numerical problems. Floating-point calculations introduce rounding; sensor measurements introduce uncertainty; geometric models are imperfect.

For a linear system \(Ax=b\), a residual is \(r=b-A\hat{x}\). A small residual is useful but does not alone guarantee an accurate solution: if \(A\) is ill-conditioned, small input errors can cause large output changes.

The condition number \(\kappa(A)=\|A\|\|A^{-1}\|\) measures sensitivity for nonsingular square matrices. Near-singular robot Jacobians are a physical and numerical concern.

Students must distinguish:
- **Model error:** the equations do not represent the physical system accurately.
- **Measurement error:** sensor values are noisy or biased.
- **Numerical error:** finite precision and ill-conditioned calculations affect results.
- **Algorithmic error:** an implementation or convergence method is incorrect.

**Lab:** construct a nearly singular matrix, solve it under small perturbations, and compare residual size with solution sensitivity.

# 2. Jacobians from first principles

For a differentiable mapping \(x=f(q)\), a small joint change gives:

\[
\Delta x \approx J(q)\Delta q,\qquad J_{ij}=\frac{\partial f_i}{\partial q_j}
\]

For a two-link planar arm:

\[
x=L_1\cos q_1+L_2\cos(q_1+q_2)
\]
\[
y=L_1\sin q_1+L_2\sin(q_1+q_2)
\]

Differentiate each output with respect to each joint to obtain the analytic Jacobian. Then independently approximate it using central finite differences:

\[
\frac{\partial f}{\partial q_j}\approx
\frac{f(q+h e_j)-f(q-h e_j)}{2h}
\]

Compare both matrices over many random configurations. A finite-difference Jacobian is a diagnostic tool, not automatically a better production model: its accuracy depends on step size and numerical noise.

**Exercises:** derive the two-link Jacobian by hand; implement central differences; sweep step size from \(10^{-2}\) to \(10^{-8}\); explain truncation error versus floating-point cancellation.

# 3. Iterative inverse kinematics with damped least squares

For a target position error \(e=x_d-f(q)\), the local linear model is:

\[
e\approx J(q)\Delta q
\]

The ordinary least-squares pseudoinverse update can become unstable near singularities. Damped least squares solves:

\[
\Delta q=J^T(JJ^T+\lambda^2I)^{-1}e
\]

The damping factor \(\lambda>0\) limits excessive joint updates. It trades exact local correction for numerical robustness. A step-size limit and a convergence tolerance are also required.

The reference lab implements iterative 2R position IK with:
- a configurable seed configuration;
- damped least-squares updates;
- a maximum joint-step norm;
- explicit convergence status and residual;
- iteration limits.

A converged answer is not necessarily the best physical solution. A production solver must also consider joint limits, collision, orientation, continuity, task constraints, and the robot's actual kinematic model.

**Exercises:** compare several seeds; approach a fully extended singular configuration; vary damping; plot residual versus iteration; explain why the solver may converge to different elbow configurations.

# 4. Manipulability and singularity analysis

For a task-space Jacobian \(J\), a common Yoshikawa manipulability measure is:

\[
w(q)=\sqrt{\det(JJ^T)}
\]

For a square planar 2R position Jacobian this equals \(|\det J|\). It approaches zero as the mechanism loses instantaneous motion capability in at least one task direction.

The singular values of \(J\) provide more information than a single scalar. The smallest singular value indicates the weakest locally achievable direction; the ratio of largest to smallest singular value is a condition measure when the smallest is nonzero.

**Exercises:** map manipulability over a grid of joint angles; identify singular sets; compare configurations with equal reach but different conditioning; explain why a single manipulability threshold is task- and scale-dependent.

# 5. Time parameterization: trapezoidal and quintic profiles

A geometric path does not specify speed. A trajectory assigns time, position, velocity, and acceleration.

For a rest-to-rest trapezoidal profile with acceleration \(a\), maximum speed \(v_{max}\), and distance \(D\), the acceleration time is limited by \(v_{max}/a\). If the distance is too short to reach \(v_{max}\), the profile becomes triangular.

A quintic polynomial:

\[
q(t)=c_0+c_1t+c_2t^2+c_3t^3+c_4t^4+c_5t^5
\]

can satisfy specified position, velocity, and acceleration at both endpoints. This is useful when smooth endpoint conditions matter.

The lab implements both profiles. Students must check endpoint conditions, monotonicity, peak velocity, and peak acceleration. Multi-joint synchronization requires a common duration or a more general time-scaling method.

**Exercises:** compare triangular and trapezoidal cases; double duration and measure peak speed/acceleration; solve quintic coefficients from six boundary conditions; explain why jerk and torque limits may still be violated.

# 6. Collision geometry and configuration-space planning

A planner must distinguish a collision-free point from a collision-free movement. For a circular obstacle, point-to-segment distance gives an exact 2D test for whether a straight edge intersects the inflated circle.

The lab implements:
- closest-point projection onto a segment;
- segment-versus-circle collision with clearance;
- a basic 2D RRT with bounded sampling, goal bias, deterministic random seed, and edge validation.

RRT is probabilistically complete under assumptions; a finite run is not proof that no path exists. Basic RRT is not optimal and may produce jagged paths. Shortcutting or smoothing must be followed by collision revalidation.

A 2D point robot and circular obstacles are teaching abstractions. Real robot collision checking requires robot link geometry, self-collision, tool and payload geometry, environment geometry, uncertainty margins, and continuous or conservative swept-motion validation.

**Exercises:** increase obstacle radius; vary step size and goal bias; compare deterministic seeds; add path shortcutting and revalidate every new edge; explain why a point-robot path cannot certify a 7-axis arm.

# 7. Rigid registration and geometric calibration

Given corresponding 3D point sets \(P\) and \(Q\), estimate the rigid transform that aligns them:

\[
Q\approx RP+t
\]

The Kabsch method centers both point sets, forms a cross-covariance matrix, computes its singular value decomposition, and corrects reflections so that \(\det(R)=+1\).

The reference implementation estimates \(R,t\) from paired, non-collinear 3D points and reports the RMS alignment residual.

This is a core geometric tool, but it does not replace a complete camera calibration procedure. Point correspondences, excitation, coordinate conventions, measurement uncertainty, and independent validation matter.

**Exercises:** recover a known synthetic transform; add Gaussian noise; introduce a mismatched correspondence; use nearly collinear points and explain poor observability; reserve validation points not used for fitting.

# 8. State estimation: scalar Kalman filter

A Kalman filter combines a model prediction and a measurement according to their uncertainty. In a scalar random-walk model:

\[
\hat{x}_{k|k-1}=\hat{x}_{k-1},\quad
P_{k|k-1}=P_{k-1}+Q
\]
\[
K_k=\frac{P_{k|k-1}}{P_{k|k-1}+R}
\]
\[
\hat{x}_k=\hat{x}_{k|k-1}+K_k(z_k-\hat{x}_{k|k-1})
\]
\[
P_k=(1-K_k)P_{k|k-1}
\]

Here \(Q\) is process-noise variance and \(R\) is measurement-noise variance. The lab implements this scalar filter to make prediction, innovation, gain, and posterior uncertainty explicit.

This is not a 6D pose estimator or a full robot localization filter. Real systems must handle coordinate frames, nonlinear observation models, correlated errors, timestamps, outliers, and observability.

**Exercises:** vary Q and R; inject an outlier; compare raw and filtered measurements; explain why filtering cannot repair a biased calibration.

# 9. Feedback control beyond basic PID

A practical controller must account for output saturation, integral windup, noisy derivatives, sampling time, and actuator constraints. The lab provides a filtered-derivative PID with integral clamping and output saturation.

A controller simulation should explicitly state its plant model and sample time. A toy discrete plant is useful for learning but does not represent a particular robot's motor drives or safety system.

**Exercises:** create a step response; vary gains; demonstrate saturation; compare filtered and unfiltered derivative; explain why a stable simulation is not evidence of hardware safety.

# 10. Engineering validation and failure analysis

Every algorithm must expose:
- input assumptions, units, frames, and valid ranges;
- convergence or termination status;
- residuals and numerical diagnostics;
- failure reasons instead of silent fallback;
- deterministic test cases where possible;
- boundary and adversarial tests;
- runtime and memory behavior for realistic problem sizes.

For robotic painting, add process-specific validation: TCP stand-off, spray direction, surface-normal alignment, path speed, overlap, reachability, singularity margin, collision clearance, conveyor synchronization, and coating-quality measurements.

**Capstone:** combine registration, target transformation, iterative IK, singularity checks, collision-aware path planning, trajectory generation, and tracking simulation into a simulation-only pipeline. Log the first failed stage and preserve enough data to reproduce the failure.

# 11. Student examination

1. Derive the 2R analytic Jacobian.
2. Explain why finite differences can be inaccurate for very small or very large step sizes.
3. Derive the damped least-squares update from a regularized least-squares objective.
4. Explain the role of damping near a singularity.
5. Why can iterative IK return different answers from different seeds?
6. What does a small minimum singular value imply?
7. Derive the acceleration and cruise phases of a trapezoidal profile.
8. State all six endpoint constraints of a quintic polynomial.
9. Why must a smoothed RRT path be collision-checked again?
10. What assumptions are hidden in a 2D point-robot planner?
11. Explain the determinant correction in Kabsch registration.
12. Why do nearly collinear calibration points provide weak information?
13. Explain the meaning of Q, R, innovation, and Kalman gain.
14. Why can a Kalman filter not remove systematic bias?
15. Explain integral windup and two ways to mitigate it.
16. List the diagnostics needed to debug an IK failure in a production robot.
17. Distinguish algorithmic, numerical, model, and measurement errors.
18. Design a validation plan for a painting trajectory that includes uncertainty and process constraints.

**Grading:** 30% derivations, 30% implementation quality, 25% tests and numerical validation, 15% engineering analysis. Passing requires correct units and assumptions, meaningful failure handling, and tests beyond the supplied happy-path examples.

## Safety and scope

All examples are offline educational algorithms. They are not certified motion planners, safety functions, motor controllers, or commissioning procedures. Do not connect these examples directly to a physical robot. Real deployment requires the manufacturer's supported stack, validated robot and tool models, site risk assessment, safety-rated protective functions, and approved commissioning.
