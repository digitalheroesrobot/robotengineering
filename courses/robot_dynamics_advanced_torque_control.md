# Course 16: Robot Dynamics and Advanced Torque Control

**Level:** Advanced undergraduate / graduate / robotics engineer  
**Language:** Python 3.10+ | **Dependency:** NumPy  
**Prerequisites:** Courses 0–15, calculus, linear algebra, rigid-body kinematics, differential equations, and introductory control theory.

Kinematics explains where a robot link or TCP is located. Dynamics explains the forces and torques required to produce its motion. The running example is a planar 2R robot: simple enough to derive by hand, but rich enough to demonstrate mass matrices, velocity coupling, gravity, inverse and forward dynamics, computed torque, operational-space dynamics, MPC, and parameter estimation.

**Modeling rule:** dynamic equations are only as reliable as the robot model's mass, center of mass, inertia, joint frames, and gravity direction. Course 0's URDF inertial data is the starting point.

## Learning outcomes
1. Derive robot equations using Lagrangian mechanics.
2. Explain recursive Newton–Euler force and moment propagation.
3. Calculate mass matrices, Coriolis/centrifugal terms, and gravity.
4. Implement inverse and forward dynamics.
5. Implement gravity compensation and computed-torque control.
6. Explain operational-space inertia and wrench-to-torque mapping.
7. Build a constrained finite-horizon MPC example.
8. Estimate simplified dynamic parameters with least squares.
9. Validate equations using symmetry, positive-definiteness, and independent-method comparisons.

## Setup

~~~bash
python -m pip install numpy
python python_exercises/course_09_robot_dynamics.py
python -m unittest discover -s python_exercises -p "test_course_09*.py" -v
~~~

All code is offline educational material, not a physical robot controller.

## 1. From kinematics to dynamics

For joint coordinates \(q\), velocity \(\dot q\), acceleration \(\ddot q\), and applied torque \(\tau\), the rigid-body manipulator equation is:

\[
\tau=M(q)\ddot q+C(q,\dot q)\dot q+g(q)+\tau_f
\]

- \(M(q)\): joint-space mass matrix.
- \(C(q,\dot q)\dot q\): Coriolis and centrifugal generalized torques.
- \(g(q)\): gravity torque.
- \(\tau_f\): friction and other modeled effects.

Real systems may also include motor inertia, gear elasticity, backlash, cable forces, and unmodeled effects.

## 2. Lagrangian mechanics

The Lagrangian is kinetic energy minus potential energy:

\[
\mathcal L(q,\dot q)=T(q,\dot q)-V(q)
\]

The Euler–Lagrange equation for coordinate \(q_i\) is:

\[
\frac{d}{dt}\left(\frac{\partial\mathcal L}{\partial\dot q_i}\right)
-\frac{\partial\mathcal L}{\partial q_i}=\tau_i
\]

For rigid links:

\[
T=\sum_i\left(\frac12m_i v_{c_i}^Tv_{c_i}
+\frac12\omega_i^TI_i\omega_i\right)
\]

and for uniform gravity:

\[
V=\sum_i m_i g h_i
\]

Collecting coefficients of joint acceleration yields the mass matrix.

## 3. Deriving the planar 2R arm

Let link lengths be \(l_1,l_2\), masses \(m_1,m_2\), COM distances \(r_1,r_2\), planar COM inertias \(I_1,I_2\), and joint angles \(q_1,q_2\) measured from horizontal. Gravity magnitude is \(g_0\). Link 2's absolute angle is \(q_1+q_2\).

Its center-of-mass position is:

\[
x_{c2}=l_1\cos q_1+r_2\cos(q_1+q_2)
\]
\[
y_{c2}=l_1\sin q_1+r_2\sin(q_1+q_2)
\]

After differentiating COM positions and collecting kinetic-energy terms:

\[
M(q)=
\begin{bmatrix}
I_1+I_2+m_1r_1^2+m_2(l_1^2+r_2^2+2l_1r_2\cos q_2)
&
I_2+m_2(r_2^2+l_1r_2\cos q_2)
\\
I_2+m_2(r_2^2+l_1r_2\cos q_2)
&
I_2+m_2r_2^2
\end{bmatrix}
\]

Define \(h=m_2l_1r_2\sin q_2\). One valid Coriolis matrix convention is:

\[
C(q,\dot q)=
\begin{bmatrix}
-h\dot q_2&-h(\dot q_1+\dot q_2)\\
h\dot q_1&0
\end{bmatrix}
\]

Then:

\[
C\dot q=
\begin{bmatrix}
-h(2\dot q_1\dot q_2+\dot q_2^2)\\
h\dot q_1^2
\end{bmatrix}
\]

For this angle and height convention:

\[
g(q)=
\begin{bmatrix}
(m_1r_1+m_2l_1)g_0\cos q_1+
m_2r_2g_0\cos(q_1+q_2)\\
m_2r_2g_0\cos(q_1+q_2)
\end{bmatrix}
\]

Different zero-angle or gravity conventions change signs. Derive equations using the same convention as the robot model.

## 4. Mass matrix and inertia

The inertial torque is \(M(q)\ddot q\). For a physically valid unconstrained model:
- \(M\) is symmetric;
- \(M\) is positive definite;
- diagonal terms are effective joint inertias;
- off-diagonal terms describe dynamic coupling;
- entries vary with configuration.

URDF inertial origins, masses, and tensors from Course 0 feed this model. An incorrect inertial frame contaminates dynamic predictions.

**Exercise 1:** Calculate \(M(q)\) at multiple configurations. Check symmetry and eigenvalues. Explain what a negative eigenvalue indicates.

## 5. Coriolis and centrifugal forces

Velocity-dependent terms arise because the effective mass distribution changes with configuration. The matrix \(C\) is not unique: different matrices can produce the same \(C\dot q\). The physically relevant quantity is the resulting generalized torque vector.

For a consistent Christoffel-symbol construction, \(\dot M-2C\) is skew-symmetric. This provides a numerical validation property.

**Exercise 2:** Set gravity to zero and simulate unforced motion. Compare kinetic energy and explain numerical energy drift.

## 6. Gravity compensation

At zero velocity and acceleration:

\[
\tau=g(q)
\]

Gravity compensation commands the modeled gravity torque. It does not by itself track a position target. Physical use also requires calibrated torque sensing/actuation, limits, payload knowledge, and a validated safety architecture.

## 7. Inverse and forward dynamics

Inverse dynamics calculates torque from state and acceleration:

\[
\tau=M(q)\ddot q+C(q,\dot q)\dot q+g(q)
\]

Forward dynamics calculates acceleration from state and torque:

\[
\ddot q=M(q)^{-1}\left(\tau-C(q,\dot q)\dot q-g(q)\right)
\]

In code, solve the linear system rather than explicitly forming the matrix inverse.

## 8. Newton–Euler recursive dynamics

Newton–Euler dynamics applies force and moment balance to each rigid link.

- Translational balance relates net force to \(m a_c\).
- Rotational balance relates net moment to \(I\alpha+\omega\times(I\omega)\).

A serial-chain recursive Newton–Euler algorithm has two passes:
1. Forward: propagate angular velocity, angular acceleration, and linear acceleration from base to tool.
2. Backward: propagate forces and moments from tool to base and accumulate joint torques.

The Python lab includes a planar 2R Newton–Euler force/moment implementation and compares it with the Lagrangian inverse-dynamics result. Independent derivations agreeing numerically provide strong validation.

**Exercise 3:** Draw link free-body diagrams, derive COM accelerations, and identify each force/moment contribution to joint torque.

## 9. Computed-torque control

Define \(e=q_d-q\) and \(\dot e=\dot q_d-\dot q\). Select:

\[
v=\ddot q_d+K_d\dot e+K_pe
\]

Then command:

\[
\tau=M(q)v+C(q,\dot q)\dot q+g(q)
\]

Under exact modeling and ideal torque actuation, the error dynamics become:

\[
\ddot e+K_d\dot e+K_pe=0
\]

Model errors, friction, saturation, delay, flexibility, and sampling affect tracking. Gains require robot-specific validation. The lab only simulates this law offline.

**Exercise 4:** Compare computed torque and joint PD under a simulated payload change. Record tracking error and peak torque.

## 10. Operational-space dynamics

Task velocity is \(\dot x=J(q)\dot q\). For a full-row-rank Jacobian:

\[
\Lambda(q)=\left(JM^{-1}J^T\right)^{-1}
\]

Virtual work maps a Cartesian wrench into joint torque:

\[
\tau=J^TF
\]

A complete operational-space controller also includes bias forces and \(\dot J\) terms. If the Jacobian loses row rank, the exact inverse above does not exist. Damped or generalized inverses change exact task-space behavior.

**Exercise 5:** Calculate \(\Lambda\) for a nonsingular 2R pose. Explain how configuration and task selection affect it.

## 11. Model Predictive Control

MPC repeatedly predicts future states, optimizes a finite-horizon cost, applies only the first control, measures the new state, and solves again.

For a discrete model:

\[
x_{k+1}=Ax_k+Bu_k
\]

a typical cost is:

\[
J=\sum_{k=0}^{N-1}(x_k-x_{ref})^TQ(x_k-x_{ref})+u_k^TRu_k
+(x_N-x_{ref})^TQ_f(x_N-x_{ref})
\]

The lab implements bounded scalar double-integrator MPC using projected gradient descent over the finite input sequence. This makes constraints and optimization visible, but it is not a nonlinear robot MPC implementation.

**Exercise 6:** Change horizon, state weights, input penalty, and acceleration bound. Compare predicted states and receding-horizon response.

## 12. Torque-based control and actuator limits

A robot may expose position, velocity, effort, or vendor-specific interfaces. A ROS 2 effort command interface does not prove that a physical drive accepts safe, calibrated torque commands.

Study:
- motor and gearbox torque constants;
- current and torque calibration;
- gear ratio and reflected motor inertia;
- friction, backlash, and compliance;
- torque/current saturation and thermal limits;
- sampling, delay, and filtering;
- independent safety-rated stop functions.

Never infer allowable torque from an educational example or URDF field. Use verified manufacturer data and approved procedures.

## 13. Dynamic parameter identification

A general dynamics model can be expressed as:

\[
\tau=Y(q,\dot q,\ddot q)\theta
\]

The least-squares estimate minimizes \(\|Y\theta-\tau\|^2\).

The lab demonstrates a simplified single-axis model:

\[
\tau=J_{eq}\ddot q+b\dot q+\tau_c\tanh(\dot q/\epsilon)
\]

Unknown parameters are equivalent inertia, viscous friction, and Coulomb friction. This is not complete multi-link identification.

Identification needs informative excitation. Correlated regressor columns or insufficient motion make parameters unobservable. Report residuals, excitation conditions, and uncertainty.

**Exercise 7:** Generate noisy synthetic torque data, estimate parameters, and compare results as noise and sample count change.

## 14. Engineering validation

Check mass matrix symmetry and positive eigenvalues; agreement between Lagrangian and Newton–Euler inverse dynamics; forward/inverse consistency; static gravity compensation; energy behavior in unforced gravity-free simulation; finite and bounded torque; time-step sensitivity; payload sensitivity; and identification residuals.

A passing unit test does not prove that a model matches a physical robot.

## 15. Integrated painting-robot dynamics project

Extend the Course 0 7-DOF model with validated inertial data:
1. Extract link mass, COM, and inertia.
2. Define gravity and frame conventions.
3. Generate a simulated painting trajectory.
4. Calculate inverse dynamics along the trajectory.
5. Compare with a supported dynamics library or simulator.
6. Add payload changes.
7. Simulate computed-torque tracking with bounded commands.
8. Calculate task-space inertia at a nonsingular pose.
9. Estimate simplified drive parameters from simulated measurements.
10. Document model error and failure cases.

Report model version, inertial source, joint conventions, gravity, mass-matrix eigenvalues, inverse-dynamics comparison, peak torque, controller gains, time step, estimates, residuals, and repeatable test inputs.

## 16. Examination

1. Distinguish kinematics and dynamics.
2. Define the Lagrangian and Euler–Lagrange equation.
3. Derive rigid-link kinetic energy.
4. Explain the mass matrix.
5. Why is it symmetric and positive definite?
6. Distinguish Coriolis and centrifugal terms.
7. Why can different \(C\) matrices represent the same \(C\dot q\)?
8. Derive the 2R gravity vector.
9. Explain gravity compensation.
10. Distinguish inverse and forward dynamics.
11. Describe the forward and backward Newton–Euler passes.
12. Why compare Lagrangian and Newton–Euler implementations?
13. Derive computed-torque control.
14. State assumptions behind ideal computed-torque error dynamics.
15. Derive operational-space inertia.
16. Explain virtual work and \(\tau=J^TF\).
17. What happens when the task Jacobian loses row rank?
18. Explain receding-horizon MPC.
19. Why is clipping after an unconstrained MPC solve not generally a constrained optimum?
20. Explain persistent excitation in parameter identification.
21. How does an incorrect URDF inertial origin affect predictions?
22. Design a validation plan for a 7-DOF torque model.

**Suggested grading:** 25% derivations, 25% implementation, 25% numerical tests, 25% engineering report. Full credit requires consistent frames, units, assumptions, validation evidence, and explicit limitations.

## Safety statement

These are offline educational examples, not certified robot controllers, safety functions, or commissioning instructions. Never send example torque values to physical hardware.
