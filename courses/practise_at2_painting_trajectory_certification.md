# Practise — AT2 Painting Trajectory Timing, Dynamics, and Certification

## Course purpose

This course explains the AT2 work implemented in the OpenArmX robotic-painting project. It is a code-reading and engineering-practice course: every major software stage is connected to the mathematical reason it exists, the data it consumes, the calculation it performs, and the evidence it must produce before a joint trajectory can be accepted.

The central engineering question is:

> Given an already selected painting path, can the robot execute that path at an approved TCP painting speed while respecting joint position, velocity, acceleration, optional jerk, TCP pose, surface-clearance, and collision constraints?

AT2 answers this question by constructing and validating a time-parameterized joint trajectory. It does not merely ask whether individual target poses are reachable.

This course follows the implementation in the OpenArmX repository, principally:

- \`reachability/Fixed_X_Analysis.py\`
- \`reachability/Fixed_X_Dynamics.py\`
- \`reachability/Painting_Timing.py\`
- \`reachability/Adaptive_Paint_Speed.py\`
- \`reachability/Fixed_X_Candidates.py\`
- \`reachability/Painting_Plan.py\`
- \`reachability/AT2_Diagnostics.py\`

The source branch used for this course is \`feature/validated-painting-control\`. Function names and policies are described as they exist in that source snapshot. If the implementation changes later, compare the explanation with the current source before treating a detail as current behavior.

## Learning outcomes

After completing this course, a student should be able to:

1. Explain the difference between a geometric path, a joint trajectory, and a controller interpolation.
2. Derive joint velocity and acceleration from a TCP-distance parameterized path.
3. Explain why a path that is geometrically reachable may still fail dynamic certification.
4. Calculate the relationship between joint velocity and TCP velocity using the Jacobian.
5. Explain the sinusoidal and quintic painting speed profiles, including their acceleration behavior.
6. Explain how the software builds a controller polynomial and why the polynomial itself must be validated.
7. Explain position, velocity, acceleration, and jerk constraints, including Bernstein polynomial bounds.
8. Explain ordered TCP position and orientation validation, including the painting corridor and surface constraints.
9. Explain why collision checking must use samples from the actual retimed interpolation.
10. Explain the adaptive speed search and why it does not assume that feasibility is monotonic with speed.
11. Distinguish geometry recovery, dynamics optimization, candidate caching, and final live certification.
12. Read an AT2 result and identify what it proves—and what it does not prove.

---

# Part 1 — The three different objects: path, trajectory, and controller interpolation

## 1.1 Geometric path

A geometric path describes where the robot should move, without specifying when it should be there.

For a seven-joint robot, write the path as:

$$
\mathbf q(s)=
\begin{bmatrix}
q_1(s)&q_2(s)&\cdots&q_7(s)
\end{bmatrix}^{T},
\qquad 0\leq s\leq L
$$

Here:

- $s$ is a path parameter.
- $L$ is the total path length in the chosen path metric.
- Each $q_i(s)$ is the angle of one robot joint.
- The path describes the ordered joint configurations.

For a painting operation, the desired geometry is usually specified by TCP poses:

$$
\mathbf T(s)=
\begin{bmatrix}
\mathbf R(s)&\mathbf p(s)\\
\mathbf 0^T&1
\end{bmatrix}
$$

where $\mathbf p(s)$ is the TCP position and $\mathbf R(s)$ is its orientation.

Inverse kinematics or Cartesian planning supplies joint configurations that correspond to those TCP poses. The resulting sequence of joint configurations is a candidate geometric joint path.

A geometric path alone does not tell the controller how fast to move.

## 1.2 Time-parameterized trajectory

A trajectory adds a time law to the path:

$$
s=s(t)
$$

The joint trajectory becomes:

$$
\mathbf q(t)=\mathbf q(s(t))
$$

Applying the chain rule:

$$
\dot{\mathbf q}(t)
=
\frac{d\mathbf q}{ds}\frac{ds}{dt}
=
\mathbf q'(s)\dot{s}
$$

The acceleration is:

$$
\ddot{\mathbf q}(t)
=
\mathbf q''(s)\dot{s}^{\,2}
+
\mathbf q'(s)\ddot{s}
$$

These two equations are fundamental to AT2.

- $\mathbf q'(s)$ describes how joint angles change along the geometric path.
- $\dot{s}$ controls how quickly the robot advances along that path.
- $\mathbf q''(s)$ describes the curvature of the joint path.
- $\ddot{s}$ describes how the path speed changes over time.

A path can be acceptable at a low speed and unacceptable at a high speed even though its geometry is identical.

## 1.3 Jerk

Jerk is the time derivative of acceleration:

$$
\dddot{\mathbf q}
=
\mathbf q'''(s)\dot{s}^{\,3}
+
3\mathbf q''(s)\dot{s}\ddot{s}
+
\mathbf q'(s)\dddot{s}
$$

Jerk matters because rapid acceleration changes can excite vibration, produce mechanical shock, and exceed controller or mechanism limits.

The implementation validates jerk only when a finite jerk limit is supplied. Do not assume that every robot configuration has an enabled jerk limit.

## 1.4 Why AT2 exists

Suppose a seven-joint robot can reach every painting waypoint. That does not prove that it can move through the complete sequence at the requested speed.

For example:

- Every waypoint may be reachable.
- The joint path between waypoints may exceed a joint-position limit.
- A joint may need to rotate faster than its velocity limit allows.
- Acceleration may exceed a configured limit near a sharp joint-space bend.
- The actual TCP may deviate from the reference painting line between waypoints.
- The robot may collide at an interpolated state that is not one of the original waypoints.

AT2 therefore asks a stronger question:

**Can the complete selected path be converted into a controller trajectory that satisfies all required limits and passes geometric and collision validation?**

### Practice 1 — Identify the object

A painting path contains 100 TCP poses. IK returns 100 seven-joint configurations.

1. What do the 100 configurations describe?
2. Do they define the time at which each configuration must be reached?
3. If the controller uses a cubic or quintic interpolation between them, is that interpolation automatically guaranteed to remain inside the joint limits?

**Answer**

1. They define a discrete geometric joint path.
2. No. Timing has not yet been assigned.
3. No. The continuous controller interpolation must be checked separately.

---

# Part 2 — Seven-joint limits and the real meaning of the bottleneck

## 2.1 Joint limits are independent constraints

For joint $i$, the implementation obtains effective limits for:

- Position: $q_{i,\min}\leq q_i\leq q_{i,\max}$
- Velocity: $|\dot q_i|\leq \dot q_{i,\max}$
- Acceleration: $|\ddot q_i|\leq \ddot q_{i,\max}$
- Jerk, when enabled: $|\dddot q_i|\leq \dddot q_{i,\max}$

The robot has seven joints, so these are vector constraints:

$$
\mathbf q_{\min}\leq\mathbf q(t)\leq\mathbf q_{\max}
$$

$$
-\mathbf v_{\max}\leq\dot{\mathbf q}(t)\leq\mathbf v_{\max}
$$

$$
-\mathbf a_{\max}\leq\ddot{\mathbf q}(t)\leq\mathbf a_{\max}
$$

If jerk is enabled:

$$
-\mathbf j_{\max}\leq\dddot{\mathbf q}(t)\leq\mathbf j_{\max}
$$

The limits are joint-specific. One joint may have a much lower velocity limit than another.

## 2.2 Effective limits, not merely nominal limits

The function \`get_limits(node)\` in \`Fixed_X_Dynamics.py\` requests the planning joint-limit parameters from the running MoveIt configuration.

It then calls the existing limit-resolution logic with the configured velocity and acceleration scales.

Conceptually:

$$
v_{i,\mathrm{effective}}=
s_v\,v_{i,\mathrm{configured}}
$$

$$
a_{i,\mathrm{effective}}=
s_a\,a_{i,\mathrm{configured}}
$$

The exact limit-resolution routine also handles which limits are enabled and how missing or disabled values are represented.

The important point is that AT2 must validate against the effective limits used by the current planning configuration—not against a remembered nominal value.

The function logs the effective velocity, acceleration, and jerk limits. An infinite jerk value means that jerk is disabled for that joint in the resolved limit data.

## 2.3 Why the bottleneck changes along the path

From:

$$
\dot{\mathbf q}=\mathbf q'(s)\dot{s}
$$

the velocity limit for joint $i$ implies:

$$
|\dot{s}|
\leq
\frac{\dot q_{i,\max}}{|q_i'(s)|}
$$

when $|q_i'(s)|$ is nonzero.

The maximum admissible path speed at a given path location is therefore bounded by every active joint:

$$
\dot{s}_{\max}(s)
=
\min_i
\left(
\frac{\dot q_{i,\max}}{|q_i'(s)|}
\right)
$$

This equation explains why one joint can be the bottleneck in one section and a different joint can become the bottleneck later.

Acceleration is more complicated because it contains both path curvature and path-speed change:

$$
\ddot q_i=q_i''(s)\dot{s}^{\,2}+q_i'(s)\ddot{s}
$$

Even at constant path speed, a curved joint path can require acceleration.

### Worked example — A joint velocity bottleneck

Suppose, at one location along a path:

$$
\mathbf q'(s)=
\begin{bmatrix}
0.4&1.2&0.2&0.0&0.5&0.1&0.3
\end{bmatrix}^{T}
$$

and the effective joint velocity limits are:

$$
\mathbf v_{\max}=
\begin{bmatrix}
1.0&0.8&1.5&1.2&1.0&1.4&1.1
\end{bmatrix}^{T}
\text{ rad/s}
$$

The individual path-speed bounds are:

| Joint | Calculation | Path-speed bound |
|---|---:|---:|
| 1 | $1.0/0.4$ | 2.50 |
| 2 | $0.8/1.2$ | 0.667 |
| 3 | $1.5/0.2$ | 7.50 |
| 4 | No path movement | Not restrictive here |
| 5 | $1.0/0.5$ | 2.00 |
| 6 | $1.4/0.1$ | 14.00 |
| 7 | $1.1/0.3$ | 3.67 |

Joint 2 is the bottleneck. The path cannot advance faster than approximately $0.667$ path units per second at this location without violating its velocity limit.

This does not mean joint 2 is always the bottleneck. The derivatives $q_i'(s)$ change along the path.

### Practice 2

Explain why reducing the speed of the entire painting path may solve a velocity violation but does not necessarily solve a joint-position overshoot caused by the geometric interpolator.

**Answer**

Time scaling changes how quickly the robot traverses the path. It does not change the geometric joint curve. If the curve itself overshoots a joint-position boundary, moving more slowly still follows the same invalid curve. The geometry or interpolation must be changed and validated again.

---

# Part 3 — TCP velocity and the Jacobian

## 3.1 The Jacobian connects joint motion to tool motion

Forward kinematics maps joint positions to a TCP pose:

$$
\mathbf T=FK(\mathbf q)
$$

Differentiating the position and orientation gives the robot Jacobian relationship:

$$
\begin{bmatrix}
\mathbf v_{TCP}\\
\boldsymbol\omega_{TCP}
\end{bmatrix}
=
\mathbf J(\mathbf q)\dot{\mathbf q}
$$

For a spatial manipulator, the Jacobian is commonly a $6\times n$ matrix. For a seven-joint arm, it is $6\times7$.

In this course, the vector ordering is linear velocity first and angular velocity second. Some robotics libraries use the opposite ordering, so always check the convention used by a particular API.

The translational part is:

$$
\mathbf v_{TCP}=\mathbf J_v(\mathbf q)\dot{\mathbf q}
$$

The angular part is:

$$
\boldsymbol\omega_{TCP}=\mathbf J_\omega(\mathbf q)\dot{\mathbf q}
$$

## 3.2 Why the Jacobian depends on robot posture

The Jacobian changes as the joint configuration changes:

$$
\mathbf J=\mathbf J(\mathbf q)
$$

The same joint velocity vector can produce different TCP velocities at different robot postures.

This is why a joint-space velocity check alone cannot prove that the TCP is moving at the requested painting speed.

## 3.3 Numerical example: a planar two-link arm

For a two-link planar arm:

$$
x=L_1\cos q_1+L_2\cos(q_1+q_2)
$$

$$
y=L_1\sin q_1+L_2\sin(q_1+q_2)
$$

Differentiating with respect to the joint angles gives:

$$
\mathbf J=
\begin{bmatrix}
-L_1\sin q_1-L_2\sin(q_1+q_2)&-L_2\sin(q_1+q_2)\\
L_1\cos q_1+L_2\cos(q_1+q_2)&L_2\cos(q_1+q_2)
\end{bmatrix}
$$

Let:

- $L_1=L_2=1$ m
- $q_1=0^\circ$
- $q_2=90^\circ$

Then:

$$
\mathbf J=
\begin{bmatrix}
-1&-1\\
1&0
\end{bmatrix}
$$

For:

$$
\dot{\mathbf q}=
\begin{bmatrix}
0.1\\0.2
\end{bmatrix}
\text{ rad/s}
$$

the TCP velocity is:

$$
\mathbf v=
\begin{bmatrix}
-1&-1\\
1&0
\end{bmatrix}
\begin{bmatrix}
0.1\\0.2
\end{bmatrix}
=
\begin{bmatrix}
-0.3\\0.1
\end{bmatrix}
\text{ m/s}
$$

Its magnitude is:

$$
\|\mathbf v\|
=
\sqrt{(-0.3)^2+(0.1)^2}
=
0.3162\text{ m/s}
$$

The robot joints are moving at $0.1$ and $0.2$ rad/s, but the TCP is moving at approximately $316.2$ mm/s.

## 3.4 Singularities and why inverse velocity can become difficult

For the planar two-link arm:

$$
\det(\mathbf J)=L_1L_2\sin q_2
$$

The Jacobian is singular when:

$$
q_2=0^\circ \quad\text{or}\quad q_2=180^\circ
$$

At these configurations, the matrix loses rank. Some instantaneous Cartesian directions cannot be produced by ordinary finite joint velocities.

Near a singularity, a requested Cartesian velocity may require very large joint velocities. This is one reason that a geometrically reachable painting pose can still be dynamically difficult.

A pseudoinverse is often used to calculate a joint velocity from a Cartesian velocity:

$$
\dot{\mathbf q}=\mathbf J^+\mathbf v
$$

For a redundant seven-joint robot, a null-space term can be added:

$$
\dot{\mathbf q}
=
\mathbf J^+\mathbf v+
(\mathbf I-\mathbf J^+\mathbf J)\mathbf z
$$

The second term can represent a secondary objective, such as moving away from a joint limit. This is a general robotics concept; do not assume that every AT2 candidate-generation branch uses this exact null-space equation.

## 3.5 Where the Jacobian appears in AT2

The forward-kinematics model used by AT2 supplies the TCP position, rotation, translational Jacobian, and an axial-direction Jacobian.

For a time-parameterized joint sample:

$$
\mathbf v_{TCP}(t)=
\mathbf J_v(\mathbf q(t))\dot{\mathbf q}(t)
$$

The actual TCP speed is:

$$
v_{TCP}(t)=
\left\|
\mathbf J_v(\mathbf q(t))\dot{\mathbf q}(t)
\right\|
$$

In \`validate_paint_geometry()\`, the code evaluates this relationship on the retimed controller trajectory. It does not infer TCP speed merely from the requested speed parameter.

This is a crucial distinction:

- Requested painting speed is a target.
- Joint velocity limits are constraints.
- Jacobian-derived TCP speed is a measured kinematic result of the candidate trajectory.

## 3.6 Internal-bore surface speed

For an internal bore, the point of interest can be offset from the TCP along the nozzle axis.

Let:

$$
\mathbf p_s=\mathbf p_{TCP}+d\mathbf z
$$

where:

- $d$ is the verified axial distance from the TCP to the surface point.
- $\mathbf z$ is the unit nozzle-axis vector expressed in the same frame as the TCP position.

Differentiating:

$$
\mathbf v_s
=
\mathbf v_{TCP}+d\dot{\mathbf z}
$$

Using joint velocities:

$$
\mathbf v_s
=
\left(\mathbf J_v+d\mathbf J_{axis}\right)\dot{\mathbf q}
$$

Therefore:

$$
v_s=
\left\|
\left(\mathbf J_v+d\mathbf J_{axis}\right)\dot{\mathbf q}
\right\|
$$

The code implements this by adjusting the Jacobian used for the surface-speed calculation. It also retains the existing TCP speed cap where that cap is required.

This is not an arbitrary speed correction. It accounts for the fact that a rotating nozzle moves the offset surface-impact point even when the TCP translation alone does not describe that motion.

### Practice 3

A TCP translates at $100$ mm/s, while nozzle rotation contributes an additional $20$ mm/s to the velocity of the offset surface point in a perpendicular direction.

Calculate the surface-point speed.

**Answer**

Because the components are perpendicular:

$$
v_s=\sqrt{100^2+20^2}=101.98\text{ mm/s}
$$

The surface speed is not simply $100+20$ mm/s. The full vector must be calculated before taking its magnitude.

---

# Part 4 — Building the path parameter used for painting

## 4.1 Why the implementation uses TCP distance

The painting retimer receives a sequence of seven-joint configurations. For painting, it evaluates forward kinematics at those configurations:

$$
\mathbf p_i=FK(\mathbf q_i)
$$

The distance between consecutive TCP positions is:

$$
\Delta s_i=\|\mathbf p_{i+1}-\mathbf p_i\|
$$

The cumulative distance is:

$$
s_0=0
$$

$$
s_i=\sum_{k=0}^{i-1}\Delta s_k
$$

This is a polyline or chord-length approximation of the TCP path length.

It is useful because the painting speed is a Cartesian process quantity. A speed of 150 mm/s should describe the tool moving along its painting path, not an arbitrary sum of seven joint-angle changes.

## 4.2 Why pure rotation is rejected in the distance-based painting retimer

If two consecutive joint configurations produce the same TCP position but a different orientation, then:

$$
\|\mathbf p_{i+1}-\mathbf p_i\|\approx0
$$

The distance parameter does not advance even though the robot rotates.

The ordinary distance-based painting retimer rejects zero-translation segments because a translational TCP-speed parameter cannot represent a pure rotation as a positive-distance painting stroke.

A rotation-only operation needs a separately designed motion and process policy.

## 4.3 Joint coordinates as functions of TCP distance

The implementation fits the seven joint coordinates as functions of cumulative TCP distance:

$$
\mathbf q=\mathbf q(s)
$$

The standard path fit uses a natural cubic spline:

    CubicSpline(s, q, axis=0, bc_type="natural")

This gives a smooth differentiable joint path. However, a cubic spline can overshoot between source knots, especially near a joint limit.

That is why the implementation also has a bounded C2 path alternative.

## 4.4 Bounded C2 joint interpolation

The function \`_bounded_joint_path()\` uses PCHIP-derived local tangent directions, limits the tangents, and constructs a quintic piecewise polynomial through the exact source joint knots.

Its purpose is to reduce overshoot while retaining:

- The original ordered joint knots.
- A continuous first derivative.
- A continuous second derivative.
- The same source configurations.

It is not permission to move the robot outside the joint limits. The resulting polynomial is still validated.

### Practice 4

Why is a spline through valid joint waypoints not automatically a valid joint path?

**Answer**

Interpolation can overshoot between knots. The source points may all lie within the joint limits while the continuous polynomial between them exceeds a limit. The interpolated curve must be checked over its complete intervals.

---

# Part 5 — Painting speed profiles

AT2 has more than one timing profile. The correct profile depends on the configured policy and on which candidate is being certified.

## 5.1 Rest-to-rest painting

A painting stroke generally begins and ends with zero velocity:

$$
v(0)=0,\qquad v(T)=0
$$

The robot accelerates into the painting stroke, reaches its cruise region, and decelerates before stopping.

The start and end ramps are important because an instantaneous change from zero velocity to the cruise speed would require unbounded acceleration in an idealized model.

## 5.2 Symmetric sinusoidal profile

The function \`_profile()\` creates a symmetric profile with sinusoidal acceleration ramps.

During the start ramp:

$$
v(t)=\frac{v_{\max}}{2}
\left(1-\cos\left(\frac{\pi t}{T_r}\right)\right)
$$

The acceleration is:

$$
a(t)=
\frac{v_{\max}\pi}{2T_r}
\sin\left(\frac{\pi t}{T_r}\right)
$$

At the midpoint of the ramp:

$$
t=\frac{T_r}{2}
$$

the speed is:

$$
v=\frac{v_{\max}}{2}
$$

and acceleration is:

$$
a=\frac{v_{\max}\pi}{2T_r}
$$

### Worked example

Let:

- $v_{\max}=100$ mm/s
- $T_r=1$ s

At $t=0.5$ s:

$$
v=50\text{ mm/s}
$$

$$
a=\frac{100\pi}{2}
=157.08\text{ mm/s}^2
$$

At the end of the ramp, speed reaches 100 mm/s and acceleration returns to zero.

The symmetric profile uses the same ramp duration at the beginning and end. The total duration is:

$$
T=\frac{L}{v_{\max}}+T_r
$$

The two ramps together add one ramp duration to the constant-speed travel time because each ramp replaces half of a cruise-equivalent interval.

## 5.3 Quintic smooth ramp

The helper \`_ramp_shape()\` also supports a quintic speed ramp.

Define normalized time:

$$
u=\frac{t}{T_r},\qquad 0\leq u\leq1
$$

The normalized speed is:

$$
g(u)=10u^3-15u^4+6u^5
$$

Its derivative is:

$$
g'(u)=30u^2(1-u)^2
$$

The normalized position progress is the integral:

$$
h(u)=2.5u^4-3u^5+u^6
$$

Therefore, during the start ramp:

$$
v(t)=v_{\max}g(u)
$$

$$
a(t)=\frac{v_{\max}}{T_r}g'(u)
$$

$$
s(t)=v_{\max}T_r h(u)
$$

At both ramp endpoints, acceleration is zero. The quintic speed ramp also has zero jerk at its endpoints.

Do not confuse these three functions:

- $g(u)$ is normalized velocity.
- $g'(u)$ is the normalized acceleration shape.
- $h(u)$ is normalized position progress.

## 5.4 Asymmetric start and end ramps

The function \`asymmetric_paint_profile()\` allows:

$$
T_{start}\neq T_{end}
$$

The total duration becomes:

$$
T=\frac{L}{v}
+\frac{T_{start}+T_{end}}{2}
$$

Why is this useful?

The robot may have more dynamic difficulty at one end of a painting path than at the other. The path tangent, joint curvature, or joint-limit proximity can make one ramp more restrictive.

Instead of slowing the entire stroke, the algorithm can spend more time in the difficult ramp region while preserving the requested cruise speed.

The high-speed timing search evaluates pairs of start and end ramp durations. It prefers the quintic profile before the cosine alternative at comparable timing.

## 5.5 High-speed ramp search

The function \`_high_speed_paint_retime()\`:

1. Calculates the TCP path length and nominal cruise time.
2. Rejects strokes that are too short to support the required ramps.
3. Creates a bounded set of candidate ramp durations.
4. Sorts start/end ramp pairs by total ramp time and symmetry.
5. Performs a quick dynamic check at spatial collocation points.
6. Constructs the complete controller polynomial for promising candidates.
7. Validates the polynomial against position, velocity, acceleration, and enabled jerk limits.
8. Returns an accepted candidate.

The quick check is a screening stage. It is not the final certificate.

The final polynomial validation is essential because the controller executes the polynomial, not the quick screening samples.

This search is bounded and practical. It does not claim to find a globally time-optimal trajectory.

### Practice 5

For a fixed painting distance of 0.6 m and a cruise speed of 0.15 m/s, calculate the cruise-only time.

**Answer**

$$
T_{cruise}=\frac{0.6}{0.15}=4\text{ s}
$$

The actual rest-to-rest duration is longer because it includes acceleration and deceleration ramps.

---

# Part 6 — Constructing the controller polynomial

## 6.1 The chain rule becomes the controller trajectory

The function \`_controller_spline()\` combines:

- A geometric joint path $\mathbf q(s)$.
- A time-dependent path progress $s(t)$.
- The path speed $\dot{s}(t)$.
- The path acceleration $\ddot{s}(t)$.

The position is:

$$
\mathbf q(t)=\mathbf q(s(t))
$$

The velocity is:

$$
\dot{\mathbf q}(t)=\mathbf q'(s)\dot{s}
$$

The acceleration is:

$$
\ddot{\mathbf q}(t)
=
\mathbf q''(s)\dot{s}^{\,2}
+
\mathbf q'(s)\ddot{s}
$$

The implementation evaluates these values at the selected controller knot times and constructs a piecewise polynomial using BPoly interpolation from position, velocity, and acceleration derivatives.

Conceptually, each knot supplies:

$$
\left(
\mathbf q_k,\dot{\mathbf q}_k,\ddot{\mathbf q}_k
\right)
$$

The resulting polynomial is the exact mathematical interpolation that the subsequent validator examines.

## 6.2 Why checking only the knots is insufficient

Imagine a polynomial segment whose endpoints are both within a joint limit:

$$
q(t_0)=1.0,\qquad q(t_1)=1.0
$$

The polynomial could still rise to 1.2 between the endpoints.

Checking only the two endpoints would miss that excursion.

The same issue applies to velocity and acceleration. Their maxima can occur between trajectory knots.

AT2 therefore validates the polynomial over its intervals rather than trusting only the discrete waypoints.

## 6.3 Bernstein polynomial bounds

The implementation uses Bernstein-form polynomial coefficients to bound the polynomial over an interval.

A key property is that a Bernstein polynomial lies within the convex hull of its control coefficients.

For a scalar polynomial:

$$
p(u)=\sum_{i=0}^{n}b_i B_{i,n}(u)
$$

where $B_{i,n}(u)$ are Bernstein basis functions, the polynomial value lies within the range of its Bernstein coefficients:

$$
\min_i b_i\leq p(u)\leq\max_i b_i
$$

for $u\in[0,1]$.

This gives a conservative way to bound the full polynomial between knots.

If all Bernstein coefficients lie inside the allowed range, the polynomial is guaranteed to lie inside that range.

If a coefficient lies outside the allowed range, the polynomial may or may not actually violate the limit. The bound may be conservative.

## 6.4 Subdivision tightens the bound

The helper \`_position_violations()\` subdivides a polynomial interval and examines tighter Bernstein bounds on the subintervals.

Subdivision does not change the polynomial. It only creates a tighter enclosure of the same curve.

This distinction is important:

- It is not smoothing the path.
- It is not changing the joint limits.
- It is not accepting a violation.
- It is improving the mathematical bound used to decide whether the original polynomial is valid.

For high-speed painting, the implementation enables subdivision for derivative bounds to reduce unnecessary rejection from conservative bounds.

## 6.5 What \`validate_bounds()\` checks

The function validates:

| Polynomial derivative | Meaning | Constraint |
|---|---|---|
| Order 0 | Joint position | Lower and upper joint limits |
| Order 1 | Joint velocity | Positive and negative velocity limits |
| Order 2 | Joint acceleration | Positive and negative acceleration limits |
| Order 3 | Joint jerk | Checked only when a jerk limit is supplied |

A non-finite coefficient is rejected.

A polynomial that cannot be certified within the allowed bounds is rejected.

### Practice 6

A cubic interpolation has valid endpoint positions but its Bernstein coefficients exceed a joint's upper limit. What should the student conclude?

**Answer**

The initial conservative bound is insufficient to certify the interval. The implementation may subdivide the interval to tighten the bound. If the tighter bound still cannot establish compliance, the trajectory must be rejected. It must not be accepted merely because its endpoints are valid.

---

# Part 7 — Actual TCP pose and painting-corridor validation

Dynamic limits alone do not prove that the robot is still painting the intended path.

The retimed joint polynomial must be converted back into TCP poses and compared with the reference painting geometry.

## 7.1 Forward kinematics of the actual controller samples

The function \`validation_samples()\` generates samples from the exact controller spline.

For each sample time $t$:

$$
\mathbf q(t)=\text{spline}(t)
$$

The kinematic model evaluates:

$$
\mathbf p(t),\quad\mathbf R(t)=FK(\mathbf q(t))
$$

The sample density is adaptive:

- The ordinary interval is at most approximately 10 ms.
- High-speed painting can use a smaller time interval.
- The derivative control polygon is also used to limit angular change between samples to approximately 0.25 degrees.

These samples are used for geometric checks and live state-validity checks.

They are not the original CSV waypoints. They are generated from the actual candidate controller interpolation.

## 7.2 Position tolerance

The default TCP position tolerance in \`validate_paint_geometry()\` is:

$$
\epsilon_p=0.0005\text{ m}=0.5\text{ mm}
$$

For a reference point $\mathbf p_{ref}$ and actual point $\mathbf p_{actual}$:

$$
e_p=\|\mathbf p_{actual}-\mathbf p_{ref}\|
$$

The position condition is:

$$
e_p\leq\epsilon_p
$$

This is a software validation tolerance for this code path, not a universal physical accuracy guarantee for the robot.

## 7.3 Orientation tolerance

The reference orientation is represented by a quaternion and converted to a rotation.

The orientation difference can be represented by the magnitude of the relative rotation:

$$
\theta_e=
\operatorname{angle}
\left(
\mathbf R_{ref}^{T}\mathbf R_{actual}
\right)
$$

The default tolerance in this validator is:

$$
\epsilon_R=0.5^\circ
$$

The implementation uses rotation interpolation with Slerp between reference orientations.

This matters for painting because the nozzle direction affects:

- Spray direction.
- Standoff distance.
- Surface-impact position.
- The orientation of the tool relative to the product.

A TCP position match with an incorrect nozzle orientation is not an acceptable painting pose.

## 7.4 Ordered source-waypoint matching

A path may pass close to the same location more than once. This can happen with loops, holes, and repeated painting geometry.

A global nearest-point search could match a source point to a later part of the trajectory and silently destroy the intended sequence.

The validator therefore matches source waypoints in chronological order.

The source sequence is:

$$
P_1\rightarrow P_2\rightarrow\cdots\rightarrow P_N
$$

The actual samples must provide a monotonically increasing sequence of matching indices:

$$
j_1<j_2<\cdots<j_N
$$

Each reference segment is then validated against its own corresponding actual trajectory interval.

The implementation can also use exact source-time correspondence when that information is available and all required conditions match.

## 7.5 Corridor validation between source waypoints

For a reference segment from $\mathbf p_i$ to $\mathbf p_{i+1}$, define:

$$
\mathbf e=\mathbf p_{i+1}-\mathbf p_i
$$

For an actual point $\mathbf p$, its projected segment fraction is:

$$
\alpha=
\operatorname{clip}
\left(
\frac{(\mathbf p-\mathbf p_i)^T\mathbf e}
{\mathbf e^T\mathbf e},
0,1
\right)
$$

The corresponding point on the reference segment is:

$$
\mathbf p_{line}=\mathbf p_i+\alpha\mathbf e
$$

The perpendicular corridor error is:

$$
e_{corridor}=\|\mathbf p-\mathbf p_{line}\|
$$

The validator checks that the actual TCP remains inside the permitted corridor and that the ordered progress does not reverse excessively.

It also interpolates reference orientation with Slerp and compares each actual orientation with the orientation expected at the same segment fraction.

Degenerate zero-length reference segments are rejected.

## 7.6 Actual cruise-speed validation

The validator calculates TCP speed using the Jacobian:

$$
v_{TCP}(t)=
\left\|\mathbf J_v(\mathbf q(t))\dot{\mathbf q}(t)\right\|
$$

The default speed tolerance is 5 percent.

For a requested cruise speed $v_{target}$, the usual comparison is:

$$
|v_{actual}-v_{target}|
\leq0.05v_{target}
$$

The validator checks the cruise region rather than expecting the TCP to maintain cruise speed during the acceleration and deceleration ramps.

It also requires a measurable cruise section. A trajectory that only accelerates and stops without a measurable constant-speed region is not accepted as a normal cruise-speed painting stroke.

## 7.7 Internal-bore surface validation

When a verified bore surface distance is supplied, the validator uses the surface-point Jacobian:

$$
\mathbf J_{surface}
=
\mathbf J_v+d\mathbf J_{axis}
$$

It checks the surface-point speed and retains the existing TCP speed cap where required.

The source surface checks also preserve the original constraints on:

- Surface hit position.
- Standoff range.
- Nozzle tilt.
- Axial roll.
- Joint validity.

The function \`surface_sample_validator()\` applies the original surface and roll constraints to the retimed samples. It caches immutable source-edge geometry and interpolation objects for efficiency, but it does not cache scene validity results or collision outcomes.

### Worked example — Position and orientation are separate tests

Suppose an actual TCP sample is only 0.2 mm from the reference line, but the nozzle orientation differs by 1.0 degrees.

- Position: $0.2$ mm is inside a 0.5 mm tolerance.
- Orientation: $1.0^\circ$ exceeds a 0.5-degree tolerance.

The pose fails. A good position cannot compensate for an invalid orientation.

### Practice 7

Why does the validator use ordered matching rather than matching every reference point to the nearest point anywhere on the actual trajectory?

**Answer**

Because a path may revisit the same spatial region. Unordered nearest-point matching can match a source waypoint to the wrong loop or later segment. Ordered matching preserves the intended painting sequence.

---

# Part 8 — Collision and live robot-state validation

## 8.1 A dynamically valid path may still collide

The following statements are different:

1. The joint positions are within their limits.
2. The joint velocities and accelerations are within their limits.
3. The TCP follows the reference painting geometry.
4. The robot is collision-free along the motion.

Passing the first three does not prove the fourth.

## 8.2 What \`certify()\` does

The function \`certify()\` in \`Fixed_X_Dynamics.py\` coordinates the timing and live validation stages.

At a high level, it:

1. Reads the selected joint path and segment descriptions.
2. Checks that consecutive segments are connected.
3. Retimes painting segments using the painting timing functions.
4. Validates painting geometry on the resulting controller samples.
5. Checks each sampled robot state through the live state-validity service.
6. Certifies transfer segments with the transfer timing and checking path.
7. Stores the accepted timing summary.

The segment connection check compares the end of one segment with the start of the next. A disconnected path is rejected rather than silently joined.

## 8.3 Live state validity

For every validation sample, the code constructs the corresponding left-arm robot state and calls the live state-validity service.

Conceptually:

$$
\text{StateValid}(\mathbf q(t),\text{planning scene})
$$

If the state is invalid, the candidate is rejected.

When contact details are available, the diagnostic identifies the reported collision-body pairs.

This is different from checking only the painting TCP against the product. The full robot state is evaluated against the active planning scene.

## 8.4 Why the actual interpolation is checked

The controller does not execute only the original waypoints. It executes a continuous trajectory between them.

Therefore, the collision checker must examine states generated from the actual retimed spline.

A collision-free list of sparse waypoints is not a collision-free continuous motion certificate.

## 8.5 Validation order and efficiency

The certification function checks painting segments before potentially expensive transfer checks. This can reject a bad painting candidate before spending substantial time validating its transfers.

This ordering is an efficiency decision. It does not remove any required validation from a candidate that is eventually accepted.

## 8.6 Transfer movement is not painting movement

The initial approach and other spray-off movements have a different purpose from the painting stroke.

Painting movement must preserve the intended TCP path and painting speed.

Transfer movement must reach the required configuration while satisfying joint limits and collision constraints. It does not need to maintain the painting TCP speed.

The timing module contains separate transfer approaches, including exact joint-edge timing, synchronized S-curve timing, local corner blending, and timing tightening. A particular AT2 call path should be interpreted from the actual options passed to the transfer helper; the existence of a helper does not mean every option is selected in every run.

### Practice 8

A candidate passes all joint velocity and acceleration checks, but one intermediate state is reported invalid by the live state-validity service. Is it acceptable?

**Answer**

No. Dynamic feasibility and collision/state validity are independent requirements. A candidate must pass both.

---

# Part 9 — Adaptive painting speed

## 9.1 Why speed can be searched without changing the painting geometry

The geometric path and the timing law are separate objects.

If the path is held fixed, the software can test different cruise speeds while retaining the same source path.

The configured speed range is checked by \`speed_range()\`:

$$
30\leq v_{min}\leq v_{max}\leq300
\quad\text{mm/s}
$$

Invalid, non-finite, boolean, or out-of-range values are rejected.

## 9.2 Six descending trial speeds

The function \`search_speed()\` tests six evenly spaced speed levels:

$$
v_i=v_{max}-\frac{v_{max}-v_{min}}{5}i
$$

for:

$$
i=0,1,2,3,4,5
$$

Example:

$$
v_{min}=50,\qquad v_{max}=150
$$

The trial speeds are:

$$
150,\ 130,\ 110,\ 90,\ 70,\ 50
\quad\text{mm/s}
$$

The first fully certified candidate is accepted as the initial passing speed.

## 9.3 Two bracket refinements

If a higher speed failed and the next tested speed passed, the algorithm performs two midpoint refinements inside that bracket.

Example:

| Trial | Speed | Result |
|---|---:|---|
| 1 | 150 mm/s | FAIL |
| 2 | 130 mm/s | FAIL |
| 3 | 110 mm/s | PASS |
| 4 | 120 mm/s | FAIL |
| 5 | 115 mm/s | PASS |

The selected speed is 115 mm/s in this example.

This is not a conventional unrestricted binary search. The algorithm uses six fixed descending trial levels and then at most two refinements after the first passing bracket.

## 9.4 Why the algorithm does not assume monotonic feasibility

It is tempting to assume:

- If 150 mm/s fails, 140 mm/s must fail or pass in a predictable way.
- If 110 mm/s passes, every lower speed must also pass.

That is not guaranteed for a complex trajectory-certification pipeline.

Different timing profiles, interpolation behavior, conservative polynomial bounds, and numerical candidate checks can cause nontrivial acceptance behavior.

The search therefore treats a passing result as a certificate for that tested speed. It does not claim that all untested speeds are impossible or feasible.

## 9.5 What happens if all six speeds fail

When the ordinary speed search does not find a passing result, \`certify_or_optimize()\` can make an additional recovery attempt at the configured minimum speed, provided optimization is enabled.

That recovery attempt allows the existing geometry/dynamics recovery process to search for a better candidate at the minimum speed.

If the recovery passes the full checks, the minimum speed is selected.

If it fails, the section has no certified AT2 speed.

## 9.6 What adaptive speed does not mean

Adaptive speed does not mean:

- Silently ignoring a joint limit.
- Accepting an unchecked trajectory.
- Changing the original source path without validation.
- Assuming a lower speed always makes every constraint pass.
- Treating a geometrically reachable path as dynamically certified.

It means testing a bounded set of requested cruise speeds and accepting only a candidate that passes the required checks.

### Practice 9

A 150 mm/s candidate fails. A 130 mm/s candidate fails. A 110 mm/s candidate passes. The first refinement at 120 mm/s fails, and the second at 115 mm/s passes.

1. What speed is selected?
2. Does this prove that 116 mm/s is impossible?
3. Does this prove that every speed below 115 mm/s will pass?

**Answer**

1. 115 mm/s.
2. No. 116 mm/s was not tested.
3. No. The search does not prove monotonic feasibility.

---

# Part 10 — Adaptive local time warping

Adaptive speed search and adaptive time warping are different mechanisms.

## 10.1 The problem with globally slowing the entire path

Suppose a long painting stroke has:

- A difficult section near one corner.
- Several easy sections where the robot has considerable dynamic headroom.

Reducing the entire path to the minimum feasible speed wastes the available headroom in the easy sections.

A local time warp attempts to spend more time only where the joint dynamics require it.

## 10.2 Change the clock, not the geometric path

Let the original time coordinate be $u$ and the new time coordinate be $t$.

Define a clock rate:

$$
r(u)=\frac{dt}{du}
$$

Then:

- $r(u)>1$ means more new time is allocated to that part of the original path.
- $r(u)<1$ means less new time is allocated.
- The geometric joint positions remain on the same baseline path.

The chain rule gives:

$$
\frac{d\mathbf q}{dt}
=
\frac{d\mathbf q}{du}\frac{du}{dt}
=
\frac{\mathbf q'(u)}{r(u)}
$$

The acceleration becomes:

$$
\frac{d^2\mathbf q}{dt^2}
=
\frac{\mathbf q''(u)}{r(u)^2}
-
\frac{\mathbf q'(u)r'(u)}{r(u)^3}
$$

The second term is important. A changing clock rate itself contributes to acceleration.

## 10.3 What \`_adaptive_warp()\` does

The function:

1. Starts from a valid minimum-speed baseline spline.
2. Estimates local dynamic demand from the baseline polynomial derivative bounds.
3. Builds a bounded, coarse clock-rate grid.
4. Creates smooth rate functions.
5. Integrates the rate to generate new timestamps.
6. Recomputes velocity and acceleration using the chain rule.
7. Builds the new controller polynomial.
8. Revalidates the full polynomial against the same joint limits.
9. Returns only a candidate that passes.

The warp tries progressively less time compression. It does not lower the permitted minimum speed to force acceptance.

If no locally compressed profile is certified, the caller retains the continuously painted uniform minimum-speed baseline as the conservative fallback, after its own geometry checks have passed.

## 10.4 Local warp does not replace geometry validation

Even though the geometric positions are intended to remain on the same baseline curve, the newly constructed controller polynomial must still be checked.

The actual interpolant, not the mathematical intention, is what matters.

### Practice 10

Why does the acceleration formula for a warped trajectory contain the term involving $r'(u)$?

**Answer**

Because the time scaling itself changes with position along the original time coordinate. A changing clock rate changes velocity, and the derivative of that changing velocity contributes an additional acceleration term.

---

# Part 11 — Short strokes, holes, and internal bores

Different painting geometries create different numerical and process constraints. The implementation has specialized paths for these cases.

## 11.1 Short strokes

A very short path may not have enough distance to accelerate to the requested cruise speed and then decelerate to zero.

A short-stroke retimer must not solve this by inventing unverified painting geometry.

The function \`_short_stroke_retime()\` is a timing-only alternative:

- It retains the supplied joint knots.
- It calculates actual TCP chord lengths.
- It rejects degenerate segments.
- It considers natural cubic and bounded C2 joint paths.
- It tries bounded ramp candidates.
- It invokes the supplied geometry check before returning a candidate.

A separate spray-off lead planner may be considered in eligible branches. Any lead candidate still requires its own geometric and live validation.

## 11.2 Manual Hole paths

Hole paths can contain corners where the original sparse waypoints do not fully describe the desired continuous motion.

The implementation has a numerical actual-TCP-arc-length alternative for eligible manual Hole cases.

The class \`_ArcLengthJointPath\` reparameterizes an unchanged joint curve using measured forward-kinematics arc length.

The implementation:

1. Samples the original joint curve densely.
2. Calculates the TCP translational Jacobian speed along that curve.
3. Numerically integrates arc length.
4. Builds a monotonic inverse map from TCP arc length to the original curve parameter.
5. Rejects stationary or non-monotonic arc-length mappings.
6. Retimes the path at the requested TCP speed.
7. Runs the original painting geometry check.

This changes the parameterization of the same joint curve. It does not automatically authorize a different TCP path.

## 11.3 Hole corner allowance

Some Hole-specific recovery paths use a defined corner allowance. The allowance is not a general permission to deviate from every painting surface.

The resulting candidate must still pass the applicable source geometry, pose, joint, and live collision checks.

The whole-stroke numerical seed recovery is also not itself a certificate. A seed is only an initial guess for the optimizer. It cannot be recorded as accepted geometry until the live admission checks succeed.

## 11.4 Internal bores

Internal bores are stricter because the nozzle must preserve the intended bore geometry.

The code identifies internal-bore sections and computes a verified axial surface distance.

For these sections:

- The surface-point speed metric is used.
- The TCP speed cap is also retained where required.
- The original surface-hit and nozzle-axis constraints remain active.
- The strict bore recovery path avoids changing the TCP or nozzle tilt.
- The discrete bore-speed fallback tests configured speed first and then a bounded lower-speed ladder.

The helper \`bore_speed_candidates()\` uses the configured speed first, followed by lower candidates from a fixed finite list, skipping any value that is not below the configured speed.

A speed is selected only after the complete candidate passes certification.

Do not confuse the internal-bore speed ladder with the six-level general adaptive speed search. They are different policies.

### Practice 11

Why does an internal-bore path need a surface-point speed calculation in addition to the ordinary TCP speed calculation?

**Answer**

Because the surface-impact point is offset from the TCP. Nozzle rotation moves that offset point. The TCP translational velocity alone does not describe the complete motion of the point where the spray reaches the bore surface.

---

# Part 12 — Candidate generation, continuity, and recovery

A dynamics failure does not necessarily mean that the original painting geometry is unreachable. It can mean that the first joint-space candidate is not suitable for the required timing.

The recovery system tries other valid ways to represent the same permitted painting geometry.

## 12.1 Source seeds are not accepted trajectories

The function \`source_seeds()\` creates numerical starting configurations from the selected source poses and an existing joint path.

A seed helps the optimizer explore a joint-space branch.

It does not prove:

- That the complete path is continuous.
- That the joint path satisfies all dynamic limits.
- That the TCP follows the source corridor.
- That the robot is collision-free.

Only the later complete validation can establish those facts.

## 12.2 Continuous joint branch selection

A redundant manipulator can have multiple joint configurations for similar TCP poses.

The same Cartesian pose may be reachable through different elbow, wrist, or joint branches.

A sequence of individually valid IK solutions can jump between branches. Such a sequence may be unsuitable for continuous painting.

The continuity search attempts to find a coherent sequence of joint configurations across the complete stroke.

The selected path must still satisfy the original orientation, roll, jump, surface, timing, and live-state requirements.

## 12.3 Integrated surface candidates

For paths with surface replacement constraints, the integrated surface candidate generator can search for a joint path and compatible TCP poses together.

This can adjust permitted nozzle tilt and roll while retaining the original surface hit and approved standoff.

The resulting candidate is checked against the original surface constraints and the full painting geometry validator.

This is a constrained geometric recovery—not an unrestricted change to the painting target.

## 12.4 Strict bore recovery

Internal bores have an additional strict recovery route.

The strict route preserves the original TCP and nozzle tilt requirements. It tries valid joint branches and timing before the more general optimizer is considered.

This is deliberately stricter than a general exterior surface recovery because the bore geometry can leave less freedom for nozzle orientation changes.

## 12.5 Numerical optimization

The general optimizer can refine joint configurations subject to the existing constraints.

The preflight callback is important: a numerically attractive solution is not accepted merely because the optimizer converged.

The callback retimes the candidate and validates the painting geometry. For applicable Hole paths, live geometry and collision checks are performed inside the candidate admission process so a rejected branch can be replaced by another candidate.

A numerical optimizer produces proposals. The certifier decides whether a proposal is acceptable.

## 12.6 Candidate selection in \`Fixed_X_Candidates.py\`

The candidate selector follows a bounded strategy:

1. It can look for a matching previously certified candidate.
2. A cached candidate is reconstructed from its source knots.
3. A new approach is planned from the current live start state.
4. The candidate receives fresh live preflight.
5. If cache reuse fails, normal candidate generation continues.
6. The first geometry candidate receives the full dynamics optimizer.
7. Additional candidates receive strict preflight, with a bounded additional optimization opportunity.
8. Duplicate candidate fingerprints are skipped.
9. If all dynamics attempts fail, the first geometric candidate can be retained as geometry-only data.

The cache does not make old collision results permanently valid. The current approach and current live preflight must be checked again.

## 12.7 Why geometry can be retained after dynamics failure

The analysis distinguishes two different facts:

- The selected geometry may be useful and geometrically reachable.
- No joint trajectory has yet passed the required dynamic and live checks.

The code can retain the geometric result while withholding the validated joint companion.

This is safer than incorrectly reporting that the geometric path itself is impossible, and safer than exporting an uncertified joint trajectory.

### Practice 12

A candidate has valid TCP geometry but fails acceleration certification. What can the system legitimately conclude?

**Answer**

It can conclude that this candidate has not passed dynamic certification. It cannot automatically conclude that the original TCP geometry is unreachable. Another joint branch or timing candidate may still pass.

---

# Part 13 — Fixed-X analysis and the AT2 integration point

## 13.1 What Fixed-X analysis means

The Fixed-X analysis context represents a stationary product position at a selected World-X coordinate.

It is not a conveyor search. The analysis works on the painting groups and source rows associated with that fixed product pose.

The analysis uses the selected robot model and the selected source path to construct candidate painting sections.

## 13.2 High-level analysis flow

The integration in \`Fixed_X_Analysis.py\` can be understood as the following sequence:

1. Confirm that the analysis is in a stationary Fixed-X context.
2. Reset the section reports and checkpoint state.
3. Capture the current robot state.
4. Load the live axial kinematic model and reach bounds.
5. Read candidate-cache data when configured.
6. Read the requested painting speed and adaptive-speed settings.
7. Separate source strokes into geometric sections.
8. Try local candidate planning for each section.
9. If needed, try candidate recovery and continuity strategies.
10. Send a selected joint candidate to AT2 dynamics certification when the configured policy requires it.
11. Record the source group, row range, planning method, dynamic status, and selected speed information.
12. Capture the joint geometry companion only when the required capture conditions are met.
13. Save reports, diagnostics, markers, and checkpoints.

The exact branches depend on whether the path is an exterior surface, a Hole, an internal bore, or another constrained section.

## 13.3 Geometric rejection versus dynamics rejection

A geometric rejection means that a source target or candidate cannot satisfy the geometric reach or surface constraints under the applicable rules.

A dynamics rejection means that the selected geometric candidate has not passed the timing, joint-limit, pose, or live-state certification process.

These should not be confused.

For example, if a source point is outside a permitted reach region, that is a geometric issue.

If a candidate reaches all source points but its retimed spline exceeds a joint acceleration limit, that is a dynamic certification issue.

## 13.4 Section recovery and subdivision

The Fixed-X analysis can divide a long stroke into smaller windows when a complete candidate cannot be found.

The goal is to recover feasible connected sections without silently connecting unrelated source groups.

The code also has bounded neighbor-seeded and endpoint recovery paths for eligible sections.

Every recovered section must still pass the appropriate geometry and dynamics checks before it can be treated as a certified joint section.

## 13.5 AT2 versus AT3

The Fixed-X module also contains AT3-specific complete-only behavior.

Do not treat every branch in \`Fixed_X_Analysis.py\` as an AT2 rule.

In particular:

- AT2 can retain partial or subdivided geometric sections according to its recovery policy.
- The AT3 complete-only policy can reject a candidate if the entire original source stroke cannot be preserved.

AT3's complete-only rejection behavior is not the definition of AT2 dynamic certification.

### Practice 13

A long stroke is split into two independently planned sections. Why must the export preserve their separate group identities?

**Answer**

Because two independently planned sections must not be silently reconnected into one continuous painting stroke. The connection itself would need a valid, planned, and certified transition. Group identity prevents accidental reconstruction of a path that was never validated.

---

# Part 14 — Painting-plan capture and result semantics

## 14.1 What \`Painting_Plan.py\` captures

The function \`capture_section()\` records:

- The selected painting poses.
- The original source row indices.
- The selected planning method.
- The joint positions for each transfer and painting segment.
- The joint names and section identity.
- Applicable internal-bore and painting-speed metadata.

The function \`write_candidate()\` writes a JSON companion containing the captured joint geometry and model signature.

## 14.2 Geometry-only status

The written companion uses the status:

    JOINT_GEOMETRY_ONLY

This label is important.

It means that the file records a selected joint geometry candidate. It is not, by itself, proof that the trajectory has passed every timing and live-scene check.

A geometry companion must not be confused with an execution-ready trajectory or a successful AT2 certificate.

## 14.3 Why the model signature matters

A joint path is meaningful only relative to the robot model that produced it.

The model signature helps identify whether the captured geometry belongs to the expected kinematic model.

A candidate generated with one model should not be assumed valid for a different joint order, link geometry, or kinematic configuration.

## 14.4 Timing metadata

When the dynamic stage succeeds, the analysis can associate the selected painting speed and timing summary with the section.

The timing summary is diagnostic information about the selected profile, cruise range, and duration.

It is not a substitute for the underlying full certification process.

## 14.5 What a successful AT2 result means

A successful AT2 certification means that the candidate passed the checks performed by the current implementation, including the applicable:

- Joint position bounds.
- Joint velocity bounds.
- Joint acceleration bounds.
- Enabled jerk bounds.
- TCP position and orientation corridor.
- TCP or bore-surface speed checks.
- Live robot-state validity and collision checks.

It does not prove that the physical robot will execute perfectly under every real-world condition.

Real execution can still be affected by calibration error, controller tracking error, payload mismatch, communication delay, unmodeled compliance, sensor error, or changes in the work cell.

### Practice 14

A JSON companion has status JOINT_GEOMETRY_ONLY. Can a student call it a fully certified execution trajectory?

**Answer**

No. It records selected joint geometry. The status explicitly distinguishes it from a fully certified execution trajectory.

---

# Part 15 — Failure diagnostics

## 15.1 Why diagnostics are necessary

A failed optimization should not be reduced to a generic message such as “trajectory failed.”

The engineer needs enough numerical context to understand which candidate, model, limits, and constraints were involved.

## 15.2 What \`AT2_Diagnostics.py\` saves

The function \`save_failure()\` records a structured numerical failure archive. Depending on the failure, it can include:

- Fixed World-X context.
- Requested speed.
- Planning method.
- Roll and tilt limits.
- Robot joint names and position limits.
- Effective velocity, acceleration, and jerk limits.
- Source target rows and poses.
- Internal-bore and Hole classifications.
- Surface-constraint presence.
- Selected poses.
- Candidate transfer and painting joint segments.
- Source numerical seeds.
- Alternate continuity seed.
- Original certification error.
- Bore recovery detail.
- Optimizer error.
- Recent recovery trace messages.

The archive is written as a compressed file in a private cache directory.

It is diagnostic numerical data, not an execution file. It does not contain a collision scene or credentials. Because it may contain robot geometry and source poses, it should be shared only with authorized people.

## 15.3 How to read a failure

A useful diagnostic review follows this order:

1. Confirm that the source rows and selected poses are the intended ones.
2. Confirm the robot model and joint order.
3. Confirm the effective limits rather than relying on nominal limits.
4. Read the original fast-path certification error.
5. Read the recovery branch and optimizer error.
6. Check whether the failure occurred in position, velocity, acceleration, jerk, TCP geometry, surface geometry, or live state validity.
7. Determine whether the result is geometry-only or fully certified.

Do not infer a geometric impossibility from a timing failure.

### Practice 15

The diagnostic says that the requested cruise speed was preserved, but the candidate exceeded an acceleration limit. What does that imply?

**Answer**

The candidate was not accepted by silently reducing the requested speed in that strict attempt. The timing policy must either find another permitted profile or candidate, or report that no candidate was certified under the selected policy.

---

# Part 16 — Worked end-to-end example

This example is deliberately simplified so that the mathematics can be checked by hand. It is not a claim about a particular physical OpenArmX run.

## 16.1 Given path

Suppose a simplified two-joint robot has a joint path parameterized by TCP distance $s$:

$$
q_1(s)=0.2s
$$

$$
q_2(s)=0.5s
$$

where $s$ is measured in metres and the joint angles are in radians.

Assume the path length is:

$$
L=0.6\text{ m}
$$

The derivatives are:

$$
q_1'(s)=0.2,\qquad q_2'(s)=0.5
$$

$$
q_1''(s)=q_2''(s)=0
$$

## 16.2 Constant cruise speed

Let:

$$
\dot{s}=0.15\text{ m/s}
$$

and:

$$
\ddot{s}=0
$$

Then:

$$
\dot q_1=0.2(0.15)=0.03\text{ rad/s}
$$

$$
\dot q_2=0.5(0.15)=0.075\text{ rad/s}
$$

The joint accelerations are zero in this idealized constant-speed section.

If the joint velocity limits are:

$$
\dot q_{1,\max}=0.5\text{ rad/s}
$$

$$
\dot q_{2,\max}=0.1\text{ rad/s}
$$

both joints pass the velocity check.

## 16.3 During acceleration

Now suppose the path speed is increasing:

$$
\dot{s}=0.10\text{ m/s}
$$

$$
\ddot{s}=0.20\text{ m/s}^2
$$

Then:

$$
\ddot q_1
=
0+0.2(0.20)
=
0.04\text{ rad/s}^2
$$

$$
\ddot q_2
=
0+0.5(0.20)
=
0.10\text{ rad/s}^2
$$

If the second joint's acceleration limit is $0.08$ rad/s², the candidate fails during acceleration even though it passed during constant-speed cruise.

This demonstrates why checking only cruise velocity is insufficient.

## 16.4 Add the controller polynomial

The software does not stop at these ideal equations. It constructs a polynomial trajectory from the selected position, velocity, and acceleration values.

It then checks the polynomial's complete interval bounds.

A candidate that passes the simplified equations at a few points can still fail the conservative polynomial bound or the subsequent dense validation.

## 16.5 Add TCP geometry

The actual joint spline is evaluated with forward kinematics.

The resulting TCP positions and orientations are compared with the reference painting path in chronological order.

If the TCP leaves the permitted corridor, the candidate fails even if the joint dynamic limits pass.

## 16.6 Add live collision checks

Finally, each actual controller sample is checked against the current planning scene.

Only after the applicable stages pass can the candidate be treated as AT2-certified.

---

# Part 17 — Code-reading map

Use this table to navigate from a concept to the source function responsible for it.

| Engineering concept | Main source | Function or code area | What to inspect |
|---|---|---|---|
| Fixed-X analysis orchestration | Fixed_X_Analysis.py | Fixed-X planning and record flow | How source strokes become sections and when AT2 is called |
| Effective MoveIt limits | Fixed_X_Dynamics.py | get_limits | Live parameter retrieval and scaling |
| Joint-path cleanup | Painting_Timing.py | clean_positions | Seven-joint input validation and duplicate removal |
| TCP distance parameter | Painting_Timing.py | retime | FK positions and cumulative chord lengths |
| Joint path interpolation | Painting_Timing.py | _bounded_joint_path | PCHIP tangents and bounded C2 quintics |
| Sinusoidal speed law | Painting_Timing.py | _profile | Start/end ramps and chain-rule inputs |
| Quintic speed law | Painting_Timing.py | _ramp_shape | Position, speed, and acceleration shapes |
| Asymmetric ramp law | Painting_Timing.py | asymmetric_paint_profile | Independent start and end ramps |
| Controller polynomial | Painting_Timing.py | _controller_spline | Position, velocity, acceleration, and BPoly |
| High-speed timing candidates | Painting_Timing.py | _high_speed_paint_retime | Bounded ramp-pair search and full polynomial validation |
| Adaptive local timing | Painting_Timing.py | _adaptive_warp | Clock-rate reparameterization |
| Joint bounds | Painting_Timing.py | validate_bounds | Position, velocity, acceleration, and optional jerk |
| Actual trajectory samples | Painting_Timing.py | validation_samples | Dense sampling of the exact controller spline |
| TCP geometry and speed | Painting_Timing.py | validate_paint_geometry | Ordered pose matching, corridor, orientation, Jacobian speed |
| Bore surface speed | Painting_Timing.py | SurfaceSpeedModel and surface_path_points | Offset surface point and adjusted Jacobian |
| Transfer timing | Painting_Timing.py | retime_transfer_* and checked_transfer | Spray-off trajectory timing alternatives |
| Full candidate certification | Fixed_X_Dynamics.py | certify | Timing, geometry, and live state validity |
| Candidate optimization | Fixed_X_Dynamics.py | _certify_at_speed | Initial certification and eligible recovery paths |
| Adaptive speed policy | Fixed_X_Dynamics.py | certify_or_optimize | Speed search and minimum-speed recovery |
| Six-level speed search | Adaptive_Paint_Speed.py | speed_range and search_speed | Bounds, descending trials, and two refinements |
| Candidate cache and retry | Fixed_X_Candidates.py | choose_certified | Reuse checks, candidate deduplication, bounded retries |
| Bore speed fallback | Fixed_X_Candidates.py | bore_speed_candidates and choose_bore_speed | Configured-first discrete speed ladder |
| Geometry capture | Painting_Plan.py | capture_section | Source poses, selected joints, and segments |
| Geometry companion output | Painting_Plan.py | write_candidate | JOINT_GEOMETRY_ONLY metadata |
| Failure archive | AT2_Diagnostics.py | save_failure | Numerical context for rejected optimization |

---

# Part 18 — Student exercises

Complete these exercises without changing the robot implementation. Use the equations and source references above.

## Exercise A — Chain-rule calculation

A joint path is:

$$
q(s)=0.4s^2
$$

At one instant:

$$
s=0.5,\quad\dot{s}=0.2,\quad\ddot{s}=0.3
$$

Calculate:

1. $q'(s)$
2. $q''(s)$
3. $\dot q$
4. $\ddot q$

**Solution**

$$
q'(s)=0.8s=0.4
$$

$$
q''(s)=0.8
$$

$$
\dot q=0.4(0.2)=0.08\text{ rad/s}
$$

$$
\ddot q=0.8(0.2)^2+0.4(0.3)
$$

$$
\ddot q=0.032+0.12=0.152\text{ rad/s}^2
$$

## Exercise B — Joint bottleneck

A path has two joints with:

$$
q_1'(s)=0.5,\qquad q_2'(s)=2.0
$$

and velocity limits:

$$
\dot q_{1,\max}=1.0,\qquad
\dot q_{2,\max}=1.2
$$

Calculate the maximum path speed from each joint and identify the bottleneck.

**Solution**

$$
\dot{s}_{1,\max}=1.0/0.5=2.0
$$

$$
\dot{s}_{2,\max}=1.2/2.0=0.6
$$

Joint 2 is the bottleneck. The admissible path speed is at most 0.6 path units/s at this location.

## Exercise C — Quintic ramp

For:

$$
g(u)=10u^3-15u^4+6u^5
$$

calculate the normalized velocity at $u=0.5$.

**Solution**

$$
g(0.5)=10(0.125)-15(0.0625)+6(0.03125)
$$

$$
g(0.5)=1.25-0.9375+0.1875=0.5
$$

At the midpoint of the quintic ramp, the speed is half the target speed.

## Exercise D — Polynomial validation

A trajectory has the following sampled joint positions:

$$
[0.8,\ 0.9,\ 0.8]
$$

The upper joint limit is 1.0 rad.

Explain why these three values do not prove that the interpolating polynomial remains below 1.0 rad.

**Solution**

The polynomial can overshoot between the three samples. The complete polynomial interval must be bounded or subdivided and validated.

## Exercise E — Pose validation

A candidate has:

- TCP position deviation: 0.4 mm.
- Orientation deviation: 0.7 degrees.

Using the default validator tolerances, determine whether the pose passes.

**Solution**

The position passes the 0.5 mm tolerance. The orientation fails the 0.5-degree tolerance. The complete pose check fails.

## Exercise F — Adaptive speed

The minimum and maximum speeds are 80 and 160 mm/s.

1. List the six initial speeds.
2. If 160, 144, and 128 fail but 112 passes, identify the first bracket.
3. Explain why a passing result at 112 does not prove all lower speeds pass.

**Solution**

The initial levels are:

$$
160,\ 144,\ 128,\ 112,\ 96,\ 80
$$

The first passing bracket is between 128 mm/s (failure) and 112 mm/s (pass). The algorithm then performs two midpoint refinements. It does not mathematically establish monotonic feasibility for untested speeds.

## Exercise G — TCP and surface speed

An internal-bore TCP has a translational velocity of 80 mm/s. Nozzle rotation contributes 30 mm/s perpendicular to that translation at the offset surface point.

Calculate the surface-point speed.

**Solution**

$$
v_s=\sqrt{80^2+30^2}=85.44\text{ mm/s}
$$

The surface speed differs from the TCP translational speed.

## Exercise H — Interpret a failed candidate

A candidate passes joint position and velocity bounds but fails the live state-validity check.

State the correct conclusion.

**Solution**

The candidate is not certified because its sampled robot state is invalid in the current planning scene. Passing joint bounds does not override collision or state validity.

## Exercise I — Geometry-only result

The planning stage creates a candidate section, but dynamics optimization fails. The system retains the source geometry and withholds the joint companion.

Explain why this is a meaningful result rather than a contradiction.

**Solution**

Geometric reachability and dynamic feasibility are different properties. The geometry can remain useful for analysis even though no fully certified joint trajectory has been found.

## Exercise J — Source tracing

Starting from a selected Fixed-X section, trace the data through:

1. Candidate capture.
2. Limit retrieval.
3. Painting retiming.
4. Controller polynomial construction.
5. Joint-bound validation.
6. TCP pose validation.
7. Live state validity.
8. Timing summary and candidate status.

For each stage, write down the input, output, and failure condition.

---

# Part 19 — AT2 engineering checklist

Before describing a candidate as AT2-certified, verify the following.

### Geometry and continuity

- [ ] The intended source group and source row order are correct.
- [ ] The selected joint path is connected across all segments.
- [ ] The source painting poses are valid.
- [ ] The actual TCP follows the ordered reference path.
- [ ] The actual TCP orientation remains within tolerance.
- [ ] Applicable surface hit, standoff, tilt, and roll constraints pass.

### Timing and joint dynamics

- [ ] Effective live joint limits have been retrieved.
- [ ] Joint positions remain within bounds.
- [ ] Joint velocities remain within bounds.
- [ ] Joint accelerations remain within bounds.
- [ ] Jerk is checked when an enabled limit is supplied.
- [ ] The controller interpolation itself has been validated.
- [ ] The selected cruise speed is the speed that was actually certified.

### TCP and process speed

- [ ] Actual TCP speed is calculated from the Jacobian and joint velocity.
- [ ] The cruise region is measurable.
- [ ] The cruise-speed tolerance passes.
- [ ] Internal-bore surface speed is checked when applicable.
- [ ] The applicable TCP speed cap is retained.

### Collision and result status

- [ ] Actual controller samples pass live state validity.
- [ ] Transfer segments pass their applicable checks.
- [ ] Candidate recovery has not bypassed required validation.
- [ ] Geometry-only output is not mistaken for a fully certified trajectory.
- [ ] Failure diagnostics are reviewed when certification fails.

---

# Final engineering principle

AT2 is not simply a function that makes a robot move more slowly.

It is a validation pipeline that connects:

$$
\boxed{
\text{Selected Geometry}
\rightarrow
\text{Path Parameterization}
\rightarrow
\text{Time Law}
\rightarrow
\text{Controller Polynomial}
\rightarrow
\text{Joint-Dynamics Validation}
\rightarrow
\text{TCP Geometry and Speed Validation}
\rightarrow
\text{Live State and Collision Validation}
}
$$

Every arrow represents a real engineering responsibility.

A successful result must satisfy the complete set of applicable checks. A reachable waypoint is not a certified trajectory. A smooth-looking animation is not a mathematical limit certificate. A valid joint polynomial is not proof of correct TCP painting geometry. A correct TCP path is not proof of collision-free robot motion.

The correct engineering question is always:

**What exact candidate was checked, against which limits and geometric constraints, using which controller interpolation, and what evidence shows that every required validation stage passed?**
