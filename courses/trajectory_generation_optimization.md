# Course 7: Robot Trajectory Generation and Optimization

## Learning objectives

- Distinguish a geometric path from a time-parameterized trajectory.
- Understand position, velocity, and acceleration constraints.
- Explain time scaling and trajectory parameterization.
- Recognize discontinuities and their effect on robot motion.
- Evaluate trajectory smoothness, duration, and process requirements.

## 1. Path versus trajectory

A path describes geometry. A trajectory describes how the robot moves along that geometry over time.

A joint-space path is $q(s)$. A time scaling $s(t)$ produces a trajectory:

$$
q(t)=q(s(t))
$$

The path answers "where does the robot move?" The trajectory answers "where is the robot at each time, and how fast is it moving?"

The derivatives are:

$$
\dot q(t)=\frac{dq}{ds}\dot s
$$

$$
\ddot q(t)=\frac{d^2q}{ds^2}\dot s^2+\frac{dq}{ds}\ddot s
$$

These relationships explain why changing speed affects acceleration as well.

## 2. Joint constraints

Each joint has allowable position, velocity, and acceleration ranges:

$$
q_{min} \le q(t) \le q_{max}
$$

$$
|\dot q(t)| \le \dot q_{max}
$$

$$
|\ddot q(t)| \le \ddot q_{max}
$$

The actual limits must come from the robot model, controller configuration, and hardware specifications. Do not substitute guessed limits.

A trajectory must also respect any controller-specific requirements, such as supported interpolation and timing conventions.

## 3. Why smoothness matters

A trajectory with abrupt changes can cause vibration, tracking error, mechanical stress, or poor process quality.

Important quantities include:

- Position $q(t)$.
- Velocity $\dot q(t)$.
- Acceleration $\ddot q(t)$.
- Jerk $\dddot q(t)$.

A position-continuous trajectory can still have a velocity jump. A velocity-continuous trajectory can still have an acceleration jump. Select continuity requirements appropriate to the robot and application.

For painting, changes in TCP speed can affect coating consistency. The process may require a nearly constant TCP speed during active spraying, with acceleration and deceleration performed outside the critical coating region when possible.

## 4. Time parameterization

Given a valid geometric path, time parameterization assigns a timing law while satisfying limits.

Common approaches include:
- Trapezoidal or triangular velocity profiles for simple motions.
- Polynomial profiles for specified endpoint conditions.
- S-curve profiles with bounded jerk.
- Path time-parameterization algorithms that account for joint velocity and acceleration limits.

A simple cubic interpolation between scalar endpoints $x_0$ and $x_1$ over duration $T$, with zero endpoint velocities, is:

$$
x(t)=x_0+(x_1-x_0)(3u^2-2u^3), \quad u=t/T
$$

This gives zero velocity at both endpoints. It is an educational example, not a universal multi-joint time-parameterization algorithm.

## 5. Cartesian process speed and joint speed

A constant TCP speed does not imply constant joint speeds. The relationship depends on the robot Jacobian:

$$
\dot x = J(q)\dot q
$$

Here, $\dot x$ is the TCP spatial velocity under a clearly defined convention, and $J(q)$ is the corresponding Jacobian.

Near a singularity, small Cartesian motion can require large joint velocities. A planner must check whether the requested TCP speed is achievable without violating joint limits.

## 6. Optimization objectives

Trajectory optimization balances multiple goals:

- Short execution time.
- Low joint velocity, acceleration, or jerk.
- Small deviation from the desired Cartesian path.
- Clearance from obstacles.
- Consistent painting speed and orientation.
- Reduced unnecessary joint movement.

These objectives can conflict. A faster trajectory may have less clearance or higher acceleration. A smooth trajectory may take longer. Define hard safety constraints separately from objectives that can be traded off.

## 7. Validation before execution

For every trajectory, check:

1. Joint positions remain within limits.
2. Velocity and acceleration remain within configured limits.
3. Timing values are valid and strictly increasing.
4. Start and end states match the intended states.
5. No unacceptable discontinuities occur.
6. Cartesian tracking error remains within tolerance.
7. Collision and process constraints remain satisfied.
8. The controller accepts the trajectory format and timing.

A trajectory that is mathematically smooth is not automatically safe for hardware.

## 8. Practical Python example: cubic scalar profile

```python
import numpy as np

def cubic_profile(x0, x1, duration, samples=101):
    if duration <= 0:
        raise ValueError("duration must be positive")

    t = np.linspace(0.0, duration, samples)
    u = t / duration
    blend = 3.0 * u**2 - 2.0 * u**3
    position = x0 + (x1 - x0) * blend

    velocity = (x1 - x0) * (6.0*u - 6.0*u**2) / duration
    acceleration = (
        (x1 - x0) * (6.0 - 12.0*u) / duration**2
    )
    return t, position, velocity, acceleration

t, x, v, a = cubic_profile(0.0, 1.0, duration=2.0)
print("Peak speed:", np.max(np.abs(v)))
print("Peak acceleration:", np.max(np.abs(a)))
```

This profile demonstrates time scaling for one scalar coordinate. A robot trajectory requires coordinated multi-joint parameterization and limit checks.

## 9. OpenArmX painting application

For a painting trajectory:

1. Start with a validated Cartesian path and its continuous joint solution.
2. Define the desired TCP process speed and allowable deviation.
3. Apply time parameterization under the actual robot joint limits.
4. Check joint velocity, acceleration, and any configured jerk limits.
5. Verify TCP speed and orientation throughout the active painting region.
6. Avoid abrupt speed changes at segment boundaries.
7. Validate the final trajectory with the robot controller's requirements.
8. Run simulation and controlled commissioning tests before production.

Do not increase speed by simply multiplying timestamps without rechecking acceleration, velocity, tracking, and process quality.

## 10. Exercises

1. Explain the difference between $q(s)$ and $q(t)$.
2. If a path is traversed twice as fast, what happens to velocity and acceleration under uniform time scaling?
3. Why can constant TCP speed require changing joint speeds?
4. List four checks required before sending a trajectory to a controller.
5. Explain why the painting region may need a different speed policy from the approach and retreat motions.

## 11. Answer key

1. $q(s)$ is geometric configuration along a path; $q(t)$ is configuration as a function of time.
2. Under uniform time scaling, velocity magnitude doubles and acceleration magnitude becomes four times as large.
3. The Jacobian varies with configuration and maps joint velocity to TCP velocity.
4. Examples: position limits, velocity limits, acceleration limits, valid timestamps, continuity, collision clearance, and Cartesian tracking error.
5. Coating quality may depend on consistent TCP speed, while approach and retreat motions prioritize safe transitions.

## 12. Summary

A path becomes executable only after it is assigned timing and checked against robot and process constraints. Optimize smoothness and duration without sacrificing safety, tracking accuracy, or painting quality.

## 13. Hands-on Python lab: quintic time scaling and limit checks

A quintic scalar profile can start and finish with zero velocity and acceleration.

```python
import numpy as np

def quintic(start, finish, duration, samples=201):
    if duration <= 0 or samples < 2:
        raise ValueError("Invalid duration or sample count")
    t = np.linspace(0.0, duration, samples)
    u = t / duration
    b = 10*u**3 - 15*u**4 + 6*u**5
    db = 30*u**2 - 60*u**3 + 30*u**4
    ddb = 60*u - 180*u**2 + 120*u**3
    delta = finish - start
    return t, start + delta*b, delta*db/duration, delta*ddb/duration**2

def report_limits(qd, qdd, vmax, amax):
    peak_v = float(np.max(np.abs(qd)))
    peak_a = float(np.max(np.abs(qdd)))
    return {
        "peak_velocity": peak_v,
        "peak_acceleration": peak_a,
        "velocity_pass": peak_v <= vmax,
        "acceleration_pass": peak_a <= amax,
    }

if __name__ == "__main__":
    t, q, qd, qdd = quintic(0.0, 1.2, 2.0)
    print(report_limits(qd, qdd, vmax=1.0, amax=2.0))
    print("Endpoint velocity:", qd[0], qd[-1])
    print("Endpoint acceleration:", qdd[0], qdd[-1])
```

**Exercises**
1. Increase duration to 3 seconds. Compare peak velocity and acceleration.
2. Reduce duration until one configured limit fails.
3. Extend the calculation to a vector of joint start and end positions.
4. Check every joint independently and report the joint name that violates a limit.
5. Explain why this scalar profile is not a complete robot time-parameterization algorithm.

This exercise does not model torque, jerk limits, path curvature constraints, or controller-specific interpolation. Use actual robot limits from its validated configuration; never guess hardware limits.
