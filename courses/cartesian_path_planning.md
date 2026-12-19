# Course 4: Cartesian Path Planning for Robotic Painting

## Learning objectives

By the end of this course, you should be able to:

- Explain the difference between a Cartesian path and a joint-space path.
- Generate intermediate TCP poses between painting waypoints.
- Interpolate both position and orientation.
- Select an appropriate Cartesian path resolution.
- Understand why waypoint IK success does not prove that the complete path is feasible.
- Validate a painting path before execution.

## 1. What is a Cartesian path?

A Cartesian path describes the desired motion of the Tool Center Point (TCP) in task space. A pose contains position and orientation:

$$
{}^{R}T_{TCP}(s) =
\begin{bmatrix}
{}^{R}R_{TCP}(s) & {}^{R}p_{TCP}(s) \\
0 & 1
\end{bmatrix}
$$

Here, $s$ is a path parameter. It can represent normalized progress from 0 to 1; it is not necessarily time.

For painting, the path describes where the spray-gun TCP should travel relative to the product surface and how the tool should be oriented.

A joint-space path instead describes the robot configuration:

$$
q(s) = [q_1(s), q_2(s), \ldots, q_n(s)]^T
$$

The two paths describe the same robot motion in different spaces, but they are not interchangeable.

## 2. Straight-line position interpolation

Given two TCP positions $p_0$ and $p_1$, linear interpolation is:

$$
p(s) = (1-s)p_0 + sp_1, \qquad 0 \le s \le 1
$$

For example, from $(0.30, 0.20, 0.40)$ m to $(0.50, 0.20, 0.40)$ m, the midpoint is $(0.40, 0.20, 0.40)$ m.

If the required maximum spacing is $d_{max}$, choose at least:

$$
N = \left\lceil \frac{\|p_1-p_0\|}{d_{max}} \right\rceil
$$

segments and generate $N+1$ points, including both endpoints. A 100 mm line with a 1 mm maximum interval therefore needs 100 segments and 101 points.

The interval is a geometric sampling choice. It is not a velocity or timing command.

## 3. Circular and curved paths

A circular arc can be parameterized around a center $c$ and orthonormal in-plane directions $u$ and $v$:

$$
p(\theta)=c+r(\cos\theta\,u+\sin\theta\,v)
$$

where $r$ is the radius. The angle changes from the start angle to the end angle.

For a general curved surface, paths may be generated from CAD geometry, surface parameterization, splines, or sampled curves. The path generator must preserve the intended relationship between the TCP and the surface.

A smooth-looking curve in a CAD viewer is not automatically a valid robot path. Sampling density, curvature, tool orientation, reachability, and collision constraints all matter.

## 4. Orientation interpolation

Position interpolation alone is insufficient for painting. The spray gun must maintain a required direction and angle relative to the surface.

Euler-angle interpolation can be problematic because Euler angles have convention-dependent representations and can exhibit discontinuities. A common method is quaternion spherical linear interpolation (SLERP):

$$
q(s)=\operatorname{SLERP}(q_0,q_1,s)
$$

Normalize input quaternions and use a consistent quaternion convention. Since $q$ and $-q$ represent the same rotation, choose the equivalent signs that produce the intended shortest interpolation when appropriate.

For every generated pose, combine the interpolated position and orientation into a complete rigid transform.

## 5. From Cartesian poses to joint configurations

For each desired TCP pose, an inverse-kinematics solver finds one or more candidate joint configurations:

$$
FK(q_i) \approx T_i
$$

A useful sequence-solving strategy is:

1. Solve the first pose using the current or a known valid robot configuration as the seed.
2. Use the previous accepted solution as the seed for the next pose.
3. Reject solutions outside joint limits.
4. Compare candidate solutions for continuity.
5. Check singularity proximity and collision constraints.
6. Record failures and do not silently skip required painting poses.

Using the previous solution as the next seed often helps maintain a consistent IK branch, but it does not guarantee success.

## 6. Why waypoint checks are not enough

Two consecutive poses can each have valid IK solutions while the transition between their joint configurations is unsafe or discontinuous.

A complete validation should examine:

- Position and orientation error at each sample.
- Joint limits and joint changes between samples.
- Singularities and poor conditioning.
- Self-collision and environment collision.
- Whether the interpolated joint motion follows the required Cartesian path closely enough.
- Whether the robot can execute the path within velocity and acceleration limits.

For high-curvature areas or near obstacles, adaptive subdivision may be needed. Increase sampling where geometric deviation, joint change, or collision risk is high.

## 7. Path resolution and performance

Smaller Cartesian spacing can improve geometric fidelity, but it increases IK and collision-checking workload.

Choose resolution based on:
- Surface curvature.
- Allowed TCP path error.
- Tool size and spray-process requirements.
- Robot kinematics and proximity to singularities.
- Collision geometry and clearance.
- Available computation time.

Do not assume that 1 mm spacing is always necessary or always sufficient. Validate the chosen resolution against an explicit error tolerance.

## 8. Practical Python example: linear interpolation

```python
import numpy as np

def interpolate_line(start, end, max_spacing):
    start = np.asarray(start, dtype=float)
    end = np.asarray(end, dtype=float)

    if max_spacing <= 0:
        raise ValueError("max_spacing must be positive")

    distance = np.linalg.norm(end - start)
    segments = max(1, int(np.ceil(distance / max_spacing)))

    return [
        start + (end - start) * (i / segments)
        for i in range(segments + 1)
    ]

points = interpolate_line(
    [0.30, 0.20, 0.40],
    [0.50, 0.20, 0.40],
    max_spacing=0.001,
)

print("Generated points:", len(points))
print("First:", points[0])
print("Last:", points[-1])
```

This example interpolates position only. A production painting planner must also interpolate orientation and validate the resulting complete poses.

## 9. OpenArmX painting workflow

A practical workflow is:

1. Load the original painting path from CSV.
2. Confirm the coordinate frame, units, TCP definition, and orientation convention.
3. Transform poses into the selected robot's planning frame.
4. Generate intermediate Cartesian poses at a justified resolution.
5. Solve IK sequentially while maintaining solution continuity.
6. Validate joint limits, singularities, and collisions.
7. Check Cartesian tracking error along the resulting joint path.
8. Time-parameterize the accepted path in the trajectory-generation stage.
9. Execute only after the required preflight checks pass.

Keep the source CSV unchanged. Treat generated samples and joint solutions as derived planning data.

## 10. Exercises

1. A 250 mm straight path must have no interval larger than 2 mm. How many segments and points are required?
2. Explain why interpolating XYZ while keeping an arbitrary fixed orientation may be wrong for a curved product surface.
3. Why should the previous accepted IK solution usually be used as the next seed?
4. Give two reasons why every waypoint can pass IK while the complete path still fails validation.
5. Explain the difference between path spacing and TCP speed.

## 11. Answer key

1. 125 segments and 126 points.
2. The tool direction may no longer follow the required surface normal or process angle.
3. It can encourage consistent IK branch selection and reduce abrupt joint changes.
4. The transition may violate joint limits, be discontinuous, approach a singularity, or collide between samples.
5. Spacing is distance between geometric samples; speed is distance traveled per unit time.

## 12. Summary

- Cartesian paths define the desired TCP geometry.
- Joint-space paths define robot configurations.
- Position and orientation must both be planned.
- IK must be solved as a continuous sequence, not as unrelated isolated points.
- The complete path must be validated before time parameterization and execution.

## 13. Hands-on Python lab: interpolate complete TCP poses

This lab adds quaternion SLERP to the position interpolation exercise. Quaternion order is [x, y, z, w].

```python
import numpy as np

def unit(q):
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError("Zero quaternion")
    return q / n

def slerp(q0, q1, u):
    a, b = unit(q0), unit(q1)
    dot = float(np.dot(a, b))
    if dot < 0:
        b, dot = -b, -dot
    dot = np.clip(dot, -1.0, 1.0)
    if dot > 0.9995:
        return unit(a + u * (b - a))
    theta = np.arccos(dot)
    return (np.sin((1-u)*theta)*a + np.sin(u*theta)*b) / np.sin(theta)

def interpolate_poses(p0, q0, p1, q1, max_spacing=0.005):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    if p0.shape != (3,) or p1.shape != (3,) or max_spacing <= 0:
        raise ValueError("Invalid position or spacing")
    n = max(1, int(np.ceil(np.linalg.norm(p1-p0)/max_spacing)))
    return [
        ((1-u)*p0 + u*p1, slerp(q0, q1, u))
        for u in np.linspace(0, 1, n+1)
    ]

if __name__ == "__main__":
    path = interpolate_poses(
        [0.30, 0.20, 0.40], [0, 0, 0, 1],
        [0.50, 0.20, 0.40], [0, 0, 0.70710678, 0.70710678],
        0.005,
    )
    print("Generated poses:", len(path))
    print("Maximum position interval:",
          max(np.linalg.norm(path[i+1][0]-path[i][0])
              for i in range(len(path)-1)))
    print("Quaternion norms:", [round(np.linalg.norm(q), 8) for _, q in path[:3]])
```

**Exercises**
1. Change spacing to 2 mm and calculate the expected pose count.
2. Add a test that all quaternion norms equal 1 within 1e-9.
3. Reverse the endpoints and compare the reversed result.
4. Explain why successful interpolation does not prove IK reachability or collision freedom.
5. Extend the function to interpolate a list of waypoints without duplicating segment boundary poses.

Expected result for a 200 mm straight segment at 5 mm spacing: 41 poses, including both endpoints.
