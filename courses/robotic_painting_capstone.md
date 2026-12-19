# Course 12: Integrated Robotic Painting Capstone

## Project objective

Design, validate, and demonstrate a complete robotic painting workflow. The capstone connects all previous courses: kinematics, motion planning, coordinate frames, Cartesian paths, trajectory generation, collision checking, calibration, ROS 2/MoveIt 2, and multi-robot integration.

The project should be completed in simulation first. Hardware commissioning must follow the applicable risk assessment and approved operating procedures.

## 1. Required system inputs

Document the following before implementation:

- Robot model, joint limits, and planning group.
- Tool geometry and calibrated TCP.
- Product CAD model and product coordinate frame.
- Robot base poses in the shared World frame.
- Painting path source, units, and orientation convention.
- Work-cell collision objects and allowed contacts.
- Process speed and path-error requirements.
- Controller and execution interface.

Do not proceed with ambiguous units, unknown frame conventions, or unverified tool transforms.

## 2. Required pipeline

### Stage A: Input validation

- Load the painting path.
- Validate columns, numeric values, units, and orientation convention.
- Reject malformed or incomplete data.
- Preserve the original input file.

### Stage B: Coordinate conversion

- Establish the product pose in World.
- Establish the selected robot base pose in World.
- Compute the product-to-robot transform.
- Transform complete poses, not just XYZ positions.
- Verify sample points independently.

### Stage C: Cartesian path generation

- Generate intermediate poses at a justified resolution.
- Interpolate position and orientation.
- Preserve required tool-to-surface geometry.
- Record generated path samples and source indices.

### Stage D: IK and reachability

- Solve IK sequentially.
- Use consistent seeds where appropriate.
- Check joint limits and continuity.
- Report unreachable or invalid samples explicitly.
- Do not silently remove required painting regions.

### Stage E: Motion planning and collision validation

- Plan the initial approach and retreat.
- Validate the complete painting path.
- Check self-collision and environment collision.
- Check inter-robot interference if multiple robots are involved.
- Report the first failure with its path index and relevant details.

### Stage F: Trajectory generation

- Apply time parameterization.
- Enforce configured joint velocity and acceleration limits.
- Check smoothness and timing.
- Verify TCP speed and Cartesian tracking error in the painting region.

### Stage G: Execution and monitoring

- Confirm fresh robot state and controller availability.
- Perform preflight checks.
- Execute with feedback and cancellation handling.
- Monitor tracking, status, and errors.
- Stop or abort according to the system's approved fault policy.

## 3. Required deliverables

Each student or team submits:

1. System architecture diagram.
2. Frame diagram showing World, Robot Base, Product, Flange, and TCP.
3. Input-path validation report.
4. Coordinate transformation calculations and verification.
5. Cartesian path visualization and sampling rationale.
6. IK reachability and continuity report.
7. Collision validation report.
8. Time-parameterized trajectory and limit-check report.
9. Simulation recording or reproducible simulation procedure.
10. Final technical report describing failures, corrections, and limitations.

## 4. Acceptance criteria

The project is complete only when:

- Every pose has a documented source frame and unit.
- Coordinate conversions are independently verified.
- The required painting path is preserved within the specified tolerance.
- IK and joint continuity checks pass for the accepted path.
- Joint position, velocity, and acceleration limits are respected.
- Collision checks pass for all required phases.
- The approach, painting, and retreat motions are validated.
- The trajectory is accepted by the configured controller in simulation.
- Execution results and errors are recorded.
- Any unverified assumptions and remaining risks are clearly documented.

Set numeric tolerances from the robot, tool, process, and project requirements. Do not invent acceptance limits.

## 5. Suggested project milestones

1. **Model:** robot, tool, product, and work-cell frames.
2. **Transform:** convert product path into robot base coordinates.
3. **Generate:** create a sampled Cartesian path.
4. **Solve:** compute a continuous IK sequence.
5. **Validate:** check limits, singularities, and collisions.
6. **Time:** generate a smooth executable trajectory.
7. **Simulate:** execute the complete workflow and record results.
8. **Review:** explain design decisions, test evidence, and limitations.

## 6. Final review questions

1. Why is IK not a complete motion planner?
2. Why must a complete pose be transformed between coordinate frames?
3. What is the difference between a Cartesian path and a joint trajectory?
4. Why can a path with reachable waypoints still be infeasible?
5. What does time parameterization add to a geometric path?
6. Why is collision checking required along the path?
7. What is the purpose of TCP calibration?
8. What must be coordinated when multiple robots share a workspace?
9. What evidence is required before hardware execution?

## 7. Final engineering principle

A successful robotic painting system is not simply a robot that can reach a list of points. It is a validated chain from correctly defined product geometry and coordinate frames through continuous kinematics, collision-free planning, time-parameterized motion, calibrated tooling, and monitored execution.

## 13. Hands-on Python lab: an integrated, testable painting-path pipeline

This capstone builds a small, executable foundation for path validation, sampling, and frame conversion. It intentionally does not fake IK or collision results; those stages must be connected to the actual robot model and planning scene.

Install NumPy:

```bash
python -m pip install numpy
```

Save as `painting_pipeline.py`:

```python
import numpy as np

def validate_path(points):
    points = np.asarray(points, dtype=float)
    errors = []
    if points.ndim != 2 or points.shape[1] != 3:
        errors.append("Expected an N x 3 XYZ array")
    elif len(points) < 2:
        errors.append("At least two points are required")
    elif not np.all(np.isfinite(points)):
        errors.append("Path contains NaN or infinity")
    return {"pass": not errors, "errors": errors}

def sample_polyline(points, max_spacing):
    points = np.asarray(points, dtype=float)
    report = validate_path(points)
    if not report["pass"]:
        raise ValueError("; ".join(report["errors"]))
    if max_spacing <= 0:
        raise ValueError("max_spacing must be positive")
    output = [points[0]]
    for a, b in zip(points[:-1], points[1:]):
        count = max(1, int(np.ceil(np.linalg.norm(b-a)/max_spacing)))
        output.extend(a + (b-a)*(i/count) for i in range(1, count+1))
    return np.asarray(output)

def transform_points(T_target_source, points):
    T = np.asarray(T_target_source, dtype=float)
    points = np.asarray(points, dtype=float)
    if T.shape != (4, 4) or points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("Expected 4x4 transform and N x 3 points")
    homogeneous = np.column_stack((points, np.ones(len(points))))
    return (T @ homogeneous.T).T[:, :3]

if __name__ == "__main__":
    source = np.array([[0.30, 0.20, 0.40],
                       [0.40, 0.20, 0.42],
                       [0.50, 0.20, 0.40]])
    report = validate_path(source)
    if not report["pass"]:
        raise RuntimeError(report["errors"])

    sampled = sample_polyline(source, 0.005)
    T_robot_product = np.eye(4)
    T_robot_product[:3, 3] = [0.1, -0.2, 0.0]
    robot_path = transform_points(T_robot_product, sampled)

    intervals = np.linalg.norm(np.diff(sampled, axis=0), axis=1)
    print("Source points:", len(source))
    print("Sampled points:", len(sampled))
    print("Maximum spacing:", float(np.max(intervals)))
    print("First robot-frame point:", robot_path[0])
```

Save as `test_painting_pipeline.py`:

```python
import unittest
import numpy as np
from painting_pipeline import validate_path, sample_polyline, transform_points

class PipelineTests(unittest.TestCase):
    def test_rejects_nan(self):
        self.assertFalse(validate_path([[0, 0, 0], [np.nan, 0, 0]])["pass"])

    def test_spacing(self):
        path = sample_polyline([[0, 0, 0], [0.1, 0, 0]], 0.002)
        step = np.linalg.norm(np.diff(path, axis=0), axis=1)
        self.assertLessEqual(float(step.max()), 0.002 + 1e-12)

    def test_translation(self):
        T = np.eye(4)
        T[:3, 3] = [1, 2, 3]
        np.testing.assert_allclose(transform_points(T, [[0, 0, 0]])[0],
                                   [1, 2, 3])

if __name__ == "__main__":
    unittest.main()
```

Run both scripts:

```bash
python painting_pipeline.py
python -m unittest -v
```

**Further assignments**
1. Add CSV loading with required-column, unit, and numeric validation.
2. Add quaternion orientation validation and interpolation.
3. Add transform round-trip tests.
4. Integrate the real IK solver and record one result for every requested pose.
5. Integrate the real collision checker and report the first invalid sample.
6. Validate joint position, velocity, acceleration, and trajectory timestamps.
7. Make the pipeline fail closed: missing or unknown validation results must never be treated as PASS.

Final report: record input identity, frame conventions, source/generated point counts, IK and collision results, trajectory checks, software versions, and limitations. Distinguish simulation evidence from hardware commissioning.
