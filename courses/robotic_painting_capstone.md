# Course 10: Integrated Robotic Painting Capstone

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
