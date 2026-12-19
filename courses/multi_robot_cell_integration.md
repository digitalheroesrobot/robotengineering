# Course 9: Multi-Robot Cell Planning and Integration

## Learning objectives

- Model multiple robot bases in one World frame.
- Convert a shared product path into each robot's base frame.
- Identify inter-robot collision and shared-resource conflicts.
- Understand sequential and coordinated station workflows.
- Design validation for a multi-robot work cell.

## 1. One World, multiple robot bases

A multi-robot cell has one shared World frame and a separate base frame for each robot.

For robot $i$, the product-to-base transform is:

$$
{}^{R_i}T_C = ({}^{W}T_{R_i})^{-1}{}^{W}T_C
$$

A CAD or product-frame target is transformed separately for each robot. The same physical target will normally have different coordinates in each robot base frame.

Do not reuse one robot's base transform for another robot.

## 2. Independent planning

Each robot can have its own:
- Robot model and joint state.
- Planning group and end-effector.
- Base-frame transform.
- Collision geometry.
- Reachability and trajectory result.

A robot's successful plan does not prove another robot can reach the same product region.

## 3. Shared work-cell collision checking

Individual robot planning is not sufficient when robots share a workspace.

Check:
- Robot 1 against Robot 2 and Robot 3.
- Tools and attached objects against other robots.
- Robots against the product, conveyor, fixtures, and other obstacles.
- Moving product or conveyor geometry over time.
- Shared access zones and station occupancy.

A combined planning scene or coordinated validation system must represent the relevant robots and objects consistently.

## 4. Sequential versus simultaneous operation

### Sequential operation

Only one robot occupies or operates in a shared region at a time. The next robot starts after the previous task reaches a verified completion state.

This is easier to reason about but may reduce throughput.

### Simultaneous operation

Robots work at the same time. Their trajectories must be checked for time-dependent interference, not merely as separate static paths.

A safe schedule may require time windows, reserved zones, coordination, or re-planning.

## 5. Conveyor and moving-product coordination

If the product moves, the target path changes relative to the robot base over time.

A system must define:
- Product pose and velocity source.
- Conveyor coordinate frame and direction.
- Tracking timestamp and latency.
- Whether the product is stopped during painting.
- How robot trajectories are synchronized with product motion.

Do not assume that a static product transform remains valid while a conveyor is moving.

## 6. Task allocation

Assign product regions or operations based on:
- Reachability.
- Tool orientation limits.
- Collision clearance.
- Process requirements.
- Cycle time.
- Robot availability and station sequence.

A simple nearest-robot rule may fail when orientation, obstacles, or trajectory continuity are considered.

## 7. Multi-robot validation workflow

1. Establish the shared World frame.
2. Calibrate every robot base relative to World.
3. Establish the product pose and product frame.
4. Transform the desired product path into each candidate robot base frame.
5. Generate and validate each robot's Cartesian path and IK sequence.
6. Check robot-to-robot and robot-to-environment collisions.
7. Allocate work and define station scheduling.
8. Validate time-dependent interactions for simultaneous or moving-product operation.
9. Simulate the complete sequence.
10. Commission each robot and the integrated cell under approved safety procedures.

## 8. OpenArmX three-robot example

For three robots, calculate three independent transforms:

$$
{}^{R1}T_C=({}^{W}T_{R1})^{-1}{}^{W}T_C
$$

$$
{}^{R2}T_C=({}^{W}T_{R2})^{-1}{}^{W}T_C
$$

$$
{}^{R3}T_C=({}^{W}T_{R3})^{-1}{}^{W}T_C
$$

Keep source painting CSV data in its documented source frame. Apply the selected robot's transformation in a clearly defined conversion stage. Do not apply a transform twice.

A sequential station workflow should explicitly represent states such as waiting for product, product positioning, robot preflight, painting, completion, and conveyor release. A transition should occur only after its required conditions are confirmed.

## 9. Exercises

1. Why does the same CAD path produce different robot-base coordinates for different robots?
2. Why can individually collision-free robot paths collide when executed simultaneously?
3. What extra information is needed to plan against a moving conveyor product?
4. Compare sequential and simultaneous operation.
5. Why is task allocation more complex than assigning each point to the nearest robot?

## 10. Answer key

1. Each robot has a different pose relative to World.
2. The robots may occupy the same region at the same time even though each path is safe when checked alone.
3. Product pose, velocity, timestamp, latency, conveyor frame, and motion policy.
4. Sequential operation is simpler to coordinate; simultaneous operation can improve throughput but needs time-dependent coordination and collision validation.
5. Reachability, orientation, continuity, obstacles, process constraints, and cycle time also matter.

## 11. Summary

Multi-robot integration requires consistent frames, independent robot planning, shared collision validation, and explicit scheduling. A collection of individually successful robot plans is not automatically a safe multi-robot program.
