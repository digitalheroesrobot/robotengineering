# Course 8: ROS 2 and MoveIt 2 Integration for Robot Applications

## Learning objectives

- Understand the roles of ROS 2 nodes, topics, services, and actions.
- Explain how a robot description and planning configuration support MoveIt 2.
- Understand the planning and execution pipeline.
- Identify the role of controllers and trajectory execution.
- Design a testable software workflow for a painting robot.

## 1. ROS 2 application architecture

ROS 2 applications are composed of nodes that communicate through:

- Topics: asynchronous streams of messages.
- Services: request-and-response operations.
- Actions: long-running operations with feedback, results, and cancellation.

Use topics for continuous state or sensor data, services for short request-response operations, and actions for tasks such as motion execution that may take time and need feedback.

## 2. Robot description

A robot description commonly includes:

- URDF or Xacro structure.
- Link and joint definitions.
- Joint limits.
- Visual and collision geometry.
- Tool and TCP frames.
- Kinematic relationships.

The description must match the actual robot configuration. Incorrect joint axes, origins, limits, or tool frames can invalidate IK and planning.

## 3. MoveIt 2 planning configuration

MoveIt 2 uses robot-model and planning configuration to reason about the robot.

Typical elements include:
- Planning groups.
- End-effector definitions.
- Kinematics solver configuration.
- Joint limits and planning settings.
- Planning pipeline and planner selection.
- Planning-scene configuration.
- Controller and trajectory-execution configuration.

A planning group should match the intended set of joints. Confirm that the selected end-effector link is the intended TCP or tool frame.

## 4. Planning pipeline

A typical motion-planning request includes:

1. Current robot state.
2. Planning group.
3. Start state.
4. Goal pose or goal configuration.
5. Planning frame and end-effector link.
6. Path constraints and collision scene.
7. Planning time and other request settings.

The planning pipeline returns a candidate plan or a failure. A successful plan must still be checked for application-specific requirements such as Cartesian path accuracy, process speed, and controller compatibility.

## 5. Planning and execution are separate

Planning computes a trajectory. Execution sends an accepted trajectory to a controller.

A robust application should:
- Confirm the current state is fresh.
- Check planning result and trajectory validity.
- Confirm the controller is available.
- Send the trajectory through the supported execution interface.
- Monitor feedback and terminal result.
- Handle cancellation, timeout, and controller errors.

Never treat a planning response as proof that the robot physically completed the motion.

## 6. Joint-space and Cartesian tasks

Use joint-space planning for movements where a flexible route between configurations is acceptable, such as a safe initial approach.

Use Cartesian path generation when the TCP must follow a specified geometric path, such as the active painting stroke. The resulting Cartesian path must be converted to a continuous joint solution and validated.

The choice depends on task requirements; neither method replaces collision checking or trajectory validation.

## 7. State, frames, and timestamps

Common integration failures include:
- Stale joint states.
- Wrong planning frame.
- Wrong end-effector link.
- Mismatched robot descriptions between nodes.
- Incorrect TF tree.
- Inconsistent simulation time and system time.
- Controller joint-name order mismatch.

Log the planning frame, end-effector link, joint names, start state timestamp, and planning result for every request.

## 8. Practical ROS 2 workflow checklist

Before planning:
1. Confirm required nodes and controllers are available.
2. Confirm joint states are updating.
3. Confirm TF transforms are connected and current.
4. Confirm the robot model and planning group.
5. Confirm the planning scene contains required objects.
6. Confirm the requested target is expressed in the planning frame.

Before execution:
1. Confirm planning succeeded.
2. Validate trajectory points and timing.
3. Confirm controller availability and joint mapping.
4. Confirm safety and operational preconditions.
5. Execute with feedback and error handling.

## 9. Conceptual Python-style pseudocode

```python
def plan_and_execute(target, move_group, controller):
    current_state = move_group.get_current_state()
    if current_state is None:
        raise RuntimeError("No current robot state")

    plan_result = move_group.plan(target)
    if not plan_result.success:
        raise RuntimeError("Motion planning failed")

    trajectory = plan_result.trajectory
    validate_application_constraints(trajectory)

    if not controller.is_available():
        raise RuntimeError("Trajectory controller unavailable")

    execution = controller.execute(trajectory)
    result = execution.wait_for_result()

    if not result.success:
        raise RuntimeError("Trajectory execution failed")

    return result
```

This is conceptual pseudocode. Exact APIs vary by ROS 2 distribution, MoveIt 2 version, and application architecture.

## 10. OpenArmX painting workflow

A practical system can separate responsibilities:

- UI or task node: accepts operator commands and displays status.
- Path input component: loads and validates painting CSV data.
- Frame conversion component: converts targets into the selected robot frame.
- Cartesian path component: generates intermediate TCP poses.
- IK and planning component: computes feasible joint configurations and approach motions.
- Collision-scene component: maintains robot and work-cell geometry.
- Trajectory validation component: checks timing and application constraints.
- Controller interface: executes the accepted trajectory.
- Monitoring component: records progress, errors, and measured state.

Keep the robot-control loop independent from heavy UI or visualization work. Use explicit action states and cancellation handling for long-running operations.

## 11. Exercises

1. When should a ROS 2 action be preferred over a service?
2. Why must the planning group and end-effector link be checked?
3. Explain why planning success and execution success are different.
4. Name four common causes of planning-frame or state errors.
5. Which parts of a painting application should be separated into independently testable components?

## 12. Answer key

1. For long-running tasks that need feedback, cancellation, and a final result.
2. They determine which joints move and which tool frame defines the target.
3. A plan is a computed trajectory; execution depends on controllers, hardware, tracking, and runtime conditions.
4. Stale joint states, incorrect TF, wrong planning frame, mismatched robot descriptions, wrong joint names, or time-source mismatch.
5. Path loading, frame conversion, Cartesian generation, IK/planning, collision scene, trajectory validation, execution, and monitoring.

## 13. Summary

ROS 2 provides communication and application structure; MoveIt 2 provides robot modeling and motion-planning capabilities. Reliable integration requires correct frames, fresh state, validated trajectories, controller checks, and monitored execution.
