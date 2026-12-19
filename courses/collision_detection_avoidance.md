# Course 7: Collision Detection and Avoidance for Robotics

## Learning objectives

- Distinguish collision detection from collision avoidance.
- Identify robot self-collision and environment collision.
- Understand collision geometry, allowed contacts, and clearance.
- Explain how collision checking is used during planning and path validation.
- Build a repeatable collision-validation workflow.

## 1. Collision detection versus avoidance

Collision detection answers: "Do these geometric bodies intersect or violate a configured clearance rule?"

Collision avoidance answers: "How can the robot move while preventing prohibited contacts?"

Detection is a test. Avoidance is a planning or control strategy that uses such tests.

A collision-free endpoint does not prove that the path between endpoints is collision-free.

## 2. Collision categories

- Self-collision: one robot link collides with another link.
- Robot-environment collision: a robot link contacts a fixture, conveyor, product, wall, or other modeled object.
- Inter-robot collision: two robots or their tools enter conflicting space.
- Tool/process collision: the end effector or attached equipment contacts an unintended surface.

Some contact is intentional. A gripper may contact an object, or a process tool may be designed to approach a surface. Such contacts must be represented by explicit, narrowly defined allowed-contact rules rather than by disabling collision checking broadly.

## 3. Collision geometry

Robot descriptions commonly use separate visual and collision geometry.

- Visual geometry is optimized for appearance.
- Collision geometry is used for geometric checks and should be suitable for reliable, efficient collision queries.

Collision geometry that is too coarse may miss important interference. Geometry that is unnecessarily detailed can make planning slow.

Check model scale, mesh origin, frame attachment, and transforms. A mesh in millimeters interpreted as meters can make the collision scene meaningless.

## 4. Collision scene

A planning scene typically includes:

- Robot model and current joint state.
- Self-collision configuration.
- World collision objects.
- Attached objects and their attachment links.
- Allowed collision matrix or equivalent contact policy.
- Padding or clearance settings, if used.

The scene must match the real work cell closely enough for the intended validation. Stale product poses or missing fixtures can invalidate a collision result.

## 5. Collision checking along a path

For a path $q(s)$, collision checking evaluates robot geometry at sampled configurations.

A basic sampled validation is:

1. Generate a sequence of configurations.
2. Update the robot state for each configuration.
3. Check self-collision and environment collision.
4. Record the first invalid sample and the involved bodies.
5. Refine sampling near high curvature, small clearances, or suspected contact.

Sampling can miss collisions between samples. Use continuous collision checking or conservative adaptive subdivision when supported and required by the application.

## 6. Clearance

A path may be collision-free but pass too close to an obstacle. Define a required clearance margin based on model accuracy, calibration uncertainty, tool flexibility, and operational risk.

A clearance objective may be included in planning, but a clearance score is not a substitute for hard collision constraints.

## 7. Collision avoidance strategies

- Plan a different joint-space route around obstacles.
- Change the approach direction or intermediate waypoint.
- Adjust the product or robot placement when the work-cell design allows it.
- Re-plan after the environment changes.
- Use speed and separation monitoring or other safety-rated measures where required by the risk assessment.

A software collision planner is not a safety-rated protective system. It does not replace guarding, emergency stops, safety-rated sensors, risk assessment, or applicable standards.

## 8. Practical validation pseudocode

```python
def validate_path(configurations, scene):
    results = []

    for index, q in enumerate(configurations):
        scene.set_robot_state(q)
        report = scene.check_collisions()

        results.append({
            "index": index,
            "valid": not report.in_collision,
            "contacts": report.contacts,
        })

        if report.in_collision:
            return {
                "valid": False,
                "first_invalid_index": index,
                "results": results,
            }

    return {"valid": True, "results": results}
```

This is conceptual pseudocode. Actual APIs and collision-report fields depend on the planning framework.

## 9. OpenArmX painting workflow

1. Load the correct robot description and collision geometry.
2. Confirm all meshes use the intended units and transforms.
3. Add the product, hanger, fixtures, and relevant work-cell objects to the planning scene.
4. Define only the intentional contacts required by the process.
5. Validate the initial approach path.
6. Validate the Cartesian painting path and transitions.
7. Validate retreat and conveyor or station transitions.
8. Report the first collision, affected links/objects, and path location.
9. Re-plan or correct the scene; never treat a collision-disabled preview as a successful safety validation.

For a multi-robot cell, check robot-to-robot interference and shared-object motion as well as each robot's individual path.

## 10. Exercises

1. Explain why collision-free start and end configurations do not prove a collision-free path.
2. Give one example each of self-collision, environment collision, and intentional contact.
3. Why can incorrect mesh scale cause false collision results?
4. Why is disabling collision checking not a valid solution to a planning failure?
5. What additional checks are needed when two robots share one work cell?

## 11. Answer key

1. The robot may pass through an obstacle between the endpoints.
2. Examples: elbow link against forearm link; robot wrist against a fixture; a process tool intentionally touching the work surface under a defined process rule.
3. Geometry can become orders of magnitude too large or too small relative to the robot model.
4. It hides the condition instead of resolving it and can allow unsafe motion.
5. Check inter-robot collision, shared workspace occupancy, timing, moving objects, and coordinated stopping or sequencing policies.

## 12. Summary

Reliable collision validation depends on an accurate scene, appropriate collision geometry, explicit contact rules, and checks along the complete motion. Software planning is one layer of a broader machine-safety system.

## 13. Hands-on Python lab: axis-aligned collision detection

This AABB exercise teaches overlap testing. It is not a replacement for a robot collision library, continuous collision detection, or a safety-rated system.

```python
from dataclasses import dataclass

@dataclass
class Box:
    low: tuple
    high: tuple
    name: str

    def validate(self):
        if len(self.low) != 3 or len(self.high) != 3:
            raise ValueError("Bounds must have three coordinates")
        if any(a >= b for a, b in zip(self.low, self.high)):
            raise ValueError("Each low bound must be below high bound")

def intersects(a, b, clearance=0.0):
    a.validate()
    b.validate()
    if clearance < 0:
        raise ValueError("Clearance cannot be negative")
    for axis in range(3):
        if a.high[axis] + clearance < b.low[axis]:
            return False
        if b.high[axis] + clearance < a.low[axis]:
            return False
    return True

if __name__ == "__main__":
    link = Box((0, 0, 0), (0.2, 0.1, 0.1), "wrist_link")
    fixture = Box((0.19, 0, 0), (0.4, 0.2, 0.2), "fixture")
    product = Box((0.5, 0, 0), (0.8, 0.3, 0.3), "product")
    for obj in (fixture, product):
        print(link.name, "vs", obj.name, intersects(link, obj))
```

**Exercises**
1. Move the fixture 20 mm farther away. Does the collision result change?
2. Add a 10 mm clearance requirement.
3. Check a list of obstacles and return every intersecting object name.
4. Explain why AABBs may produce false positives for rotated meshes.
5. Explain why discrete path samples can miss a collision between samples.
6. Design a report containing the first colliding path index and object pair.

Use a real planning-scene collision checker for robot links and meshes in the later MoveIt lab.
