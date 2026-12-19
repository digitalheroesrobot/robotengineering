# robotengineering
This is basic course of a robot engineering.


## 1. IK (Inverse Kinematics)
Inverse Kinematics (IK) calculates the joint angles required to move a robot's TCP (Tool Center Point) to a desired position and orientation.

For example, suppose you want the robot's TCP to reach:
- X = 0.35 m
- Y = 0.65 m
- Z = 0.40 m
- Roll = -71.85°
- Pitch = -23.82°
- Yaw = 0°
The IK solver calculates the required angles for all seven robot joints.

<img width="1658" height="1681" alt="image" src="https://github.com/user-attachments/assets/64604d62-157e-49a6-bc86-37e6f577255f" />

Think of IK as answering this question:

How should the robot bend and rotate its joints to reach the target position?

## 2. Motion Planning
Motion Planning determines how the robot should move from its current position to its target position.

Unlike IK, which calculates the joint configuration for a target point, Motion Planning calculates a path between two configurations.

For example:
- Starting point: Current TCP position.
- Destination: Painting start position.
- Obstacles: Product, surrounding structures, and other objects.
- Constraints: Joint limits and collision avoidance.
