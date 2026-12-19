# Course: Coordinate-Frame Transformations for Robotics

## Learning objectives

By the end of this lesson, you should be able to:

- Explain World, Robot Base, and CAD/Product coordinate frames.
- Transform 3D positions and complete poses between frames.
- Build, compose, and invert homogeneous transformation matrices.
- Convert a CAD painting trajectory into the selected robot's base frame.
- Verify transformations with NumPy.

## 1. Why coordinate frames matter

A position such as X = 0.35 m, Y = 0.20 m, Z = 0.40 m is incomplete unless its coordinate frame is known. The same physical point can have different coordinates in the World, Robot Base, and CAD frames.

A coordinate transformation changes how a point or pose is described. It does not move the physical point.

## 2. The three coordinate frames

### World frame (W)

The World frame is the shared reference for the work cell. It describes robot locations, conveyors, fixtures, and the product.

### Robot Base frame (R)

The Robot Base frame is attached to a robot's base. Robot kinematics and motion planning commonly use this frame for target poses. Each robot has its own base frame.

### CAD/Product frame (C)

The CAD frame is attached to the product model. A painting trajectory generated from the CAD surface is naturally expressed relative to this frame.

**Important:** A CAD trajectory is not automatically a World-frame or Robot Base-frame trajectory. The appropriate transformation must be applied.

## 3. Transformation notation

We use the notation:

$$
{}^{A}T_{B}
$$

Read this as: "the transformation that converts coordinates expressed in frame B into coordinates expressed in frame A."

Examples:

- ${}^{W}T_C$: CAD coordinates to World coordinates.
- ${}^{W}T_R$: Robot Base coordinates to World coordinates.
- ${}^{R}T_W$: World coordinates to Robot Base coordinates.
- ${}^{R}T_C$: CAD coordinates to Robot Base coordinates.

The superscript is the destination frame; the subscript is the source frame.

## 4. Transforming a position

A position expressed in CAD coordinates is:

$$
{}^{C}p = \begin{bmatrix}
x_C \\
y_C \\
z_C
\end{bmatrix}
$$

To express the same point in World coordinates:

$$
{}^{W}p = {}^{W}R_C\,{}^{C}p + {}^{W}t_C
$$

Here, ${}^{W}R_C$ is the rotation of the CAD axes relative to World, and ${}^{W}t_C$ is the CAD origin's position in World coordinates.

### Example 1: CAD position to World position

Suppose the CAD frame is rotated 90 degrees around World Z and its origin is at (1.0, 0.0, 0.0) m.

$$
{}^{W}R_C =
\begin{bmatrix}
0&-1&0\\1&0&0\\0&0&1
\end{bmatrix},
\quad
{}^{W}t_C =
\begin{bmatrix}
1 \\
0 \\
0
\end{bmatrix}
$$

A CAD point is:

$$
{}^{C}p = \begin{bmatrix}
0.1 \\
0.2 \\
0.3
\end{bmatrix}
$$

Rotate, then translate:

$$
{}^{W}p =
\begin{bmatrix}
0 & -1 & 0 \\
1 & 0 & 0 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
0.1 \\
0.2 \\
0.3
\end{bmatrix}
+
\begin{bmatrix}
1 \\
0 \\
0
\end{bmatrix}
=
\begin{bmatrix}
0.8 \\
0.1 \\
0.3
\end{bmatrix}
$$

Therefore, the point is (0.8, 0.1, 0.3) m in World coordinates.

## 5. Homogeneous transformation matrices

Rotation and translation can be combined into one 4 × 4 matrix:

$$
{}^{A}T_B =
\begin{bmatrix}
{}^{A}R_B & {}^{A}t_B\\
0&0&0&1
\end{bmatrix}
$$

Represent a point using homogeneous coordinates:

$$
{}^{B}\tilde p = \begin{bmatrix}
x_B \\
y_B \\
z_B \\
1
\end{bmatrix}
$$

Then:

$$
{}^{A}\tilde p = {}^{A}T_B\,{}^{B}\tilde p
$$

This matrix applies rotation and translation together.

## 6. Transforming CAD coordinates into Robot Base coordinates

For a painting application, convert CAD coordinates to World coordinates, then World coordinates to the selected Robot Base frame:

$$
{}^{R}T_C = {}^{R}T_W\,{}^{W}T_C
$$

The World-to-Robot transformation is the inverse of Robot-to-World:

$$
{}^{R}T_W = ({}^{W}T_R)^{-1}
$$

Therefore, the key equation is:

$$
\boxed{{}^{R}T_C = ({}^{W}T_R)^{-1}\,{}^{W}T_C}
$$

For a CAD point:

$$
{}^{R}\tilde p = ({}^{W}T_R)^{-1}\,{}^{W}T_C\,{}^{C}\tilde p
$$

### Example 2: World position to Robot Base position

Suppose the World point from Example 1 is (0.8, 0.1, 0.3) m.

The robot base is at (0.5, 0.2, 0.1) m in World and is rotated 90 degrees around World Z.

$$
{}^{W}R_R =
\begin{bmatrix}
0 & -1 & 0 \\
1 & 0 & 0 \\
0 & 0 & 1
\end{bmatrix},
\quad
{}^{W}t_R = \begin{bmatrix}
0.5 \\
0.2 \\
0.1
\end{bmatrix}
$$

The inverse position transformation is:

$$
{}^{R}p = ({}^{W}R_R)^T({}^{W}p-{}^{W}t_R)
$$

$$
{}^{W}p-{}^{W}t_R = \begin{bmatrix}
0.3 \\
-0.1 \\
0.2
\end{bmatrix}
$$

$$
{}^{R}p =
\begin{bmatrix}
0 & 1 & 0 \\
-1 & 0 & 0 \\
0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
0.3 \\
-0.1 \\
0.2
\end{bmatrix}
=
\begin{bmatrix}
-0.1 \\
-0.3 \\
0.2
\end{bmatrix}
$$

The point in Robot Base coordinates is (-0.1, -0.3, 0.2) m.

## 7. Transforming a complete pose

A pose contains both position and orientation. Two TCPs can have the same XYZ position but point in different directions.

A homogeneous transform represents both:

$$
{}^{A}T_B =
\begin{bmatrix}
{}^{A}R_B & {}^{A}t_B \\
0 & 1
\end{bmatrix}
$$

If a TCP pose is defined relative to CAD, its pose in Robot Base coordinates is:

$$
{}^{R}T_{TCP} = {}^{R}T_C\,{}^{C}T_{TCP}
$$

The orientation is composed by multiplying rotation matrices:

$$
{}^{R}R_{TCP} = {}^{R}R_C\,{}^{C}R_{TCP}
$$

The position is:

$$
{}^{R}t_{TCP} = {}^{R}R_C\,{}^{C}t_{TCP}+{}^{R}t_C
$$

**Important:** Do not transform Roll, Pitch, and Yaw by simply adding or subtracting their values. Rotation order matters. Convert the orientation to a rotation matrix or quaternion, compose the rotations, and then convert to the required output representation. State the Euler convention explicitly (for example, fixed-axis XYZ or intrinsic XYZ); different conventions produce different results.

## 8. Inverse transformations

For:

$$
{}^{A}T_B = \begin{bmatrix}
R & t \\
0 & 1
\end{bmatrix}
$$

the inverse is:

$$
{}^{B}T_A = \begin{bmatrix}
R^T & -R^T t \\
0 & 1
\end{bmatrix}
$$

This uses $R^{-1}=R^T$, which holds for a valid rotation matrix.

Examples:

- CAD → World: ${}^{W}T_C$
- World → CAD: $({}^{W}T_C)^{-1}$
- Robot Base → World: ${}^{W}T_R$
- World → Robot Base: $({}^{W}T_R)^{-1}$

## 9. Practical Python example with NumPy

This example performs CAD → World → Robot Base conversion.

~~~python
import numpy as np

def make_transform(rotation, translation):
    """Build a 4x4 homogeneous transformation matrix."""
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = translation
    return T

Rz_90 = np.array([
    [0.0, -1.0, 0.0],
    [1.0,  0.0, 0.0],
    [0.0,  0.0, 1.0],
])

# CAD frame pose expressed in World.
T_W_C = make_transform(Rz_90, np.array([1.0, 0.0, 0.0]))

# Robot Base pose expressed in World.
T_W_R = make_transform(Rz_90, np.array([0.5, 0.2, 0.1]))

# A CAD point in homogeneous coordinates.
p_C = np.array([0.1, 0.2, 0.3, 1.0])

# Compose CAD -> Robot Base.
T_R_C = np.linalg.inv(T_W_R) @ T_W_C
p_R = T_R_C @ p_C

print("CAD point:", p_C[:3])
print("Robot Base point:", p_R[:3])

# Expected: [-0.1, -0.3, 0.2]
~~~

The @ operator performs matrix multiplication. The rightmost transformation is applied first.

## 10. One product and multiple robots

Imagine three robots working on the same product. The product has one pose in World, but each robot has a different base pose.

$$
{}^{R1}T_C = ({}^{W}T_{R1})^{-1}{}^{W}T_C
$$

$$
{}^{R2}T_C = ({}^{W}T_{R2})^{-1}{}^{W}T_C
$$

$$
{}^{R3}T_C = ({}^{W}T_{R3})^{-1}{}^{W}T_C
$$

The same CAD point will generally have different Robot Base coordinates for each robot:

$$
{}^{R1}p \ne {}^{R2}p \ne {}^{R3}p
$$

This is correct: the physical point is the same, but its coordinate description changes.

**Practical rule:** Keep the original CAD trajectory unchanged. Apply the appropriate CAD-to-selected-robot transformation when preparing the trajectory for each robot.

## 11. Common mistakes

1. **Mixing frames:** Never use a World-frame target as a Robot Base-frame target without conversion.
2. **Reversing multiplication order:** In general, $AB \ne BA$.
3. **Adding Euler angles:** Compose rotations as matrices or quaternions.
4. **Mixing units:** Use meters consistently; convert CAD millimeters to meters when necessary.
5. **Ignoring CAD placement:** The CAD model origin and orientation must be correctly related to World.
6. **Using the wrong robot base:** Each robot needs its own World-to-Base transform.
7. **Confusing points and poses:** A point has position; a pose also has orientation.
8. **Assuming conversion proves reachability:** A valid transformed pose can still be unreachable or in collision. IK and motion-planning validation are separate.

## 12. How transformations connect to IK and motion planning

A typical painting workflow is:

1. Generate the painting path in the CAD/Product frame.
2. Determine the product pose in World.
3. Determine the selected robot base pose in World.
4. Calculate the CAD-to-Robot Base transformation.
5. Transform every CAD painting pose into the selected Robot Base frame.
6. Use IK to calculate joint configurations for the transformed TCP poses.
7. Validate the path and plan the required robot movement.
8. Execute the resulting joint trajectory.

Coordinate transformation answers: "Where is this CAD-defined target relative to the robot base?"

IK answers: "What joint angles can place the TCP at this target pose?"

Motion planning answers: "How can the robot move to and through these targets while satisfying the applicable constraints?"

These are different tasks, and all three are needed for a reliable robot painting system.

## 13. Exercises

### Exercise 1: Translation only

A CAD frame origin is at (1.0, 2.0, 0.5) m in World, with no relative rotation. A CAD point is (0.2, 0.3, 0.1) m. Calculate its World coordinates.

### Exercise 2: Rotation and translation

A CAD frame is rotated 90 degrees around World Z and translated to (1.0, 0.0, 0.0) m. Transform CAD point (0.1, 0.2, 0.3) m into World.

### Exercise 3: World to Robot Base

A robot base is at (0.5, 0.2, 0.1) m in World and rotated 90 degrees around World Z. Transform World point (0.8, 0.1, 0.3) m into Robot Base coordinates.

### Exercise 4: Three robots

A product is stationary in World. Three robots have different base positions and orientations. Explain why the same CAD painting point has different Robot Base coordinates for each robot.

### Exercise 5: Complete pose

A CAD-defined TCP pose includes position and orientation. Explain why transforming only XYZ is insufficient and describe how to transform orientation correctly.

## 14. Summary

Remember these three relationships:

**CAD → World**

$$
{}^{W}T_C
$$

**World → Robot Base**

$$
{}^{R}T_W = ({}^{W}T_R)^{-1}
$$

**CAD → Robot Base**

$$
\boxed{{}^{R}T_C = ({}^{W}T_R)^{-1}\,{}^{W}T_C}
$$

These equations are the foundation of coordinate transformations in a multi-robot painting application.
