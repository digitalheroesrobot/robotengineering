# Course 5: Coordinate-Frame Transformations for Robotics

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


## 14. Practice tests: position and complete pose

Try to solve each problem before checking the answer key in the next section. Use meters and right-handed coordinate frames throughout.

### Test 1: Translation only

The CAD frame origin is at (1.0, 2.0, 0.5) m in World and the CAD axes are parallel to the World axes. A point is:

$$
{}^{C}p =
\begin{bmatrix}
0.2 \\
0.3 \\
0.1
\end{bmatrix}
$$

Calculate its World coordinates.

### Test 2: Rotation and translation

The CAD frame is rotated +90 degrees about World Z and its origin is at (1.0, 0.0, 0.0) m in World. Transform this CAD point into World:

$$
{}^{C}p =
\begin{bmatrix}
0.1 \\
0.2 \\
0.3
\end{bmatrix}
$$

Show the rotation and translation separately.

### Test 3: World position to Robot Base position

The robot base origin is at (0.5, 0.2, 0.1) m in World. The robot base is rotated +90 degrees about World Z. A target point in World is (0.8, 0.1, 0.3) m. Calculate the target point in Robot Base coordinates.

### Test 4: Compose two transformations

A CAD frame is located in World with a +90-degree rotation about Z and translation (1.0, 0.0, 0.0) m. A robot base has the same +90-degree rotation about Z and translation (0.5, 0.2, 0.1) m in World.

Calculate the CAD-to-Robot transform, ${}^{R}T_C$, and use it to transform the CAD point (0.1, 0.2, 0.3) m into Robot Base coordinates.

### Test 5: Transform a complete pose

A TCP pose is defined in CAD coordinates by:

$$
{}^{C}T_{TCP} =
\begin{bmatrix}
1 & 0 & 0 & 0.1 \\
0 & 0 & -1 & 0.2 \\
0 & 1 & 0 & 0.3 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

The CAD frame in World has a +90-degree rotation about Z and translation (1.0, 0.0, 0.0) m. Calculate the TCP pose in World. Give both its position and rotation matrix.

### Test 6: Complete pose in a robot base frame

Use the CAD and robot base placements from Test 4, and the TCP pose from Test 5. Calculate the TCP pose in Robot Base coordinates. Explain why the TCP orientation in Robot Base coordinates is not obtained by adding Euler angles.

### Test 7: Diagnose the mistake

A developer converts a CAD point to World coordinates correctly, but then sends that World coordinate directly to an IK solver whose planning frame is the robot base. What is wrong, and how should it be fixed?

### Test 8: Multiple robots

The same product is observed by three robots. Explain why one CAD point produces three different Robot Base coordinates, and state which transformation must be used for each robot.

## 15. Answer key and worked solutions

### Answer 1: Translation only

There is no rotation, so add the CAD origin translation:

$$
{}^{W}p = {}^{C}p + {}^{W}t_C
=
\begin{bmatrix}
0.2 \\
0.3 \\
0.1
\end{bmatrix}
+
\begin{bmatrix}
1.0 \\
2.0 \\
0.5
\end{bmatrix}
=
\begin{bmatrix}
1.2 \\
2.3 \\
0.6
\end{bmatrix}
$$

**Answer:** (1.2, 2.3, 0.6) m in World.

### Answer 2: Rotation and translation

For a +90-degree rotation about Z:

$$
{}^{W}R_C =
\begin{bmatrix}
0 & -1 & 0 \\
1 & 0 & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

Rotate the point:

$$
{}^{W}R_C\,{}^{C}p =
\begin{bmatrix}
-0.2 \\
0.1 \\
0.3
\end{bmatrix}
$$

Then add the CAD origin translation:

$$
{}^{W}p =
\begin{bmatrix}
-0.2 \\
0.1 \\
0.3
\end{bmatrix}
+
\begin{bmatrix}
1.0 \\
0.0 \\
0.0
\end{bmatrix}
=
\begin{bmatrix}
0.8 \\
0.1 \\
0.3
\end{bmatrix}
$$

**Answer:** (0.8, 0.1, 0.3) m in World.

### Answer 3: World to Robot Base

Subtract the robot base origin, then rotate by the inverse base rotation:

$$
{}^{W}p - {}^{W}t_R =
\begin{bmatrix}
0.3 \\
-0.1 \\
0.2
\end{bmatrix}
$$

$$
{}^{R}R_W = ({}^{W}R_R)^T =
\begin{bmatrix}
0 & 1 & 0 \\
-1 & 0 & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

$$
{}^{R}p =
{}^{R}R_W({}^{W}p-{}^{W}t_R)
=
\begin{bmatrix}
-0.1 \\
-0.3 \\
0.2
\end{bmatrix}
$$

**Answer:** (-0.1, -0.3, 0.2) m in Robot Base.

### Answer 4: Compose two transformations

The CAD-to-Robot transform is:

$$
{}^{R}T_C = ({}^{W}T_R)^{-1}{}^{W}T_C
$$

Both frames have the same orientation in World, so the relative rotation is identity:

$$
{}^{R}R_C = I
$$

The relative translation is:

$$
{}^{R}t_C =
({}^{W}R_R)^T
({}^{W}t_C-{}^{W}t_R)
=
\begin{bmatrix}
-0.2 \\
-0.5 \\
-0.1
\end{bmatrix}
$$

Therefore:

$$
{}^{R}T_C =
\begin{bmatrix}
1 & 0 & 0 & -0.2 \\
0 & 1 & 0 & -0.5 \\
0 & 0 & 1 & -0.1 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

Transforming the point:

$$
{}^{R}p =
\begin{bmatrix}
0.1 \\
0.2 \\
0.3
\end{bmatrix}
+
\begin{bmatrix}
-0.2 \\
-0.5 \\
-0.1
\end{bmatrix}
=
\begin{bmatrix}
-0.1 \\
-0.3 \\
0.2
\end{bmatrix}
$$

**Answer:** The transform is the matrix above, and the point is (-0.1, -0.3, 0.2) m in Robot Base.

### Answer 5: Transform a complete pose

The TCP position in World is:

$$
{}^{W}t_{TCP} =
{}^{W}R_C\,{}^{C}t_{TCP}+{}^{W}t_C
=
\begin{bmatrix}
0.8 \\
0.1 \\
0.3
\end{bmatrix}
$$

The TCP orientation in World is the product of the CAD-to-World rotation and the TCP orientation in CAD:

$$
{}^{W}R_{TCP} =
{}^{W}R_C\,{}^{C}R_{TCP}
=
\begin{bmatrix}
0 & 0 & 1 \\
1 & 0 & 0 \\
0 & 1 & 0
\end{bmatrix}
$$

Thus the complete pose is:

$$
{}^{W}T_{TCP} =
\begin{bmatrix}
0 & 0 & 1 & 0.8 \\
1 & 0 & 0 & 0.1 \\
0 & 1 & 0 & 0.3 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

**Answer:** Position (0.8, 0.1, 0.3) m and the rotation matrix shown above.

### Answer 6: Complete pose in Robot Base

From Test 4, the relative rotation is identity and the relative translation is (-0.2, -0.5, -0.1) m.

The TCP position in Robot Base is:

$$
{}^{R}t_{TCP} =
{}^{R}R_C\,{}^{C}t_{TCP}+{}^{R}t_C
=
\begin{bmatrix}
-0.1 \\
-0.3 \\
0.2
\end{bmatrix}
$$

The orientation is:

$
{}^{R}R_{TCP}
=
{}^{R}R_C \cdot {}^{C}R_{TCP}
=
\begin{bmatrix}
1 & 0 & 0 \\
0 & 0 & -1 \\
0 & 1 & 0
\end{bmatrix}
$

Therefore:

$$
{}^{R}T_{TCP} =
\begin{bmatrix}
1 & 0 & 0 & -0.1 \\
0 & 0 & -1 & -0.3 \\
0 & 1 & 0 & 0.2 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

**Answer:** Position (-0.1, -0.3, 0.2) m and the rotation matrix shown above. Euler angles cannot generally be added because 3D rotations are non-commutative and depend on the chosen axis/order convention. Compose matrices or quaternions instead.

### Answer 7: Diagnose the mistake

The developer mixed coordinate frames. The IK solver expects a target expressed in the robot's planning frame, but received a World-frame position.

**Fix:** Apply the inverse Robot-to-World transform to the World point (or transform the complete World pose) before passing the target to IK. Confirm the IK solver's configured planning frame and TCP link.

### Answer 8: Multiple robots

Each robot has a different base pose in World. Therefore, each needs its own CAD-to-base transform:

$$
{}^{R1}T_C=({}^{W}T_{R1})^{-1}{}^{W}T_C
$$

$$
{}^{R2}T_C=({}^{W}T_{R2})^{-1}{}^{W}T_C
$$

$$
{}^{R3}T_C=({}^{W}T_{R3})^{-1}{}^{W}T_C
$$

**Answer:** The physical CAD point is identical, but its coordinates differ because each robot base is located and oriented differently. Never reuse Robot 1's base transform for Robot 2 or Robot 3.

## 16. Final self-check

Before considering a transformation correct, verify all of the following:

- The source and destination frames are clearly identified.
- The transform multiplication order is correct: the rightmost transform acts first.
- Translation units are consistent, preferably meters.
- The rotation matrix is orthonormal and has determinant +1.
- The transformed point or pose is expressed in the frame expected by the next component.
- For a complete pose, both position and orientation have been transformed.
- The numerical result is checked with an independent calculation or a small test script.


## 17. Summary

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


## 18. Orientation representations: RPY and quaternions

A robot pose contains position and orientation. Position is commonly represented by \(x,y,z\) in meters. Orientation describes how the TCP coordinate axes are rotated and can be represented by a rotation matrix, Roll-Pitch-Yaw (RPY) angles, or a quaternion.

RPY and quaternion values describe the same physical orientation in different mathematical forms.

### 18.1 Roll, Pitch, and Yaw

- **Roll (\(\phi\)):** rotation around the X axis.
- **Pitch (\(\theta\)):** rotation around the Y axis.
- **Yaw (\(\psi\)):** rotation around the Z axis.

RPY is intuitive for people and convenient for entering or displaying robot poses. However, an RPY triple is incomplete unless its rotation convention is stated. Different rotation orders can produce different orientations from the same three numbers.

### 18.2 Rotation convention used in this course

Use a right-handed coordinate system and **fixed-axis XYZ (extrinsic XYZ), equivalent to intrinsic ZYX**:

1. Apply roll \(\phi\) about the fixed X axis.
2. Apply pitch \(\theta\) about the fixed Y axis.
3. Apply yaw \(\psi\) about the fixed Z axis.

The combined rotation matrix is:

$$
R = R_z(\psi)R_y(\theta)R_x(\phi)
$$

$$
R_x(\phi)=
\begin{bmatrix}
1&0&0\\
0&\cos\phi&-\sin\phi\\
0&\sin\phi&\cos\phi
\end{bmatrix}
$$

$$
R_y(\theta)=
\begin{bmatrix}
\cos\theta&0&\sin\theta\\
0&1&0\\
-\sin\theta&0&\cos\theta
\end{bmatrix}
$$

$$
R_z(\psi)=
\begin{bmatrix}
\cos\psi&-\sin\psi&0\\
\sin\psi&\cos\psi&0\\
0&0&1
\end{bmatrix}
$$

Rotation multiplication is not commutative: in general, \(R_zR_yR_x \ne R_xR_yR_z\). Do not assume an RPY convention from the labels alone. Check the robot API or library documentation.

The Python functions in this lesson accept **radians**. Convert degrees using the Python functions **math.radians()** and **math.degrees()**.

### 18.3 What is a quaternion?

A unit quaternion represents orientation using four numbers:

$$
q=(x,y,z,w)
$$

Here, \(x,y,z\) are vector components and \(w\) is the scalar component. A valid unit quaternion satisfies:

$$
x^2+y^2+z^2+w^2=1
$$

A quaternion represents rotation, not position. A complete pose still needs a position vector.

Quaternions avoid the Euler-angle gimbal-lock singularity in the representation and support smooth orientation interpolation using SLERP.

**Component order matters:** this lesson and ROS messages use **(x, y, z, w)**. Some references and libraries use **(w, x, y, z)**. Always check the required order. Also, \(q\) and \(-q\) represent the same physical rotation, so equivalent results may have opposite signs.

### 18.4 RPY to quaternion

Define the half-angle terms:

$$
c_r=\cos(\phi/2),\ s_r=\sin(\phi/2)
$$
$$
c_p=\cos(\theta/2),\ s_p=\sin(\theta/2)
$$
$$
c_y=\cos(\psi/2),\ s_y=\sin(\psi/2)
$$

For the convention in Section 18.2, the quaternion in (x, y, z, w) order is:

$$
x=s_rc_pc_y-c_rs_ps_y
$$
$$
y=c_rs_pc_y+s_rc_ps_y
$$
$$
z=c_rc_ps_y-s_rs_pc_y
$$
$$
w=c_rc_pc_y+s_rs_ps_y
$$

Normalize the result to protect against small floating-point errors.

### 18.5 Quaternion to RPY

For a normalized quaternion (x, y, z, w), recover RPY:

$$
\phi=\operatorname{atan2}(2(wx+yz),1-2(x^2+y^2))
$$

$$
\theta=\arcsin(\operatorname{clamp}(2(wy-zx),-1,1))
$$

$$
\psi=\operatorname{atan2}(2(wz+xy),1-2(y^2+z^2))
$$

The clamp protects the inverse-sine calculation from small floating-point errors.

At pitch \(+90^\circ\) or \(-90^\circ\), Euler-angle extraction reaches a gimbal-lock singularity: roll and yaw are no longer independently identifiable. A conversion library may return one valid representative, so the recovered roll and yaw may differ from the original values even though the orientation is equivalent.

### 18.6 Python practice

The standalone example is **python_exercises/course_03_rpy_quaternion.py**. Run:

~~~bash
python python_exercises/course_03_rpy_quaternion.py
~~~

It demonstrates degree/radian conversion, RPY-to-quaternion conversion, quaternion normalization, and quaternion-to-RPY conversion. The example input is roll = 30°, pitch = -20°, yaw = 90°. The output quaternion is printed in (x, y, z, w) order.

Run its unit tests from the repository root:

~~~bash
python -m unittest discover -s python_exercises -p 'test_course_03_rpy_quaternion.py' -v
~~~

### 18.7 Why convert before composing orientations?

Suppose a product frame is rotated relative to World, and the TCP is rotated relative to the product. Compose the orientations:

$$
{}^{W}R_{TCP} = {}^{W}R_C\,{}^{C}R_{TCP}
$$

Do **not** add the two RPY triples. Instead, convert each orientation to a rotation matrix or quaternion, compose using the correct multiplication order, and convert to the representation required by the next component. Verify quaternion multiplication conventions against the corresponding matrix product.

### 18.8 RPY versus quaternion

| Task | Useful representation | Reason |
|---|---|---|
| Human-readable pose entry | RPY | Three intuitive angles |
| Displaying a robot pose | RPY or quaternion | Depends on the interface |
| ROS orientation messages | Quaternion (x,y,z,w) | Standard ROS message representation |
| Composing rotations | Rotation matrix or quaternion | Correct 3D rotation composition |
| Smooth orientation interpolation | Quaternion SLERP | Avoids Euler interpolation artifacts |
| Motion near pitch ±90° | Quaternion or matrix | Avoids RPY singularity in the representation |

RPY is useful for understanding and communicating orientation. Quaternions are generally preferable for computation, interpolation, and exchanging orientations between robotics components.

### 18.9 Student exercises

1. Convert RPY = (0°, 0°, 90°) to a quaternion. Explain why its Z and W components are nonzero.
2. Convert (30°, -20°, 90°) to a quaternion and back. Confirm the recovered orientation.
3. Normalize quaternion (0.2, 0.3, 0.1, 0.9). Explain why normalization matters.
4. Explain why (x,y,z,w) and (w,x,y,z) must not be confused.
5. Explain why adding two RPY triples is not a valid general method for composing orientations.
6. Set pitch to 90°. Observe the Euler-angle singularity and explain why roll and yaw are not independently recoverable.
7. Repeat the conversion with a robotics library. Verify its axis sequence, angle units, and quaternion order.

### 18.10 Validation rules for robotics software

Before using an orientation in IK or motion planning:

- Confirm the coordinate frame in which the orientation is expressed.
- Confirm the RPY axis sequence and intrinsic/extrinsic convention.
- Confirm whether angles are degrees or radians.
- Confirm quaternion component order.
- Check that quaternion components are finite and that its norm is valid.
- Remember that a valid orientation does not prove that the TCP pose is reachable or collision-free.

For the OpenArmX painting workflow, preserve the existing frame-transform sequence. RPY-to-quaternion conversion changes the orientation representation, not the coordinate frame.


## 19. Worked orientation examples

All examples below use the fixed-axis XYZ convention from Section 18.2 and quaternion order (x, y, z, w). Angles are shown in degrees for readability; convert them to radians before using the Python functions.

### Example 1: No rotation

Input RPY: (0°, 0°, 0°).

The orientation is unchanged, so:

$$q=(0,0,0,1)$$

This is the identity quaternion. It is the quaternion equivalent of the identity rotation matrix.

### Example 2: Roll only

Input RPY: (90°, 0°, 0°).

$$q=(\sin45^\circ,0,0,\cos45^\circ)$$

$$q\approx(0.707107,0,0,0.707107)$$

Only the quaternion X component and scalar component are nonzero because the rotation is about X.

### Example 3: Pitch only

Input RPY: (0°, 90°, 0°).

$$q\approx(0,0.707107,0,0.707107)$$

Only the quaternion Y component and scalar component are nonzero.

### Example 4: Yaw only

Input RPY: (0°, 0°, 90°).

$$q\approx(0,0,0.707107,0.707107)$$

Only the quaternion Z component and scalar component are nonzero.

### Example 5: Negative yaw

Input RPY: (0°, 0°, -90°).

$$q\approx(0,0,-0.707107,0.707107)$$

The negative Z component indicates rotation in the opposite direction around the Z axis.

### Example 6: Combined orientation

Input RPY: (30°, -20°, 90°).

The three rotations are combined according to the declared convention. Do not calculate three independent single-axis quaternions and add their components. Use the conversion equations or a correctly ordered quaternion product.

Run the script to print the numerical quaternion and convert it back to RPY.

### Example 7: Full-turn equivalence

A yaw of 360° is physically the same orientation as 0°. Their quaternions may differ by sign depending on the angle representation:

$$q(0^\circ)=(0,0,0,1)$$
$$q(360^\circ)=(0,0,0,-1)$$

These quaternions represent the same rotation because (q) and (-q) are equivalent.

### Example 8: Normalize a measured quaternion

Suppose a sensor or calculation gives:

$$q=(0.2,0.3,0.1,0.9)$$

Its norm is:

$$\|q\|=\sqrt{0.2^2+0.3^2+0.1^2+0.9^2}$$

Divide every component by this norm to obtain a unit quaternion. The Python exercise prints the normalized result. A zero quaternion cannot be normalized and must be rejected.

### Example 9: Convert degrees to radians

For a 90° yaw:

$$90^\circ=90\frac{\pi}{180}=\frac{\pi}{2}\text{ radians}$$

Python:

~~~python
import math
yaw_deg = 90.0
yaw_rad = math.radians(yaw_deg)
print(yaw_rad)  # 1.5707963267948966
~~~

Passing 90 directly to a function that expects radians is a serious unit error.

### Example 10: Compare orientations with quaternion dot product

For normalized quaternions (q_1) and (q_2), the absolute dot product is:

$$d=|q_1\cdot q_2|$$

If (d=1), they represent the same orientation (within numerical precision). The absolute value is important because (q) and (-q) represent the same rotation.

### Example 11: Why RPY addition fails

Consider two separate rotations: first rotate about X, then rotate about Y. In general:

$$R_y(\beta)R_x(\alpha)\ne R_x(\alpha)R_y(\beta)$$

The order changes the resulting orientation. Adding the angle triples discards this order information. Compose rotation matrices or quaternions instead.

### Example 12: Transforming a product orientation into a robot frame

Suppose a product orientation is known in World and the robot base orientation is also known in World. The product orientation relative to the robot base is:

$$
{}^{R}R_C=({}^{W}R_R)^T{}^{W}R_C
$$

The equivalent operation with quaternions is the inverse robot-base orientation composed with the product orientation, using a multiplication convention consistent with the matrix equation. Convert the result to RPY only if a human-readable display or an API requires it.

### Example 13: RPY display versus quaternion computation

A user interface may display:

- Roll = 30°
- Pitch = -20°
- Yaw = 90°

A ROS pose message may carry the same orientation as:

- orientation.x
- orientation.y
- orientation.z
- orientation.w

These are two representations of one orientation. The message's frame ID and timestamp still matter; converting the four numbers does not transform the orientation into another coordinate frame.

### Example 14: Painting tool orientation

A painting TCP must maintain a defined orientation relative to the product surface. If the product moves or rotates, the target TCP orientation must be transformed with the product frame. Reusing the same numeric RPY values in a different frame may point the spray tool in the wrong physical direction.

The correct sequence is: identify the source frame, compose the frame rotations, then convert to the representation expected by the planning interface.

### Example 15: Pitch near the singularity

Try pitch values 89°, 89.9°, 90°, and 90.1° while holding roll and yaw fixed. Observe that Euler-angle extraction becomes sensitive near ±90°. The quaternion remains a valid orientation representation, although the RPY values recovered at the singularity are not unique.

### Example 16: Quaternion sign equivalence

Given a normalized quaternion:

$$q=(x,y,z,w)$$

the quaternion:

$$-q=(-x,-y,-z,-w)$$

represents the same physical rotation. When comparing quaternions, use the absolute dot product or compare the represented rotation matrices, not a component-by-component equality test.

## 20. Expanded Python example catalogue

Run the interactive catalogue:

~~~bash
python python_exercises/course_03_rpy_quaternion.py
~~~

The program now prints examples for identity orientation, pure roll, pure pitch, positive yaw, negative yaw, a combined orientation, a full 360° turn, normalization of a non-unit quaternion, round-trip conversion, and orientation equivalence. It also demonstrates why RPY values must not be naively added.

Run all tests:

~~~bash
python -m unittest discover -s python_exercises -p 'test_course_03_rpy_quaternion.py' -v
~~~

### Additional student assignments

1. Change the pure roll example from +90° to -45°. Predict which quaternion component changes sign.
2. Change pure pitch to +30° and -30°. Compare the resulting quaternions.
3. Enter yaw = 180° and yaw = -180°. Explain why both describe the same orientation.
4. Compare the quaternions for yaw = 0° and yaw = 360° using the absolute dot product.
5. Generate 1,000 random RPY triples away from the pitch singularity. Convert each to a quaternion and back; measure the maximum orientation error.
6. Generate random unit quaternions, convert them to RPY and back, and compare orientation equivalence rather than raw quaternion components.
7. Compose two rotations in both orders. Show that reversing the order generally changes the result.
8. Transform a product orientation from World into Robot Base coordinates using the robot-base inverse rotation.
9. Add CSV input so the program reads RPY degrees from each row and writes quaternion components.
10. Add input validation for missing columns, non-finite values, and ambiguous units.

**Engineering reminder:** These are mathematical orientation exercises. A correct conversion does not prove that a robot pose is reachable, collision-free, calibrated, or safe to execute.
