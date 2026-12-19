# Course 8: Robot Calibration, TCP, and Tool Frames

## Learning objectives

- Explain the difference between a robot base frame, flange frame, and TCP frame.
- Configure a tool transform correctly.
- Understand why calibration errors affect every planned target.
- Distinguish coordinate calibration from robot kinematic calibration.
- Validate a calibrated tool and work-cell frame.

## 1. Important frames on a robot

A typical manipulator has several relevant frames:

- World frame: shared work-cell reference.
- Robot base frame: fixed reference attached to the robot base.
- Joint/link frames: frames used by the robot kinematic model.
- Flange frame: mechanical mounting interface at the wrist.
- Tool frame or TCP frame: reference attached to the working tool.
- Product frame: reference attached to the workpiece.

The flange and TCP are not generally the same point or orientation.

## 2. Flange-to-TCP transform

The tool transform describes the TCP relative to the flange:

$$
{}^{F}T_{TCP}
$$

If forward kinematics provides the flange pose in the robot base frame, then:

$$
{}^{R}T_{TCP} = {}^{R}T_F\,{}^{F}T_{TCP}
$$

If the TCP transform is wrong, the robot may report the flange at the expected pose while the actual tool tip is displaced or misoriented.

## 3. Why TCP accuracy matters in painting

The spray gun's effective TCP should represent the intended process reference point. Its orientation must also be defined consistently.

A TCP error can cause:
- Incorrect stand-off distance.
- Incorrect spray direction or angle.
- Position errors that vary with wrist orientation.
- Mismatch between simulation and physical execution.

Document the TCP origin, axis directions, units, and calibration method.

## 4. Calibration types

### Tool calibration

Estimates the transform from the flange to the TCP.

### Work-object calibration

Estimates the product or fixture frame relative to the robot or World frame.

### Robot kinematic calibration

Estimates corrections to link dimensions, joint offsets, or other kinematic parameters.

### Sensor calibration

Establishes relationships among camera, sensor, robot, and work-cell frames.

These calibrations solve different problems. A correct camera-to-World transform does not automatically calibrate the robot's joint geometry.

## 5. Tool calibration concept

A common pivot-style TCP calibration uses several different robot orientations while keeping the physical tool tip fixed at one reference point. The unknown TCP offset is estimated from the repeated observations.

The exact method depends on the robot and calibration system. Use enough diverse orientations to make the estimate well-conditioned, and avoid configurations that provide insufficient geometric information.

## 6. Error propagation

A small angular error can produce a significant TCP position error when the tool is long.

For a small angular error $\delta\theta$ and tool length $L$, the approximate lateral displacement is:

$$
\delta p \approx L\,\delta\theta
$$

where the angle is in radians and the approximation applies for small angles.

This is why tool orientation and flange-to-TCP calibration matter even when the translational offset seems small.

## 7. Calibration validation

After calibration:

1. Confirm frame names and transform direction.
2. Check units and axis conventions.
3. Move to several test orientations.
4. Compare predicted TCP positions with measured reference positions.
5. Check repeatability across different robot configurations.
6. Record residual errors and acceptance tolerances.
7. Revalidate after changing the tool, mounting, robot base, or work-cell layout.

Do not hide calibration residuals by silently modifying painting coordinates.

## 8. Practical transform composition

Suppose the flange pose in Robot Base is known, and the tool transform is calibrated:

```python
import numpy as np

def compose_flange_to_tcp(T_R_F, T_F_TCP):
    T_R_TCP = T_R_F @ T_F_TCP
    return T_R_TCP

# Replace these matrices with calibrated, measured transforms.
T_R_F = np.eye(4)
T_F_TCP = np.eye(4)

T_R_TCP = compose_flange_to_tcp(T_R_F, T_F_TCP)
print(T_R_TCP)
```

The identity matrices are placeholders, not a real tool calibration.

## 9. OpenArmX painting workflow

1. Identify the physical flange and selected TCP link in the robot model.
2. Measure or calibrate the actual painting tool.
3. Ensure the same flange-to-TCP transform is used consistently in the robot description, planning configuration, and controller.
4. Confirm the product frame and robot base frame relationship.
5. Validate several known poses in simulation and on hardware under an approved commissioning procedure.
6. Regenerate or revalidate paths if the tool or frame definition changes.

## 10. Exercises

1. Explain the difference between the flange frame and TCP frame.
2. If a 200 mm tool has a small orientation error of 1 degree, estimate the lateral error using the small-angle approximation.
3. Why is camera calibration different from TCP calibration?
4. What should be rechecked after replacing a spray gun?
5. Why should frame direction and units be documented?

## 11. Answer key

1. The flange is the mechanical mounting interface; the TCP is the selected process reference attached to the tool.
2. $0.2 \times (\pi/180) \approx 0.00349$ m, or about 3.5 mm.
3. Camera calibration estimates sensor-frame relationships; TCP calibration estimates the tool transform relative to the flange.
4. Tool mass properties if relevant, TCP translation and orientation, collision geometry, process reference, and controller/planning consistency.
5. Incorrect direction or units can produce systematic pose errors throughout the workflow.

## 12. Summary

A robot can only execute a meaningful tool path when its base, flange, TCP, and work-object frames are defined and validated consistently.

## 13. Hands-on Python lab: pivot TCP calibration by least squares

When the tool tip remains fixed while the flange changes orientation, each measurement satisfies:

$$
R_i t + p_i = c
$$

Here, t is the TCP offset expressed in the flange frame and c is the fixed pivot point in the measurement frame.

```python
import numpy as np

def estimate_tcp(rotations, translations):
    if len(rotations) != len(translations) or len(rotations) < 3:
        raise ValueError("Need at least three paired poses")
    A_parts, b_parts = [], []
    for R, p in zip(rotations, translations):
        R, p = np.asarray(R, float), np.asarray(p, float)
        if R.shape != (3, 3) or p.shape != (3,):
            raise ValueError("Expected 3x3 R and 3D p")
        A_parts.append(np.hstack((R, -np.eye(3))))
        b_parts.append(-p)
    A, b = np.vstack(A_parts), np.concatenate(b_parts)
    x, _, rank, _ = np.linalg.lstsq(A, b, rcond=None)
    if rank < 6:
        raise ValueError("Pose set is degenerate; collect diverse orientations")
    tcp, pivot = x[:3], x[3:]
    errors = np.array([
        np.linalg.norm(R @ tcp + p - pivot)
        for R, p in zip(rotations, translations)
    ])
    return tcp, pivot, errors

if __name__ == "__main__":
    rng = np.random.default_rng(12)
    true_tcp = np.array([0.02, -0.01, 0.15])
    pivot = np.array([0.4, 0.2, 0.5])
    rotations, translations = [], []
    for _ in range(25):
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        angle = rng.uniform(-np.pi, np.pi)
        K = np.array([[0, -axis[2], axis[1]],
                      [axis[2], 0, -axis[0]],
                      [-axis[1], axis[0], 0]])
        R = np.eye(3) + np.sin(angle)*K + (1-np.cos(angle))*(K @ K)
        rotations.append(R)
        translations.append(pivot - R @ true_tcp)
    estimate, estimated_pivot, residuals = estimate_tcp(rotations, translations)
    print("Estimated TCP:", estimate)
    print("Known TCP:", true_tcp)
    print("RMS residual (m):", np.sqrt(np.mean(residuals**2)))
```

**Exercises**
1. Add 0.5 mm Gaussian noise to the measured translations.
2. Compare estimated TCP error and RMS residual.
3. Use nearly identical orientations and observe the rank/conditioning.
4. Explain why diverse orientations improve calibration.
5. Construct the 4x4 flange-to-TCP transform and verify its direction.

This is a classroom model. Real tool calibration requires uncertainty analysis, measurement validation, convention checks, and approved commissioning. Never deploy a classroom estimate directly to a production robot.
