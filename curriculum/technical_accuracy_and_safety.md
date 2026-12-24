# Technical Accuracy, Evidence, and Safety Policy

## 1. Evidence before claims

Every technical claim should be one of the following:

- **Mathematical result:** follows from stated assumptions and a valid derivation.
- **Documented behavior:** supported by the cited API, specification, or manufacturer documentation for the named version.
- **Measured result:** obtained from a reproducible experiment with hardware/software conditions and methodology reported.
- **Simulation result:** observed in a named simulator and model configuration; not automatically transferable to hardware.
- **Engineering recommendation:** a reasoned design choice whose tradeoffs and assumptions are stated.
- **Open question:** not yet verified; explicitly labeled as such.

Do not turn a proposed design into an implemented feature, a test into a certification, or a single benchmark into a general performance guarantee.

## 2. Mathematical and numerical correctness

- Define symbols, dimensions, coordinate frames, units, and conventions.
- Check matrix dimensions and transform direction.
- Distinguish active rotations from passive coordinate changes.
- State Euler angle order and quaternion component order.
- Explain singular and ill-conditioned cases.
- Use tolerances appropriate to scale and numerical precision.
- Prefer stable numerical methods (for example, QR or SVD where appropriate) over explicit matrix inversion when solving linear least-squares problems.
- Validate finite values, shapes, limits, and residuals at system boundaries.

## 3. Robotics concepts that must remain distinct

- **Forward kinematics:** maps joint configuration to end-effector pose under a robot model.
- **Inverse kinematics:** finds joint configurations consistent with a target pose; solutions may be absent, multiple, or numerically difficult.
- **Path:** geometric sequence/curve without an assigned time law.
- **Trajectory:** time-parameterized motion, commonly including position, velocity, and acceleration.
- **Motion planning:** searches for a feasible motion under the modeled constraints; the result depends on the planner, scene, model, and validation resolution.
- **Execution:** controller-mediated physical or simulated realization with feedback and possible tracking error.
- **Collision checking:** evaluates the geometry and collision rules actually represented; omitted geometry and discretization can invalidate broad claims.
- **Calibration:** estimates relationships or parameters from observations; residuals and uncertainty should be reported.

An individually reachable set of waypoints does not prove a continuous feasible path. A collision-free set of samples does not automatically prove a continuous collision-free swept volume. A successful plan does not prove that a robot executed it.

## 4. Performance and GPU claims

Any performance comparison should disclose:
- CPU and GPU models, software and driver versions;
- input sizes, batch sizes, data types, and precision;
- warm-up and synchronization method;
- whether host/device transfers and validation are included;
- number of trials and summary statistic;
- numerical deviation from a reference implementation.

Report kernel-only timing separately from end-to-end timing. Explain the CPU/GPU crossover and do not claim a speedup without measurement. Faster numerical output must still meet the task's error tolerance.

## 5. AI and learned components

AI systems may propose classifications, detections, poses, plans, or actions. Course material must explain data provenance, training/validation/test separation, evaluation metrics, uncertainty, distribution shift, failure modes, and model/version tracking where relevant.

Learned outputs must pass explicit schema, bounds, geometry, kinematic, collision, and application-level validation before they can influence a robot task. Do not present a language model, vision model, or learned policy as a safety-rated controller.

## 6. Industrial and hardware safety boundary

Educational code and simulation examples are not safety certification. Hardware operation requires, as applicable:
- the robot manufacturer's instructions and approved controller interfaces;
- a task-specific risk assessment and appropriate safeguarding;
- validated tool, payload, workpiece, fixture, and workspace models;
- configured speed, force, and workspace limits;
- independent emergency-stop and protective functions;
- verified controller behavior, interlocks, and recovery procedures;
- qualified personnel and site authorization.

Never instruct learners to bypass safety interlocks or assume a software preflight replaces safety-rated functions. Painting systems add process hazards, including spray equipment, compressed air, chemicals, ventilation, and fire/exposure controls; those topics require site-specific procedures and applicable regulations.

## 7. References and standards

Cite primary sources for version-sensitive or safety-critical material: official ROS 2 / MoveIt documentation, simulator and library documentation, robot-manufacturer manuals, and applicable standards in their current editions. Identify the exact edition/version when a requirement is discussed. Do not invent clause numbers, standard requirements, API behavior, or manufacturer capabilities.

This repository is educational material. It does not itself establish compliance with ISO, IEC, OSHA, or any other regulatory or certification framework.
