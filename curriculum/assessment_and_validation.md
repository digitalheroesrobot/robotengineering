# Assessment, Laboratory, and Validation Framework

## Assessment philosophy

Assessment should reward correct reasoning, reproducible implementation, and engineering judgment—not merely a successful screenshot or a script that runs once. Students should show what was measured, under which assumptions, and what the evidence does not establish.

## Recommended assessment components

Instructors may adapt the weighting to the course level. The following is an example rubric, not a mandatory accreditation standard:

| Component | Example weight | Evidence |
|---|---:|---|
| Mathematical reasoning and derivation | 20% | Correct notation, assumptions, units, derivation |
| Programming and implementation | 20% | Readable code, interfaces, error handling |
| Verification and testing | 20% | Unit tests, residuals, invariants, boundary cases |
| Engineering analysis | 15% | Constraints, failure diagnosis, limitations |
| Laboratory report and reproducibility | 10% | Environment, commands, versions, data provenance |
| Design project / technical defense | 15% | Architecture, acceptance criteria, evidence, tradeoffs |

Weights should be published before assessment. Do not grade students on access to expensive hardware or proprietary software unless that access is an explicit course requirement and is provided equitably.

## Laboratory submission checklist

A strong laboratory submission includes:

1. Problem statement and measurable objective.
2. Assumptions, coordinate frames, units, and conventions.
3. Derivation or algorithm description.
4. Source code and dependency list.
5. Reproduction commands and data provenance.
6. Tests for nominal, boundary, and invalid inputs.
7. Numerical evidence such as residuals, error distributions, timing methodology, or constraint margins.
8. Visualizations that are labeled and do not replace quantitative validation.
9. Failure cases and explanation of observed behavior.
10. Limitations and a statement of what has not been verified.

## Verification layers

Use the following layers as appropriate to the problem:

- **Analytical checks:** identities, invariants, dimensional consistency, known solutions.
- **Unit tests:** isolated function behavior and input validation.
- **Property tests:** transform round trips, rotation orthogonality, FK/IK residuals, monotonicity, bounded outputs.
- **Integration tests:** interactions among modules, message schemas, transforms, and planning interfaces.
- **Simulation tests:** model and scenario behavior under declared simulation assumptions.
- **Hardware validation:** only through an approved procedure, with the manufacturer's requirements, risk assessment, and site safety process.

Passing one layer does not imply passing the next. In particular, unit tests do not validate a full work cell, and simulation does not prove physical performance.

## Suggested technical metrics

| Area | Useful measurements |
|---|---|
| Kinematics | Position/orientation residual, joint-limit margin, branch continuity |
| Numerical methods | Residual norm, condition number, convergence rate, failure rate |
| Planning | Success rate over stated trials, path length, clearance, planning time |
| Trajectory | Velocity/acceleration/jerk bounds, timing error, interpolation residual |
| Perception | Calibration residual, pose error, precision/recall, uncertainty |
| Sensor fusion | Innovation/residual statistics, timestamp skew, covariance consistency |
| GPU acceleration | End-to-end latency, kernel latency, transfer cost, throughput, numerical deviation |
| Industrial painting | Coverage, stand-off/orientation error, process speed, overlap, coating-quality measurements |
| AI systems | Held-out performance, calibration, out-of-distribution behavior, latency, constraint rejection |

Metrics require a defined dataset, units, test conditions, sample count, and calculation method. Do not compare results measured under different conditions without explaining the difference.

## Oral examination prompts

Students should be able to defend:
- Why a transform is multiplied in a particular order.
- Why an IK solution is or is not continuous with its predecessor.
- Why a planner's success result is not an execution result.
- What a collision checker actually models and what it omits.
- Why an acceleration benchmark includes or excludes transfer and synchronization.
- Which assumptions make a sensor-fusion equation valid.
- How an AI output is independently checked before it can influence a robot task.

## Instructor guidance

Use the reference answers as a teaching aid, not as the only valid implementation. Accept mathematically equivalent methods when assumptions and conventions are stated. Require students to distinguish a proven property, an empirical observation, a simulator result, and an unverified hypothesis.
