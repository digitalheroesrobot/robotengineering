# AI and Robotics Engineering — Courses 23–47

This track adds modern AI to classical robotics without replacing coordinate transforms, kinematics, motion planning, collision checking, controller limits, or independent safety functions. Each course includes learning outcomes, concepts, a practical lab, evaluation expectations, and an engineering boundary.

**2026 update:** For current robot-learning, embodied-AI, VLA, world-model, sim-to-real, and generative-action topics, continue with the [2026 Robotics, AI, and Embodied AI lecture series](robotics_ai_2026.md) and its [Python/Jupyter laboratory](../notebooks/robotics_ai_2026_lab.ipynb). The new series supplements these Courses 23–47; it does not replace them.

## Course 23 — Python for AI Engineering

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Data pipelines for sensor arrays, preprocessing, train/validation/test splits, metrics, reproducibility, and leakage prevention.

**Practical lab:** Build a deterministic sensor-feature pipeline and standardize using training-set statistics only.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Do not leak validation/test statistics into training.

## Course 24 — Machine Learning Fundamentals for Robotics

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Supervised and unsupervised learning, regression, classification, clustering, baselines, cross-validation, confusion matrices, precision, recall, and distribution shift.

**Practical lab:** Classify synthetic robot operating states and compare a learned classifier with a transparent threshold baseline.

**Suggested tools:** `numpy, scikit-learn`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Treat false negatives according to engineering risk; ML scores are not safety guarantees.

## Course 25 — Deep Learning with PyTorch

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Tensor shapes, autograd, MLPs, CNNs, losses, optimizers, regularization, batching, checkpoints, inference, and GPU profiling.

**Practical lab:** Train an MLP to regress planar-arm TCP coordinates and compare against analytical forward kinematics.

**Suggested tools:** `numpy, torch`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Keep analytical FK as ground truth; record seeds, versions, units, and data splits.

## Course 26 — Reinforcement Learning for Robot Control

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** MDPs, state/action spaces, rewards, returns, Q-learning, exploration, policy gradients, PPO, SAC, replay buffers, and reward design.

**Practical lab:** Implement tabular Q-learning for a discretized 1D reaching task and evaluate held-out starts.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Train in simulation only; enforce constraints independently of the policy.

## Course 27 — Imitation Learning and Learning from Demonstration

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Demonstration capture, behavioral cloning, temporal alignment, DAgger, covariate shift, dataset coverage, and uncertainty.

**Practical lab:** Fit a nearest-neighbor policy to 2D reaching demonstrations and test distribution shifts.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Demonstrations need synchronized timestamps and frame IDs; never replay without validation.

## Course 28 — Computer Vision with OpenCV

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Image arrays, color spaces, filtering, thresholding, contours, morphology, calibration, distortion, pixel coordinates, and camera rays.

**Practical lab:** Detect colored regions in a synthetic image and explain the calibrated pixel-to-ray mapping.

**Suggested tools:** `numpy, opencv-python`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** A pixel is not a 3D robot coordinate; calibrate intrinsics and extrinsics.

## Course 29 — Deep Learning for Object Detection and Segmentation

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Bounding boxes, confidence, IoU, NMS, semantic/instance segmentation, annotations, augmentation, mAP, and uncertainty.

**Practical lab:** Implement IoU and non-maximum suppression, then define rejection rules for ambiguous detections.

**Suggested tools:** `numpy; optional ultralytics`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Confidence is not metric accuracy; validate geometry and workspace bounds.

## Course 30 — 3D Computer Vision and RGB-D Geometry

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Pinhole projection, depth units, invalid pixels, point clouds, voxel filtering, normals, segmentation, occlusion, and depth noise.

**Practical lab:** Back-project a depth image with camera intrinsics and transform points into the robot-base frame.

**Suggested tools:** `numpy, open3d`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Check depth units, optical-frame convention, validity, and data age.

## Course 31 — 6D Object Pose Estimation and Registration

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** SE(3), correspondences, RANSAC, ICP, residuals, symmetry, pose ambiguity, covariance, and independent validation.

**Practical lab:** Recover a rigid transform from 3D correspondences using SVD and reject degenerate samples.

**Suggested tools:** `numpy, open3d`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Low residual alone does not resolve symmetry or incorrect frame direction.

## Course 32 — Visual Servoing for Robot Manipulation

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Image interaction matrices, feature error, camera models, gain selection, eye-in-hand/eye-to-hand, latency, and singularities.

**Practical lab:** Implement a bounded image-based visual-servo step and study noise, gain, and delay.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Use small simulated steps and retain joint, speed, workspace, and collision limits.

## Course 33 — Large Language Models for Robotics

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** LLM interfaces, structured JSON, tool calling, retrieval, grounding, hallucinations, schema validation, timeouts, and audit logs.

**Practical lab:** Convert instructions into a strict allowlisted task schema and reject malformed or unknown actions.

**Suggested tools:** `Python standard library`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Never execute free-form model output as code, shell commands, or motor commands.

## Course 34 — Vision-Language Models for Robotics

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Image-text embeddings, cross-modal alignment, VQA, grounding, open-vocabulary detection, prompt sensitivity, and spatial limits.

**Practical lab:** Rank mock image/text embeddings, then require a separate geometric detector for calibrated 3D coordinates.

**Suggested tools:** `numpy; optional transformers`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Semantic similarity is not a calibrated pose estimate.

## Course 35 — Vision-Language-Action Models

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** VLA architecture, observation/action tokens, action chunks, embodiment, demonstrations, closed-loop replanning, latency, and shift.

**Practical lab:** Build a bounded action-chunk interface validating shape, units, timestamps, and limits.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Treat every model action as an untrusted proposal requiring independent validation.

## Course 36 — AI-Based Task Planning and Hierarchical Robotics

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Task decomposition, behavior trees, finite-state machines, dependency graphs, preconditions/effects, recovery, and task-motion planning.

**Practical lab:** Represent pick-and-place as a DAG, topologically sort it, and reject cycles or unmet preconditions.

**Suggested tools:** `Python standard library`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** LLMs cannot bypass state-machine guards; every action needs timeout and postcondition.

## Course 37 — Multimodal Robotics and Sensor Synchronization

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Camera/depth/force/joint streams, acquisition timestamps, clock offsets, interpolation, synchronization, missing data, and uncertainty.

**Practical lab:** Synchronize mock camera and joint streams; reject stale or skewed samples.

**Suggested tools:** `Python standard library, numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Arrival time is not acquisition time; preserve frame IDs and uncertainty.

## Course 38 — SLAM and Autonomous Navigation

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Occupancy grids, odometry, scan matching, landmarks, loop closure, EKF-SLAM, graph optimization, localization, A*, and Dijkstra.

**Practical lab:** Implement grid A* and reconstruct a collision-free cell path with map-resolution discussion.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Inflate obstacles for robot footprint and continuously validate the path.

## Course 39 — Sensor Fusion and State Estimation

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Bayesian estimation, Kalman filter, EKF, process/measurement noise, covariance, innovation, outlier rejection, and divergence.

**Practical lab:** Implement a 1D Kalman filter and compare estimates and covariance with noisy measurements.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Wrong frames, timestamps, or sensor models cannot be fixed by filtering.

## Course 40 — AI-Based Motion Planning and Trajectory Optimization

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Sampling planners, trajectory costs, CHOMP/STOMP concepts, learned heuristics, optimization constraints, clearance, and time parameterization.

**Practical lab:** Compare a potential-field proposal with grid A*, identify local minima, and validate obstacles independently.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Learned and optimized paths are proposals until checked against the real robot model and scene.

## Course 41 — Multi-Robot Systems and Task Allocation

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Task allocation, assignment, shared frames, time windows, deadlock, communication, fleet state, and mutual exclusion.

**Practical lab:** Allocate tasks with a cost matrix and detect conflicting shared-resource reservations.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Assignment is not a collision-free schedule; include timing and communication failures.

## Course 42 — Digital Twins and Virtual Commissioning

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Model fidelity, calibration, parameter identification, synchronization, telemetry, residuals, replay, and software/hardware-in-loop.

**Practical lab:** Compare predicted and measured signals and trigger model-mismatch warnings.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Simulation success is not proof of hardware safety; monitor calibration and synchronization.

## Course 43 — ROS 2 for AI Robotics

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Nodes, topics, services, actions, QoS, TF2, timestamps, lifecycle, callback groups, executors, rosbag, and diagnostics.

**Practical lab:** Design a ROS 2 graph for perception, pose estimation, task planning, MoveIt 2, and independent safety.

**Suggested tools:** `ROS 2 environment`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Keep asynchronous AI isolated from deterministic control; validate freshness, frame IDs, and action results.

## Course 44 — GPU Computing and Inference Optimization for Robotics

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** CUDA, batching, transfers, TensorRT, ONNX, quantization, warm-up, latency/throughput, profiling, and CPU fallback.

**Practical lab:** Benchmark batched inference and report p50/p95 latency and throughput.

**Suggested tools:** `numpy; optional torch, onnxruntime, tensorrt`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Measure end-to-end latency on target hardware and preserve numerical validation.

## Course 45 — Edge AI Deployment for Robotics

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Jetson concepts, model export, ONNX, TensorRT, quantization, thermal/power limits, watchdogs, service management, and offline mode.

**Practical lab:** Specify a mock inference service with health, timeout, model version, and bounded response schema.

**Suggested tools:** `Python standard library; optional onnxruntime`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Plan for thermal throttling, dropped frames, power/network loss, and startup failure.

## Course 46 — Sim-to-Real Transfer and Domain Randomization

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Reality gap, domain randomization, system identification, camera/light/material variation, dynamics, actuator delay, and staged deployment.

**Practical lab:** Randomize simulated physical parameters and evaluate held-out ranges.

**Suggested tools:** `numpy`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** Randomization is not proof of transfer; use progressive validation and approved commissioning.

## Course 47 — Robot Safety, Assurance, and AI Reliability

**Learning outcomes:** Explain the core methods; design a reproducible pipeline with explicit units, frames, and timestamps; implement and test a small algorithm; evaluate it against a deterministic baseline; document failure modes.

**Core topics:** Risk assessment, independent interlocks, workspace/speed limits, collision monitoring, uncertainty, OOD detection, watchdogs, fault injection, and logs.

**Practical lab:** Implement a deterministic gate rejecting stale, malformed, out-of-range, or E-stop-blocked proposals.

**Suggested tools:** `Python standard library`.

**Assessment:** 20% theory, 25% implementation, 25% automated tests, 20% quantitative evaluation, 10% engineering report.

**Reliability boundary:** AI must never be the sole safety layer; certified hardware safety functions remain mandatory.

## Common engineering workflow

1. Define inputs, outputs, units, coordinate frames, timestamps, operating envelope, and failure cases.
2. Build a transparent deterministic baseline before adding a learned model.
3. Split data by scene, run, object, or time to avoid leakage.
4. Record seeds, model versions, configuration, and hardware.
5. Report task-level success, failure modes, and latency distributions—not only average accuracy.
6. Expose AI through typed interfaces and keep it separate from deterministic robot control.
7. Replay recorded data, test in simulation, inject faults, and document acceptance criteria.

The optional advanced toolchain includes PyTorch, OpenCV, Open3D, ROS 2, MoveIt 2, Nav2, ONNX Runtime, TensorRT, Gymnasium, and a robot simulator. The lightweight reference labs require only NumPy.
