# Integrated AI Robotics Projects — Five Capstones

Each capstone combines multiple courses into a complete engineering system. Every team must deliver an architecture diagram, reproducible code, unit/integration tests, replay and simulation evidence, quantitative results, a risk register, and a commissioning checklist.

## Project 1 — AI Pick-and-Place Robot

**Goal:** Detect an object, estimate its 6D pose, transform it into the robot base frame, plan a collision-checked grasp, and verify placement.

**Pipeline:** RGB-D capture → detection/segmentation → 6D pose → TF2 transform → grasp candidates → IK → MoveIt 2 → independent preflight → guarded execution → verification.

**Suggested stack:** ROS 2, MoveIt 2, OpenCV/Open3D, calibrated RGB-D camera, robot model, collision scene.

**Evaluation:** Translation/orientation pose error; grasp success; placement error; planning success; cycle time; stale-data rejection.

**Milestones:** requirements and acceptance criteria; deterministic offline baseline; AI component behind typed interface; simulation integration; fault-injection and latency tests; final demonstration and engineering report.

**Safety boundary:** Start with recorded data and simulation. Require calibration, workspace bounds, collision checks, guarded execution, and approved commissioning.

## Project 2 — AI Industrial Painting Robot

**Goal:** Classify product surfaces, estimate geometry, generate process-aware Cartesian paths, and certify reachability and execution constraints.

**Pipeline:** CAD/scan alignment → surface segmentation/normals → region classification → spray direction/offset → Cartesian sampling → continuous IK → reachability/collision → process timing → simulation/inspection.

**Suggested stack:** Open3D, calibrated RGB-D or CAD, robot kinematics, MoveIt 2, process model, trajectory validator.

**Evaluation:** Coverage; standoff/orientation error; unreachable points; clearance; path smoothness; overlap; cycle time.

**Milestones:** requirements and acceptance criteria; deterministic offline baseline; AI component behind typed interface; simulation integration; fault-injection and latency tests; final demonstration and engineering report.

**Safety boundary:** AI may classify or propose paths but cannot bypass AT2/AT4/ATX-style validation, collision checks, or safety.

## Project 3 — Learning-Based Robot Control

**Goal:** Train a policy for bounded manipulation in simulation, compare it with a classical baseline, and evaluate generalization.

**Pipeline:** MDP definition → simulator/reward → baseline → PPO/SAC or cloning → held-out seeds → randomized dynamics/sensing → policy export → shadow evaluation.

**Suggested stack:** PyTorch, Gymnasium, Stable-Baselines3 or equivalent, MuJoCo/Isaac Sim/Gazebo, evaluation harness.

**Evaluation:** Success rate; return; constraint violations; robustness; inference latency; sim-to-real gap; recovery.

**Milestones:** requirements and acceptance criteria; deterministic offline baseline; AI component behind typed interface; simulation integration; fault-injection and latency tests; final demonstration and engineering report.

**Safety boundary:** No direct hardware exploration. Enforce action and collision constraints outside the learned policy.

## Project 4 — Natural-Language Robot Assistant

**Goal:** Translate natural-language requests into typed robot tasks, ground targets in perception, and invoke approved deterministic skills.

**Pipeline:** User request → LLM structured parse → schema/policy validation → vision grounding → task graph → skill preconditions → motion planning → safety gate → confirmation → execution/report.

**Suggested stack:** LLM or local model, optional VLM, ROS 2 actions, task schema, behavior tree/state machine, audit log.

**Evaluation:** Schema validity; target grounding accuracy; completion; unsafe-request rejection; tool-call correctness; traceability.

**Milestones:** requirements and acceptance criteria; deterministic offline baseline; AI component behind typed interface; simulation integration; fault-injection and latency tests; final demonstration and engineering report.

**Safety boundary:** Never execute generated code or raw motor commands. Use allowlisted skills, strict schemas, confirmations, and separate safety control.

## Project 5 — Autonomous Smart Factory

**Goal:** Integrate mobile robots, manipulators, perception, task allocation, digital twins, and monitoring in a simulated factory.

**Pipeline:** Order intake → task decomposition → fleet allocation → mobile navigation → resource reservation → vision inspection → manipulation/process → quality result → twin update → recovery.

**Suggested stack:** ROS 2, Nav2, MoveIt 2, simulation, fleet scheduler, camera/LiDAR, telemetry, dashboard.

**Evaluation:** Throughput; task completion; utilization; deadlocks; collision events; schedule delay; model residual; recovery time.

**Milestones:** requirements and acceptance criteria; deterministic offline baseline; AI component behind typed interface; simulation integration; fault-injection and latency tests; final demonstration and engineering report.

**Safety boundary:** Validate shared maps/frames, synchronization, resource locks, communication-loss behavior, emergency stops, and safe recovery.

