# From-Scratch Vision-Language-Action Robot Project

**Level:** advanced undergraduate / graduate  
**Baseline:** Python 3.10.x  
**Core:** NumPy; **optional:** OpenCV, PyTorch, ROS 2, MoveIt 2, Open3D  
**Execution policy:** simulation first; no direct model-to-motor path

## Project objective

Build a compact vision-language-action (VLA) model from random initialization. Given a camera observation, a bounded natural-language task instruction, and the measured robot state, the model proposes a short-horizon Cartesian action. A separate deterministic robotics layer validates the proposal using frame-aware geometry, workspace limits, IK, collision checking, and motion planning.

The model is a learned proposal generator, not a safety controller or motion planner. The reference implementation includes a JSONL dataset loader, episode-level splitter, tokenizer, student-built CNN/attention/fusion policy, training/evaluation helpers, typed inference adapter, and a fail-closed simulation validation gate. It does not include a production data recorder, a vendor-specific ROS 2/MoveIt adapter, or hardware execution.

## System architecture

`Camera + task text + measured robot state
  -> timestamp/frame validation
  -> OpenCV image preprocessing
  -> student-built visual encoder
  -> student-built tokenizer + language embedding
  -> robot-state encoder
  -> text self-attention + multimodal feature fusion
  -> single-step Cartesian action prediction head
  -> typed action proposal
  -> deterministic action contract
  -> FK/IK + collision checking + motion planning
  -> simulation execution and measured feedback`

### Inputs

- RGB image with explicit camera calibration and timestamp.
- Task instruction from a small, documented vocabulary initially (for example: "move TCP to the marked target").
- Measured joint positions and, where available, measured TCP pose.
- Robot model identifier, base frame, TCP frame, and unit convention.

### Output contract

The first version predicts a bounded Cartesian target, not raw motor commands:

- target position in metres, expressed in a named robot base frame (the reference model predicts a relative translation delta which the inference adapter composes with measured TCP position);
- target orientation as a normalized quaternion;
- optional short action chunk with a fixed horizon and explicit timestamps;
- task/phase label and calibrated evaluation score.

The initial implementation uses a single target pose plus an explicit stop/continue phase (0=stop, 1=continue). The predicted translation is a delta from the measured TCP position. Add multi-step action chunks only after single-step evaluation is reliable.

## Implementation milestones

### Milestone 1 — Dataset and coordinate conventions

1. Record image, instruction, joint state, TCP pose, target pose, robot model, calibration version, timestamp, episode ID, and stop/continue label.
2. Keep one robot ID, base/TCP frame pair, joint count, and calibration ID per manifest; create separate datasets when these change.
2. Store all poses with explicit parent/child frame names and SI units.
3. Split train/validation/test by complete episode and preferably by physical object/session. Never randomly split adjacent frames from one demonstration.
4. Exclude stale, malformed, uncalibrated, or safety-invalid demonstrations.
5. Keep a small, human-inspected golden evaluation set.

**Deliverable:** [dataset schema and training guide](vla_dataset_format.md), JSONL loader, calibration/frame checks, and episode-level split tests.

### Milestone 2 — Vision and language from scratch

- Use OpenCV for image decoding, resizing, color conversion, and drawing annotations.
- Implement a small CNN visual encoder in a custom PyTorch `nn.Module`.
- Implement a vocabulary/tokenizer and trainable token embeddings for the limited instruction grammar.
- Implement the Transformer attention/fusion block in student code; compare against PyTorch primitives only after the reference implementation passes tests.
- Do not load pretrained weights or call hosted inference APIs.

**Reference implementation:** `python_exercises/vla_model.py` implements a compact CNN, trainable token/position embeddings, explicit multi-head self-attention, residual Transformer blocks, multimodal fusion, and prediction heads from random initialization. `python_exercises/vla_tokenizer.py` provides the fitted vocabulary tokenizer.

**Deliverable:** visual feature tests, tokenizer tests, attention tests, and an overfit-one-batch experiment.

### Milestone 3 — Robot-state encoder and action head

- Encode normalized joint positions and current TCP pose.
- Fuse vision, language, and robot-state features.
- Predict a relative Cartesian translation delta and normalized target quaternion (or a 6D continuous rotation representation); enforce position and orientation step bounds in the deterministic validator.
- Train from random initialization using supervised demonstration targets.
- Report position error in millimetres, orientation geodesic error in degrees, and stop/continue phase accuracy.
- Compare against simple baselines: fixed target, image-centroid heuristic, and state-only MLP.

**Reference implementation:** `python_exercises/vla_training.py`, `python_exercises/train_vla.py`, and `python_exercises/vla_evaluate.py` provide training, validation checkpoint selection, and held-out Cartesian metrics.

**Deliverable:** reproducible training script, loss curves, held-out episode metrics, model card.

### Milestone 4 — Action contract and deterministic validation

Use `python_exercises/vla_inference_adapter.py` to compose a typed proposal from the measured TCP state and model prediction, then validate it with `python_exercises/vla_action_contract.py`. The adapter does not clamp predictions or certify safety. `python_exercises/vla_simulation_gate.py` demonstrates fail-closed sequencing of IK, endpoint validity, full-path planning, and full-path validation through injected interfaces.

Reject a proposal unless all of the following are true:

- schema, robot ID, frame IDs, timestamp, and units are valid;
- values are finite and orientation is valid;
- the target is inside a conservative configured workspace;
- the action is within the allowed translation/rotation step;
- the robot state and perception timestamps are fresh;
- the IK service returns a valid solution within joint limits;
- collision checking reports a valid state and the full path is collision-checked;
- motion planning returns a valid trajectory satisfying configured limits.

An IK solution is not a path certificate. A collision-free endpoint does not prove that the path is collision-free. Validate the complete planned trajectory and controller-side constraints.

**Deliverable:** unit tests for malformed, stale, out-of-workspace, oversized, and valid proposals; simulator integration tests.

### Milestone 5 — Closed-loop simulation

1. Execute only a small validated segment in simulation.
2. Read the measured state after each segment.
3. Compare predicted and measured outcomes.
4. Stop and replan on tracking error, stale feedback, unexpected collision state, or validator failure.
5. Log proposal, rejection reason, plan, executed command, and measured result.

**Deliverable:** deterministic simulation experiment and failure-injection report.

### Milestone 6 — Evaluation and generalization

Report at least:

- position MAE/RMSE (mm);
- orientation error (degrees);
- task success rate and confidence interval across seeds;
- invalid-proposal and validator-rejection rates;
- IK success rate and full-path planning success rate;
- collision-check failures;
- end-to-end latency (median and p95);
- performance by held-out object, lighting, camera pose, and instruction paraphrase.

Never report only training loss. Keep physical objects, episodes, and sessions disjoint where possible.

## Suggested repository layout

```text
projects/
  from_scratch_vla_robot_project.md
python_exercises/
  vla_action_contract.py
  test_vla_action_contract.py
  vla/
    dataset.py
    tokenizer.py
    vision_encoder.py
    multimodal_policy.py
    train.py
    evaluate.py
    ros2_validation_adapter.py
notebooks/
  from_scratch_vla_lab.ipynb
```

## Safety boundary

- Start with offline data and simulation.
- The VLA model must not publish directly to motor, joint-trajectory, or vendor-controller command interfaces.
- Keep the validator and motion planner outside the learned model.
- Enforce joint, velocity, acceleration, workspace, collision, watchdog, and emergency-stop constraints independently.
- Hardware tests require a separately reviewed integration, reduced speed/force, a cleared workcell, a trained operator, and the robot manufacturer's safety procedures.
- This educational project does not certify a robot cell or replace risk assessment.

## Completion criteria

The project is complete only when a student can reproduce training from random initialization, explain every tensor and coordinate frame, pass the action-contract tests, demonstrate full-path validation in simulation, and document held-out performance and failure cases.
