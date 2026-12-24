# 2026 Robotics, Artificial Intelligence, and Embodied AI

**Edition:** 2026 curriculum update  
**Level:** upper-undergraduate / graduate foundation  
**Baseline:** Python 3.10.x; NumPy core laboratory  
**Prerequisites:** the repository's Robotics Fundamentals series, basic calculus, linear algebra, probability, and Python

This course extends the existing [AI and Robotics Courses 23–47](ai_robotics_courses_23_47.md). It does not renumber or replace them. The focus is the 2026 research and engineering connection between classical robotics, modern machine learning, robot learning, foundation models, and embodied AI.

## 1. What changed in the 2026 teaching landscape?

A review of publicly available 2026 university course outlines and current technical documentation shows a recurring progression:

1. Mathematical and probabilistic foundations for learning and decision-making.
2. Deep learning and perception over images, video, point clouds, and robot states.
3. Robot state estimation, localization, mapping, and uncertainty.
4. Imitation learning, reinforcement learning, model-predictive control, and learned dynamics.
5. Simulation, large-scale data collection, policy evaluation, and sim-to-real transfer.
6. Multimodal foundation models, vision-language models, vision-language-action (VLA) policies, and embodied AI.
7. World models, generative action policies, reward models, and human-in-the-loop improvement.
8. Safety, reliability, latency, and real-world evaluation.

This synthesis is based on the 2026 course outlines from Cornell, ETH Zurich, KTH, MIT, USC, Princeton, and Johns Hopkins, and on current PyTorch, Hugging Face LeRobot, and NVIDIA Isaac Lab documentation. It is an independently written teaching outline, not a reproduction of those courses.

## From-scratch implementation requirement

This 2026 overview is complemented by the practical [From-Scratch AI and Robotics Engineering course](from_scratch_ai_robotics_engineering.md). OpenCV, PyTorch, NumPy, Open3D, SciPy, ROS 2, and CUDA are permitted engineering tools. Students must implement the central algorithms and model architectures, train models from random initialization, and evaluate them on held-out data. Pretrained checkpoints and opaque end-to-end pipelines are not the core teaching method. See the companion course for 24 modules, code patterns, tests, and projects.

## 2. Learning outcomes

After completing this track, a student should be able to:

- Explain supervised, unsupervised, self-supervised, and reinforcement learning.
- Train and evaluate a small neural model with correct data splits and reproducible metrics.
- Explain embeddings, attention, Transformers, multimodal representations, and generative models.
- Connect camera geometry and 3D perception to robot coordinate frames and uncertainty.
- Formulate robot learning as imitation learning, an MDP, or a model-based decision problem.
- Explain the relationship between MPC, learned dynamics, policy learning, and feedback control.
- Describe VLA policies, action chunks, embodiment, foundation models, and world models.
- Design simulation experiments and measure sim-to-real generalization.
- Validate AI-generated plans and actions through independent deterministic robotics constraints.
- Report accuracy, calibration, task success, latency, robustness, and failure cases.

## 3. Eighteen-lecture syllabus

### Lecture 1 — AI for robotics: the complete autonomy loop

A robot autonomy loop connects sensing, state estimation, perception, task reasoning, planning, control, action, and feedback. AI may contribute to perception or decisions, but a robot also needs calibrated sensors, a physical model, a real-time execution layer, and independent safety functions.

**Exercise:** Draw the autonomy loop for a robot that identifies a product, estimates its pose, plans a painting path, and monitors execution. Mark which outputs are measurements, estimates, proposals, and commands.

### Lecture 2 — Probability, statistics, and uncertainty

Review random variables, distributions, conditional probability, Bayes' rule, expectation, covariance, Gaussian models, likelihood, and maximum-likelihood estimation. Robot measurements are uncertain; an estimated pose should not be represented as an exact fact.

For a Gaussian estimate, covariance describes uncertainty and correlations:
\[
x\sim\mathcal N(\mu,\Sigma).
\]
For a measurement model, Bayes' rule updates belief:
\[
p(x\mid z)\propto p(z\mid x)p(x).
\]

**Exercise:** Combine a prior and a noisy scalar measurement. Explain how measurement variance changes the update.

### Lecture 3 — Machine learning fundamentals and evaluation

Cover supervised regression/classification, unsupervised clustering, self-supervised representation learning, training/validation/test sets, cross-validation, regularization, data leakage, class imbalance, and distribution shift.

Metrics must match the task: MAE/RMSE for regression, precision/recall/F1 and confusion matrices for classification, IoU/mAP for detection, and task success for robot behavior. Report confidence intervals or variation across seeds when practical.

**Lab:** Train a simple classifier on synthetic robot-state features and compare it with a transparent threshold baseline.

### Lecture 4 — Neural networks and gradient-based learning

A neural network composes parameterized functions. Training minimizes a loss with gradients from backpropagation and an optimizer such as SGD or Adam. Teach activation functions, initialization, batch size, learning rate, overfitting, weight decay, dropout, normalization, and learning curves.

**Lab:** Fit a small multilayer perceptron to a synthetic nonlinear function. Compare training and held-out error; inspect failure under out-of-range inputs.

### Lecture 5 — Deep learning frameworks and GPU engineering

Introduce tensor shape/dtype/device, autograd, modules, datasets, data loaders, checkpoints, mixed precision, batching, profiling, and reproducibility. GPU acceleration is workload-dependent: transfer overhead, memory, kernel launch, and batch size matter.

**Lab:** Use the PyTorch beginner tutorials to train a small model, then profile CPU and GPU paths. Record end-to-end latency rather than timing only the model kernel.

### Lecture 6 — Computer vision and visual representation learning

Cover image formation, color spaces, convolution, feature hierarchies, CNNs, data augmentation, classification, object detection, segmentation, tracking, and vision Transformers. Explain that image-space confidence is not metric 3D accuracy.

**Lab:** Detect a target region in a controlled image dataset; report precision/recall and pixel localization error. Discuss illumination, occlusion, blur, and domain shift.

### Lecture 7 — Multimodal learning and Transformers

Introduce tokenization, embeddings, positional information, self-attention, multi-head attention, encoder/decoder patterns, sequence modeling, and contrastive image-text representations. Multimodal models align different modalities but do not automatically provide calibrated geometry.

Scaled dot-product attention:
\[
\operatorname{Attention}(Q,K,V)=
\operatorname{softmax}\left(\frac{QK^T}{\sqrt{d_k}}\right)V.
\]

**Lab:** Implement a small attention calculation and inspect how changing keys or masks changes the output.

### Lecture 8 — 3D perception, geometry, and neural scene representations

Connect pinhole camera models, depth, point clouds, normals, segmentation, registration, 6D pose, occupancy, voxels, signed-distance fields, and neural representations. Explain NeRF-like and Gaussian-splatting-like scene representations as rendering/scene modeling tools, not automatic collision certificates.

**Lab:** Back-project depth to a point cloud, transform it to the robot frame, and quantify registration residuals.

### Lecture 9 — Probabilistic state estimation, localization, and SLAM

Teach Bayesian filtering, Kalman filter, extended Kalman filter, particle filters, sensor fusion, visual odometry, localization, mapping, loop closure, and SLAM. A filter's output depends on its process/measurement model, calibration, timestamp alignment, and noise assumptions.

**Lab:** Implement a one-dimensional Kalman filter; vary process and measurement noise and compare estimation error.

### Lecture 10 — Robot learning from demonstration

Behavior cloning learns a mapping from observations to actions. Demonstration coverage, action representation, temporal alignment, covariate shift, and recovery matter. DAgger-style data aggregation and human corrections can improve behavior, but require safe data collection and clear task boundaries.

**Lab:** Fit a simple behavior-cloning policy to synthetic reaching demonstrations. Evaluate on held-out starts and deliberate distribution shifts.

### Lecture 11 — Reinforcement learning for robotics

Formulate a Markov decision process: states, actions, transition dynamics, rewards, discount factor, policy, and return. Cover value functions, Q-learning, policy gradients, actor-critic, PPO, SAC, exploration, replay, reward shaping, and sample efficiency.

A policy maximizes expected return; it does not inherently guarantee constraint satisfaction. Train in simulation and evaluate against fixed baselines and held-out conditions.

**Lab:** Implement tabular Q-learning for a small reaching task; compare random and learned policies across multiple seeds.

### Lecture 12 — Model-based learning, MPC, and learned dynamics

Model-based approaches learn or use transition dynamics and plan over a finite horizon. Model predictive control repeatedly optimizes a horizon, executes a limited portion, observes again, and replans. Learned models can be wrong outside their training distribution.

**Lab:** Compare a simple analytical model with a learned one-step predictor. Report prediction error and closed-loop failure cases.

### Lecture 13 — Simulation, domain randomization, and sim-to-real

Simulation supports scalable data generation and repeatable evaluation. Domain randomization varies physical and visual parameters; system identification estimates real parameters; domain adaptation reduces distribution gaps. Sim-to-real is an empirical transfer question, not a guaranteed consequence of randomization.

Measure the gap in dynamics, friction, latency, camera calibration, lighting, object variation, and actuator response. Keep a held-out evaluation set.

**Lab:** Randomize a simple dynamics parameter and test a policy or controller over a fixed evaluation distribution.

### Lecture 14 — Generative models for robot action

Introduce autoencoders, GANs, diffusion models, score-based generation, and flow matching at a conceptual level. In robot learning, generative models can represent multimodal action distributions and generate action sequences or chunks. Discuss sampling cost, conditioning, temporal consistency, and action feasibility.

**Lab:** Implement a tiny one-dimensional noise schedule and denoising calculation. This is a mathematical exercise, not a deployable robot policy.

### Lecture 15 — Vision-language-action models and robot foundation models

A VLA system combines visual observations, language/task context, and action outputs. Foundation models may transfer semantic and visual knowledge across tasks or embodiments; robot data and action representations remain essential. Study action tokenization, continuous action heads, action chunks, embodiment, cross-robot data, fine-tuning, and closed-loop replanning.

Examples to study include OpenVLA and the π₀ family. Their reported capabilities are research results under specific datasets, robot embodiments, and evaluation protocols—not universal guarantees.

**Lab:** Design a typed action-chunk interface. Validate dimensions, units, timestamps, joint limits, speed limits, and command freshness before accepting a model proposal.

### Lecture 16 — Embodied AI, world models, and long-horizon reasoning

Embodied AI studies agents that perceive and act through physical or simulated bodies. World models learn predictive representations of how environments evolve under actions. They can support prediction, planning, and policy learning, but prediction errors compound over long horizons.

Study latent dynamics, video/action prediction, hierarchical policies, task decomposition, memory, and replanning. Distinguish a language model's symbolic plan from a verified motion plan.

**Lab:** Compare predicted and observed states in a simple simulated system; quantify multi-step prediction drift.

### Lecture 17 — Reward models, human feedback, and multi-robot learning

Study learned reward/success classifiers, preference comparisons, human-in-the-loop correction, offline datasets, multi-task learning, multi-agent coordination, task allocation, and communication. Reward models can be exploited or miscalibrated; human feedback needs clear annotation protocols.

**Lab:** Build a simple trajectory ranking dataset and test whether a learned score agrees with held-out human-style preferences. Discuss ambiguity and disagreement.

### Lecture 18 — Safety, robustness, assurance, and deployment

Evaluate distribution shift, uncertainty, calibration, out-of-distribution detection, adversarial sensitivity, failure recovery, latency, throughput, logging, traceability, and model versioning. A model's confidence is not a safety-rated signal.

Use a layered architecture:
1. AI proposes semantic interpretations, targets, or candidate actions.
2. Deterministic validators check schemas, frames, units, workspace, joint limits, timing, and freshness.
3. Motion planning checks kinematics and collision constraints.
4. The robot controller enforces its configured control and safety limits.
5. Independent safety-rated hardware/functions remain authoritative.

**Final assessment:** Build a simulation-only perception-to-action pipeline. Include a baseline, held-out tests, uncertainty and latency measurements, failure analysis, and a clear statement of what has not been validated on hardware.

## 4. Core laboratory and reproducibility

The accompanying [Python 3.10 AI/Robotics laboratory](../python_exercises/robotics_ai_2026.py) uses NumPy only. It includes:
- Stable softmax and scaled dot-product attention.
- Episode-level train/test splitting to avoid leakage between frames from the same run.
- Classification metrics and expected calibration error.
- A one-dimensional Kalman filter.
- A DDPM-style reverse-step mean calculation for studying denoising mathematics.
- Domain randomization with explicit seeded generators.
- Strict VLA command schema and action-chunk validation.
- A compact autonomy-pipeline evaluation report.

Run from the repository root:

~~~bash
python python_exercises/robotics_ai_2026.py
python -m unittest discover -s python_exercises -p "test_robotics_ai_2026.py" -v
~~~

Open [the 2026 AI and Robotics Jupyter lab](../notebooks/robotics_ai_2026_lab.ipynb). The notebook is designed for Python 3.10.x and the base NumPy environment; it does not download model weights or require a GPU.

For deep-learning, vision, simulation, and robot-learning frameworks, install and pin optional dependencies in a separate environment. Do not add large, hardware-specific packages to the minimal core requirements.

## 5. Suggested practical projects

1. **Perception and calibration:** detect a known object, estimate its 3D pose, transform it to the robot base frame, and report uncertainty.
2. **Robot learning benchmark:** compare behavior cloning, a simple RL baseline, and a conventional controller in the same simulator and held-out tasks.
3. **VLA action gateway:** accept a model's structured action proposal, validate it, and reject stale, malformed, out-of-range, or unsafe chunks.
4. **World-model evaluation:** compare one-step and multi-step prediction errors and measure how model error affects planning.
5. **Industrial painting intelligence:** combine surface segmentation and pose estimation with deterministic coordinate transforms, validated Cartesian paths, and controller-enforced constraints. Do not let an AI model directly command motors.

## 6. Evaluation rubric

| Component | Weight | Evidence |
|---|---:|---|
| Mathematical understanding | 20% | Correct derivations, assumptions, units, and frames |
| Implementation | 25% | Reproducible code and clear interfaces |
| Testing | 20% | Unit, boundary, failure, and held-out tests |
| Quantitative evaluation | 20% | Baselines, metrics, uncertainty, latency, robustness |
| Engineering report | 15% | Limitations, data provenance, safety and reproducibility |

## 7. 2026 public references and source notes

The links below were consulted for topic selection and current course/tool context. The lecture text above is an original synthesis, not copied lecture material. Course schedules and software releases can change; check the linked source before relying on version-specific instructions.

### 2026 university courses

- [Cornell CS 4756/5756 — Robot Learning, Spring 2026](https://www.cs.cornell.edu/courses/cs4756/2026sp/): perception, decision-making, imitation learning, RL, MPC, learned dynamics, 2D/3D perception, state estimation, Transformers, and open-world robotics.
- [ETH Zurich — Robot Learning: From Fundamentals to Foundation Models, Spring 2026](https://vorlesungen.ethz.ch/Vorlesungsverzeichnis/lerneinheit.view?ansicht=KATALOGDATEN&lang=en&lerneinheitId=201901&semkez=2026S): imitation learning, RL, policy optimization, VLA and robotics foundation models.
- [KTH DD2600 — Robot Learning and Embodied AI, Autumn 2026](https://www.kth.se/kurs-pm/DD2600/20262/11289): 3D understanding, open-vocabulary vision, neural world representations, imitation/RL, LLMs, and embodied VLA models.
- [MIT 6.4210/6.4212 — Robotic Manipulation, Fall 2026](https://manipulation.csail.mit.edu/Fall2026/): perception, behavior cloning, RL, planning, trajectory generation, collision-free motion, task-and-motion planning, dynamics, and control.
- [Cornell CS 6758 — Deep Learning for Robotics, Fall 2026](https://www.cs.cornell.edu/courses/cs6758/2026fa/): deep representations, perception, decision-making, and foundation models.
- [USC CSCI 642 — Robot Learning, Fall 2026](https://liralab.usc.edu/csci642/): RL, vision, meta-learning, sim-to-real, and multi-agent learning.
- [Princeton Robotics — 2026 courses and research seminars](https://robotics.princeton.edu/courses): robot perception, learning, foundation models, multimodal sensing, sim-to-real, and safe autonomy.
- [Johns Hopkins — Artificial Intelligence for Robotics, Fall 2026](https://apps.ep.jhu.edu/syllabus/fall-2026/665.645.8VL): planning, probabilistic estimation, SLAM, RL, multi-robot coordination, agentic workflows, and responsible robotics.

### Current technical documentation and research systems

- [PyTorch Tutorials](https://docs.pytorch.org/tutorials/): neural networks, training, computer vision, Transformers, reinforcement learning, profiling, and deployment.
- [Hugging Face LeRobot v0.6.0 release, July 2026](https://huggingface.co/blog/lerobot-release-v060): robot datasets, evaluation benchmarks, VLA policies, world-model policies, reward models, and human-in-the-loop workflows. Treat release notes as a dated snapshot.
- [LeRobot π₀ documentation](https://huggingface.co/docs/lerobot/pi0): VLA concepts, flow matching, continuous actions, multi-embodiment data, and fine-tuning.
- [OpenVLA project](https://openvla.github.io/): open vision-language-action research model and its training/evaluation resources.
- [NVIDIA Isaac Lab — Reinforcement Learning](https://isaac-sim.github.io/IsaacLab/main/source/concepts/reinforcement_learning.html): GPU-parallel simulation workflows and RL library integration.
- [NVIDIA Physical AI — Isaac platform learning material](https://docs.nvidia.com/learning/physical-ai/getting-started-with-isaac-lab/2026-11.3/isaac-lab-basics/01-the-isaac-platform.html): simulation, learning interfaces, physics/rendering backends, and evaluation tooling.
- [ROS 2 / Intel Robotics AI Suite](https://developer.robotics.intel.com/2026.3/development-stack/components/ros/index.html): ROS 2 middleware connecting sensing, inference, navigation, and manipulation.
- [MoveIt 2 documentation](https://moveit.ai/): robot motion planning and manipulation infrastructure.

## 8. Engineering boundary

This material is for education and simulation. AI perception, LLM plans, learned policies, VLA action chunks, world-model predictions, and reward-model scores are not safety-rated outputs. Do not connect the exercises directly to real robot drives. Hardware deployment requires robot-specific integration, risk assessment, independent safety functions, controlled validation, and qualified review.
