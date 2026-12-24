# From-Scratch AI and Robotics Engineering

**Level:** advanced undergraduate / graduate
**Baseline:** Python 3.10.x
**Core dependencies:** NumPy
**Optional engineering tools:** OpenCV, PyTorch, Matplotlib, Open3D, SciPy, ROS 2, CUDA
**Prerequisites:** Python, linear algebra, calculus, probability, and the repository's robotics fundamentals.

## 1. The central rule

Students may use mature engineering libraries. They must not outsource the central learning objective to a pretrained checkpoint or a turnkey pipeline.

- **Allowed:** OpenCV for image I/O, color conversion, geometric image operations, camera calibration primitives, and visualization.
- **Allowed:** PyTorch tensors, GPU execution, autograd, optimizers, data loading, and serialization. Students still define the model architecture, losses, training loop, data protocol, and evaluation.
- **Allowed:** NumPy/SciPy/Open3D for numerical computation and 3D geometry; ROS 2 for middleware and hardware-independent system integration.
- **Not the core learning path:** pretrained weights, hosted inference APIs, copied end-to-end VLA policies, or opaque pipelines that conceal the algorithm being taught.
- **Required:** implement the essential mathematical operation at least once, test it, then compare it with the library implementation where useful.

The aim is not to avoid libraries. The aim is to understand and engineer the system beneath them.

## 2. Learning outcomes

By the end, students can:
1. derive and implement regression, classification, gradient descent, backpropagation, and neural-network training;
2. build image-processing and visual-learning pipelines using OpenCV and student-defined PyTorch models;
3. implement convolution, attention, Transformer blocks, and sequence training;
4. collect, label, split, and audit robot demonstrations without episode leakage;
5. implement behavior cloning, a small reinforcement-learning baseline, and a learned dynamics model;
6. design a compact vision-language-action architecture and train it on a small, explicitly collected dataset;
7. connect perception and learned proposals to camera geometry, FK/IK, Cartesian planning, and deterministic action validation;
8. evaluate generalization, uncertainty, latency, failure modes, and sim-to-real gaps.

## 3. Framework-use contract

| Tool | Students may use it for | Students must implement/understand |
|---|---|---|
| NumPy | arrays, matrix products, vectorization | equations, gradients, losses, data handling |
| OpenCV | image loading, camera access, resize, color spaces, drawing, calibration utilities | image formation, coordinate geometry, filtering, feature/label logic |
| PyTorch | tensors, CUDA, autograd, optimizers, batching | model classes, forward pass, loss, training/evaluation loop, data protocol |
| Open3D | point-cloud and mesh I/O/visualization | frame transforms, geometric reasoning, registration objective and residual analysis |
| SciPy | numerical primitives and reference comparisons | problem formulation, constraints, objective and validation |
| ROS 2 | topics, services, actions, lifecycle and transport | message contracts, state machine, timing, fault handling |
| CUDA | GPU kernels and profiling tools | memory/transfer analysis and a small selected kernel or vectorized equivalent |

For every major topic, follow this sequence:
1. Derive the mathematics and state assumptions.
2. Implement a small transparent reference version.
3. Write unit tests and edge-case tests.
4. Compare with a trusted library operation.
5. Train or run on a held-out dataset.
6. Profile end-to-end behavior.
7. Integrate only through a typed, validated interface.

## 4. Course sequence: 24 practical modules

### Part A — Mathematical machine learning

**Module 1 — Data, tensors, and reproducibility**
- Implement dataset records, feature/label separation, normalization, seeded shuffling, and train/validation/test splits.
- Split by complete robot episode or physical object, not by adjacent video frames.
- Exercise: demonstrate how frame-level random splitting can leak nearly identical frames into both train and test.

**Module 2 — Linear regression from first principles**
- Derive mean squared error and its gradient.
- Implement batch gradient descent and compare with the closed-form least-squares solution.
- Exercise: fit a noisy robot calibration relation; plot loss and residuals.

**Module 3 — Logistic regression**
- Implement a numerically stable sigmoid, binary cross-entropy, gradients, and threshold-based decisions.
- Exercise: classify synthetic grasp success/failure and inspect precision/recall under class imbalance.

**Module 4 — Multiclass classification and calibration**
- Implement softmax, cross-entropy, confusion matrix, accuracy, precision, recall, F1, and expected calibration error.
- Exercise: compare confidence with actual accuracy; explain why confidence is not a safety guarantee.

### Part B — Neural networks and PyTorch

**Module 5 — A neural network without autograd**
- Implement a two-layer MLP forward pass, ReLU, softmax, cross-entropy, and backpropagation using NumPy.
- Numerically check selected gradients with finite differences.
- Exercise: train on a two-moons or XOR-style synthetic dataset.

**Module 6 — Rebuild the same MLP in PyTorch**
- Define a custom `torch.nn.Module`; initialize weights; write the training and evaluation loops.
- Use autograd only after the manual gradient implementation has been tested.
- Compare losses and gradients between NumPy and PyTorch on the same tiny batch.

**Module 7 — Optimization and regularization**
- Implement SGD, momentum, weight decay, learning-rate schedules, and gradient clipping.
- Then compare with PyTorch optimizer classes.
- Exercise: diagnose underfitting, overfitting, unstable learning rates, and exploding gradients.

**Module 8 — GPU engineering**
- Move a student-defined model and batches to CUDA when available.
- Measure warm-up, host-to-device transfer, synchronization, batch size, peak memory, and end-to-end latency.
- Exercise: compare CPU and GPU fairly; explain when GPU is slower for small workloads.

### Part C — Computer vision with OpenCV and PyTorch

**Module 9 — Image formation and OpenCV**
- Load camera images, inspect dtype/range/channel order, crop, resize, convert color spaces, draw annotations, and save outputs.
- Derive pixel coordinates, image origin, focal length, principal point, and distortion concepts.
- Exercise: build a reproducible image inspection tool for a fixed dataset.

**Module 10 — Filters and geometric image operations**
- Implement a small convolution and Gaussian/box filter in NumPy; compare with OpenCV.
- Study gradients, Sobel edges, thresholding, morphology, connected components, and contours.
- Exercise: segment a painted region and report pixel-level precision/recall.

**Module 11 — Camera calibration and 3D reconstruction**
- Explain the intrinsic matrix, extrinsics, distortion, depth, and back-projection.
- Use OpenCV calibration routines as tools, but explain the optimization objective and inspect reprojection residuals.
- Exercise: transform camera points into the robot base frame with explicit frame labels and units.

**Module 12 — CNN built by students**
- Implement convolution, activation, pooling, and a classifier on a small dataset; then implement the same architecture as a custom PyTorch module.
- No pretrained backbone.
- Exercise: evaluate on held-out lighting, viewpoint, and object instances.

**Module 13 — Detection and segmentation**
- Build a small student-defined detector or segmentation network; define labels, loss, matching/evaluation protocol, and post-processing.
- OpenCV may handle camera I/O and visualization.
- Exercise: measure IoU, false positives, missed detections, and latency. Do not equate a 2D mask with a verified 3D surface.

### Part D — Transformers and multimodal learning

**Module 14 — Tokenization and embeddings**
- Implement a simple tokenizer, vocabulary, padding/masks, embedding lookup, and positional encoding.
- Exercise: tokenize short task instructions and inspect how vocabulary choices affect sequence length.

**Module 15 — Attention from scratch**
- Implement scaled dot-product attention, masking, multi-head splitting/concatenation, and shape checks in NumPy.
- Reimplement as a custom PyTorch module and compare outputs.
- Exercise: visualize attention weights and test padding and causal masks.

**Module 16 — A small Transformer**
- Build student-defined attention, residual paths, normalization, feed-forward layers, and positional encoding.
- Train a small sequence task from random initialization.
- Exercise: show overfitting, context-length limits, and failure on out-of-distribution sequences.

**Module 17 — Vision-language alignment**
- Build a small image encoder and text encoder from random initialization; train a contrastive objective on a small paired dataset.
- OpenCV can prepare images; PyTorch can train the custom encoders.
- Exercise: evaluate retrieval on held-out objects and paraphrased instructions. No downloaded image/text encoder weights.

### Part E — Robot learning and world models

**Module 18 — Robot data collection and demonstrations**
- Define observation/action schemas, timestamps, units, coordinate frames, episode boundaries, success labels, and provenance.
- Exercise: record a small simulated reaching dataset and build a leakage-safe split.

**Module 19 — Behavior cloning**
- Train a student-defined MLP policy to predict bounded actions from robot state and/or image features.
- Compare absolute positions, deltas, and short action chunks.
- Exercise: test unseen start states and quantify covariate shift.

**Module 20 — Reinforcement learning**
- Implement tabular Q-learning, then a small policy/value network and a basic policy-gradient or actor-critic experiment.
- PyTorch may provide tensor/autograd operations; students define policy, value, return, loss, and update.
- Exercise: compare with random and classical-controller baselines over multiple seeds.

**Module 21 — Learned dynamics and world models**
- Define state/action/next-state datasets and train a small dynamics predictor from random initialization.
- Compare one-step and multi-step prediction error; use the model for a short-horizon MPC experiment.
- Exercise: show how model error compounds and when the planner should replan or reject a prediction.

**Module 22 — Generative action sequences**
- Implement a small conditional denoising model or flow-matching toy problem from random initialization.
- Study noise schedules, conditioning, sampling cost, action chunk consistency, and feasibility checks.
- Exercise: generate candidate low-dimensional trajectories in simulation and reject candidates violating deterministic limits.

### Part F — VLA and full robot integration

**Module 23 — Build a small VLA system from scratch**
- Define a compact task vocabulary and a small, explicitly collected dataset of images, task text, robot state, and demonstrated actions.
- Build image and text encoders, fuse their representations, and train an action head from random initialization. Start with low-dimensional target poses or bounded action chunks in simulation.
- Use OpenCV for image acquisition/preprocessing and PyTorch for the student-defined network and training loop.
- Evaluate on held-out episodes, objects, and instruction paraphrases.
- The model emits a proposal only. A separate deterministic gateway validates schema, units, frame, timestamp, workspace, joint limits, speed, and action deltas.

**Module 24 — World-model/VLA robot capstone**
- Connect student-trained perception and action proposals to the existing robot stack in simulation.
- Use established FK/IK, Cartesian planning, collision checking, and controller interfaces; do not replace proven robotics components merely to claim everything was rewritten.
- Evaluate end-to-end success, calibration, latency, robustness, recovery, and failure categories.
- Hardware work requires a separate risk assessment, qualified supervision, and independent safety functions.

## 5. Practical coding pattern

The [optional OpenCV/PyTorch reference lab](../python_exercises/optional_framework_labs.py) provides runnable image inspection, student-defined MLP training, and custom multi-head self-attention. Install its optional dependencies separately; it does not download pretrained weights.


### NumPy: derive and implement a linear model

```python
import numpy as np

def train_linear_regression(X, y, learning_rate=0.05, epochs=1000):
    X = np.asarray(X, dtype=float)
    y = np.asarray(y, dtype=float).reshape(-1)
    if X.ndim != 2 or len(X) != len(y) or not np.all(np.isfinite(X)) or not np.all(np.isfinite(y)):
        raise ValueError("X and y must be matching finite arrays")
    w = np.zeros(X.shape[1])
    b = 0.0
    losses = []
    for _ in range(epochs):
        error = X @ w + b - y
        dw = (2.0 / len(y)) * (X.T @ error)
        db = 2.0 * float(np.mean(error))
        w -= learning_rate * dw
        b -= learning_rate * db
        losses.append(float(np.mean(error ** 2)))
    return w, b, np.asarray(losses)
```

### OpenCV: use image tools, keep geometry explicit

```python
import cv2

image_bgr = cv2.imread("sample.png")
if image_bgr is None:
    raise FileNotFoundError("sample.png")
image_rgb = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)
gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
edges = cv2.Canny(gray, 60, 140)
```

Students must still explain BGR versus RGB, pixel coordinates, thresholds, and why an edge map is not a metric surface model.

### PyTorch: define and train a new model

```python
import torch
from torch import nn

class StudentMLP(nn.Module):
    def __init__(self, input_dim, hidden_dim, output_dim):
        super().__init__()
        self.layers = nn.Sequential(
            nn.Linear(input_dim, hidden_dim),
            nn.ReLU(),
            nn.Linear(hidden_dim, output_dim),
        )

    def forward(self, x):
        return self.layers(x)

model = StudentMLP(input_dim=8, hidden_dim=64, output_dim=3)
optimizer = torch.optim.Adam(model.parameters(), lr=1e-3)
loss_fn = nn.MSELoss()

for features, targets in train_loader:
    optimizer.zero_grad()
    predictions = model(features)
    loss = loss_fn(predictions, targets)
    loss.backward()
    optimizer.step()
```

This is a student-defined, randomly initialized network. The framework supplies tensor kernels and differentiation; students are responsible for the architecture, data, objective, training protocol, and evaluation.

## 6. Assessment and deliverables

Every module must include:
- a derivation or explanation of the mathematical objective;
- a from-scratch reference implementation;
- a matching automated test suite, including invalid inputs and boundary cases;
- a framework comparison where relevant;
- a reproducible dataset split and random seed;
- quantitative metrics and a baseline;
- a short failure analysis.

Suggested capstone grading: mathematics 15%, implementation 25%, tests 20%, experimental evaluation 20%, robotics integration and safety 20%.

## 7. Recommended project progression

1. **Vision calibration bench:** OpenCV image processing, calibration, reprojection error, and camera-to-robot transforms.
2. **From-scratch learning bench:** NumPy gradients and MLP, followed by a matching PyTorch implementation.
3. **Transformer language/vision bench:** student tokenizer, attention, Transformer, and small paired-data contrastive training.
4. **Robot learning bench:** collect demonstrations, train behavior cloning, compare against a classical controller, and test distribution shift.
5. **VLA/world-model painting simulation:** student-trained perception and action proposals, learned dynamics evaluation, deterministic IK/planning/collision validation, and measured end-to-end performance.

## 8. Safety and engineering boundary

All AI-generated actions are proposals, not direct motor commands. Keep learned models outside the safety-rated control path. Validate frames, units, timestamps, workspace, joint limits, velocity/acceleration limits, collision constraints, and command freshness using independent deterministic components. Start in offline datasets and simulation. Never use educational code as authorization for real-robot operation.
