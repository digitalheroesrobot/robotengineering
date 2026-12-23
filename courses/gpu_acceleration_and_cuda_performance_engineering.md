# Course 21 — GPU Acceleration and CUDA Performance Engineering for Robotics

## Learning objectives

After completing this course, students should be able to:

1. Explain why a GPU can accelerate large numerical workloads but may be slower for a single small IK solve.
2. Separate host-side orchestration from device-side numerical kernels.
3. Design batched FK, Jacobian, Damped Least Squares (DLS), geometric broad-phase, and sparse coverage computations.
4. Minimize CPU↔GPU transfers and understand kernel-launch overhead.
5. Choose batch sizes and CPU/GPU crossover thresholds using measurements.
6. Build a reliable optional-GPU backend with finite-value checks, CPU fallback, cancellation, and bounded memory.
7. Profile end-to-end planning rather than reporting only GPU kernel time.
8. Preserve authoritative CPU, MoveIt, and trajectory validation after GPU proposals.

## 1. Why a GPU helps some robot workloads

A CPU is often effective at low-latency sequential work, branching, ROS orchestration, and small tasks. A GPU is designed to execute a very large number of similar operations concurrently.

Robotics planning contains both kinds of work.

| Workload | Suitable execution location | Reason |
|---|---|---|
| One interactive IK query | Usually CPU | Small workload; launch and transfer overhead may dominate. |
| Thousands of independent IK seeds | GPU proposal kernel and/or CPU process pool | Same numerical operation repeated across many candidates. |
| FK for a large joint-state batch | CPU vectorization or GPU | Many independent kinematic evaluations. |
| One live MoveIt collision query | CPU / MoveIt | Scene ownership, ROS service semantics, and authoritative collision logic. |
| Large geometric broad-phase arrays | GPU proposal, CPU boundary verification | High-volume arithmetic with independent elements. |
| Controller action and robot I/O | CPU / ROS | Stateful, time-sensitive application control. |

The key is to identify parallel work before writing a GPU kernel. Moving a small serial function to a GPU does not automatically make it faster.

NVIDIA's CUDA guidance recommends profiling realistic workloads first, maximizing useful parallelism, and minimizing host/device transfers. See the [CUDA Best Practices Guide](https://docs.nvidia.com/cuda/cuda-c-best-practices-guide/) and [CUDA C++ Programming Guide — Performance Guidelines](https://docs.nvidia.com/cuda/cuda-c-programming-guide/).

## 2. Host and device: two processors, two memory spaces

A CUDA application has a host (CPU) and a device (GPU). In a typical discrete GPU system, each has its own physical memory.

A simple data flow is:

\[
\text{CPU input}\rightarrow\text{GPU memory}\rightarrow
\text{GPU kernel}\rightarrow\text{CPU output}.
\]

The total time is approximately

\[
T_{total}=T_{host}+T_{H2D}+T_{launch}+T_{kernel}+T_{D2H}+T_{validation}.
\]

Where:

- \(T_{H2D}\): host-to-device transfer time.
- \(T_{launch}\): kernel dispatch and synchronization overhead.
- \(T_{kernel}\): actual GPU computation.
- \(T_{D2H}\): device-to-host transfer time.
- \(T_{validation}\): CPU verification and downstream checks.

A GPU kernel can be much faster than its CPU equivalent while the complete operation is slower because data transfer and launch costs dominate.

### 2.1 Arithmetic intensity

A useful qualitative measure is arithmetic intensity:

\[
I=\frac{\text{floating-point operations}}{\text{bytes transferred}}.
\]

A workload with many calculations per byte transferred is often a better GPU candidate than a workload that moves large arrays but performs only a few arithmetic operations.

### 2.2 Keep intermediate data on the device

Avoid this pattern:

1. Copy inputs to GPU.
2. Run one tiny operation.
3. Copy results to CPU.
4. Prepare another GPU operation.
5. Copy the intermediate values back to GPU.

Prefer:

1. Transfer a batch once.
2. Run several dependent kernels on device-resident arrays.
3. Copy back only the final candidate results needed by the CPU.

Batching small transfers into larger transfers can reduce overhead. Pinned host memory and asynchronous streams can help in suitable workloads, but they should be introduced only after profiling demonstrates a transfer bottleneck.

## 3. Parallelize the algorithm, not just the syntax

A GPU performs best when many independent data elements execute similar instructions.

For IK, the independent dimension is often the candidate seed:

\[
Q_0=
\begin{bmatrix}
q_0^{(1)}\\q_0^{(2)}\\\vdots\\q_0^{(B)}
\end{bmatrix}
\in\mathbb R^{B\times7}.
\]

Each row is a different initial joint configuration. A batched DLS kernel can update all rows using the corresponding target position and tool-axis direction.

For FK, each row is one independent joint state. For geometric coverage, each row may represent a candidate TCP sample or a group of active surface units.

Do not put inherently sequential work into a giant GPU kernel merely to say that the application uses CUDA. A Cartesian path with continuation has dependencies between neighboring solutions. It can still use GPU batches for independent seed proposals, but the branch-selection logic must preserve the required path order.

## 4. Batched forward kinematics on the GPU

For a serial chain, FK is a sequence of rigid transforms:

\[
T_{TCP}(q)=T_1(q_1)T_2(q_2)\cdots T_n(q_n).
\]

For a batch of \(B\) joint vectors, compute:

\[
Q\in\mathbb R^{B\times n}
\quad\Rightarrow\quad
P\in\mathbb R^{B\times3},\quad
R\in\mathbb R^{B\times3\times3}.
\]

### 4.1 Rodrigues rotation

For a unit revolute axis \(a\), define its skew-symmetric matrix:

\[
[a]_\times=
\begin{bmatrix}
0&-a_z&a_y\\
a_z&0&-a_x\\
-a_y&a_x&0
\end{bmatrix}.
\]

Then

\[
R_a(\theta)=I+\sin\theta[a]_\times+
(1-\cos\theta)[a]_\times^2.
\]

The matrix \([a]_\times\) does not depend on the candidate angle. It can be prepared once for the numerical batch.

### 4.2 What the OpenArmX kernel does

In \`reachability/Compute_Backend.py\`:

- \`_prepare_batch_chain()\` transfers fixed chain translations, rotations, axes, and skew matrices into the selected array backend.
- \`_batch_fk_prepared()\` evaluates the chain for all candidate rows.
- The same kernel computes TCP position, orientation, translational Jacobian, and axial/full-orientation Jacobian data.
- \`optimizer_fk_batch()\` limits batches to 512 joint states and checks that the model is the supported production \`AxialIK\` implementation before using the specialized fast path.
- Custom or overridden FK implementations retain their scalar behavior.

This last rule is important: a fast kernel must not silently replace a custom model's actual kinematics with an assumed chain.

## 5. GPU Damped Least Squares for IK proposals

For a task error \(e\) and Jacobian \(J\), a damped least-squares update can be written as

\[
\Delta q=J^T(JJ^T+\lambda^2I)^{-1}e.
\]

Damping improves numerical behavior near poorly conditioned configurations. The GPU can evaluate this update for many independent seeds at once.

### 5.1 Axial task

For painting, a useful task constrains TCP position and nozzle direction:

\[
e=
\begin{bmatrix}
p^*-p(q)\\
w_a(a^*-a(q))
\end{bmatrix},
\qquad a(q)=R(q)e_z.
\]

The OpenArmX shared proposal kernel uses a weighted position-and-axis task. It clips each joint update and clamps the candidate joints to the loaded joint bounds.

The code preserves caller-specific behavior:

- AT3 candidate ranking uses 24 DLS iterations with clipped initial seeds.
- Optional axial recovery uses 64 iterations without initial clipping.

These are algorithm-specific settings, not universal recommended iteration counts.

### 5.2 GPU proposal is not final IK certification

The correct pipeline is:

1. GPU generates numerical joint proposals.
2. CPU verifies output shape and finite values.
3. CPU recomputes FK using the authoritative model.
4. CPU checks joint bounds, TCP position, and nozzle-axis error.
5. The live planning scene checks collision when the workflow requires it.
6. Path continuity and trajectory constraints are checked separately.

A GPU proposal can be rejected. A GPU result is not proof of reachability or collision freedom.

## 6. Batch size and crossover thresholds

Small batches may run faster on CPU because GPU setup, transfer, and dispatch have fixed costs.

The OpenArmX backend deliberately uses workload-dependent thresholds:

| Kernel | Current configured threshold / batch policy |
|---|---:|
| Candidate FK matching | GPU threshold 128 rows; process at most 2,048 rows per outer batch |
| Optimizer FK/Jacobians | GPU threshold 256 rows; at most 512 rows per batch |
| Axial IK seed proposals | Batches of at most 128; GPU threshold 1 |
| Spray-cone broad phase | GPU threshold 16,384 rows |
| Sparse World-X coverage union | GPU threshold based on at least 2,000,000 unit/sample associations and at least 4 rows |
| Triangle quadrature | Threshold based on triangle count × quadrature sample count: 4,096 |

These are current code settings, not universal CUDA optima. The best threshold depends on GPU model, CPU, driver, data shape, transfer overhead, and competing workloads.

### 6.1 Deriving a crossover point

Measure CPU and GPU total times over several batch sizes. The crossover is the smallest batch where

\[
T_{GPU,total}(B)<T_{CPU,total}(B).
\]

Do not compare CPU compute time against GPU kernel-only time. Include input conversion, H2D transfer, launch, D2H transfer, and required validation.

## 7. Optional CUDA backend and safe fallback

The production backend is in \`reachability/Compute_Backend.py\`.

It supports:

- \`auto\`: attempt CUDA and fall back to CPU if unavailable.
- \`cpu\`: force NumPy/CPU.
- \`gpu\`: request CUDA, while retaining fallback behavior if initialization or a kernel fails.

The mode is read from the application configuration key \`compute_backend\`, with the environment variable \`OPENARMX_COMPUTE_BACKEND\` taking precedence.

### 7.1 Lazy initialization

The backend imports CuPy only when a non-CPU mode is requested. It checks that a CUDA device exists and runs a small FP64 arithmetic self-test before enabling GPU use.

This avoids making the CPU-only application depend on a working CUDA installation.

### 7.2 Fail-safe kernel wrapper

The \`ComputeBackend.run()\` wrapper:

1. Checks whether a GPU is active.
2. Applies a per-kernel size threshold.
3. Runs the GPU callback.
4. Copies its result to CPU memory.
5. Checks the result when a validator is supplied.
6. If the GPU callback or result check fails, disables that backend instance and reruns the complete operation on CPU.

The exception boundary is intentionally limited to numerical kernels. ROS collision services, cancellation handling, and robot execution must not be hidden inside a generic GPU fallback.

### 7.3 Why CPU fallback matters

A robot planning application must remain usable when:

- CuPy is not installed.
- No CUDA device is visible.
- The driver/runtime is incompatible.
- A kernel fails.
- A result contains NaN or infinity.
- The GPU result has an unexpected shape.

A failed acceleration path must not silently produce a partial or unverified planning result.

## 8. Other GPU-accelerated planning calculations

The backend is not limited to IK.

### 8.1 Candidate FK matching

\`candidate_fk_points()\` computes TCP positions for large sets of joint candidates. It processes bounded batches and checks cancellation between batches. It is used for numerical seed matching, not authoritative collision or pose validation.

### 8.2 Spray-cone broad phase

\`cone_mask()\` evaluates many candidate surface points against spray direction, axial distance, radial cone width, and facing constraints.

The GPU performs the large-array FP64 arithmetic. Values near decision boundaries are sent back through the original CPU calculation. This is important because a tiny floating-point difference near a strict boundary can change a Boolean decision.

### 8.3 Sparse coverage union

\`CoverageUnion\` uses a sparse matrix to evaluate many candidate coverage unions. It keeps the sparse association structure on the device after first use where possible.

The GPU computes binary association counts. CPU coverage weights, visibility decisions, ranking, and exact selected-position rechecks remain outside this kernel.

### 8.4 Triangle quadrature

\`triangle_points()\` evaluates equal-area triangle sample coordinates in batches. The geometric arithmetic can be parallelized, while the original CPU subdivision and weight logic remain unchanged.

## 9. Numerical precision and decision boundaries

The OpenArmX numerical proposal kernels use FP64 arrays. This is a deliberate choice for kinematic calculations where small errors can matter.

However, FP64 does not make GPU arithmetic identical to every CPU operation in every circumstance. Different instruction ordering and hardware implementations can produce small rounding differences.

For a Boolean decision such as collision broad-phase membership or spray-cone inclusion:

1. Define the original CPU decision rule.
2. Identify its decision boundaries.
3. Use GPU results only where the numerical margin is safely away from those boundaries.
4. Re-evaluate near-boundary cases with the original CPU expression.
5. Verify final accepted solutions with the authoritative CPU/MoveIt path.

Never hide a boundary discrepancy by widening a tolerance without an engineering justification.

## 10. Memory and kernel design principles

### 10.1 Coalesced access

Adjacent GPU threads should access adjacent memory locations where possible. Row-major candidate arrays such as \(B\times7\) make each candidate's joint values contiguous, but the best layout depends on the mapping of threads to candidates and joint dimensions.

### 10.2 Avoid excessive temporary arrays

Every temporary array consumes memory bandwidth and device memory. Reuse prepared constants, combine compatible elementwise operations, and bound batch sizes.

### 10.3 Keep kernels large enough—but not too large

A tiny batch may underutilize the device. An excessively large batch can increase memory pressure, latency, and cancellation delay. Use measured bounded batches.

### 10.4 Avoid unnecessary synchronization

Copying every intermediate result to the CPU forces synchronization. Keep intermediate calculations on the GPU when the next operation can consume them there. Synchronize when the CPU genuinely needs the result or when timing a kernel correctly.

### 10.5 Streams and asynchronous work

CUDA streams can overlap independent transfers and kernels. They are useful only when the data flow and dependencies allow overlap. A stream does not automatically make a sequential Cartesian branch-tracking algorithm parallel.

The current OpenArmX backend uses synchronous result retrieval through \`cp.asnumpy()\` in its generic numerical wrapper. Asynchronous streams, pinned memory, and transfer/compute overlap are future optimization topics, not claims about the current implementation.

## 11. Profiling: find the real bottleneck

Use a staged profiling process:

1. Measure the complete analysis wall time.
2. Break down coordinate transforms, IK, FK, collision service, trajectory validation, and result assembly.
3. Measure CPU kernel time separately.
4. Measure GPU kernel time separately.
5. Measure H2D and D2H transfer time.
6. Measure first-call initialization separately from steady-state calls.
7. Repeat with representative workloads and multiple batch sizes.
8. Compare CPU and GPU using identical inputs and validation.

Useful NVIDIA tools include:

- Nsight Systems: timeline, CPU/GPU interaction, transfers, synchronization, and kernel launches.
- Nsight Compute: individual kernel metrics, occupancy, memory throughput, and instruction behavior.
- CUDA events: device-side timing for kernels.
- Python wall-clock timing: end-to-end application timing.

Amdahl's law explains why accelerating one part has a limited effect on total time. If fraction \(f\) of the application is accelerated by factor \(s\),

\[
S_{total}=\frac{1}{(1-f)+f/s}.
\]

For example, if IK is 60% of runtime and GPU makes that part 5 times faster:

\[
S_{total}=\frac{1}{0.4+0.6/5}
=\frac{1}{0.52}\approx1.92.
\]

The full application is about 1.92 times faster in this hypothetical example, not five times faster. Collision service and other CPU work still consume time.

## 12. What is already implemented in OpenArmX

The following are confirmed in the inspected \`feature/validated-painting-control\` branch.

| Component | Confirmed implementation |
|---|---|
| Backend selection | \`auto\`, \`cpu\`, \`gpu\`; configuration plus environment override |
| CUDA initialization | Lazy CuPy import, device detection, FP64 arithmetic self-test |
| Fallback | Kernel exception or invalid output disables GPU and retries the complete kernel on CPU |
| Batched FK | Prepared URDF chain constants and vectorized Rodrigues transforms |
| Batched Jacobians | Translational and axial/full-orientation Jacobians from the same prepared chain |
| DLS proposals | Batched position/nozzle-axis updates with damping, bounded step, and joint clipping |
| Candidate FK | Bounded 2,048-row outer batches; cancellation checks between batches |
| Optimizer FK | Bounded 512-row batches; specialized path only for the supported production AxialIK model |
| Axial recovery | Batches of up to 128 independent seed proposals |
| Spray cone | Large-array broad phase; near-boundary CPU re-evaluation |
| Coverage union | Sparse GPU association counts; CPU weights/ranking and exact rechecks retained |
| Triangle sampling | Batched quadrature arithmetic |
| Authority | GPU outputs remain proposals; CPU FK, joint bounds, live collision, and trajectory validation remain authoritative |

### Current source map

- \`reachability/Compute_Backend.py\`
  - \`configured_mode()\`, \`ComputeBackend\`, \`get_backend()\`
  - \`_prepare_batch_chain()\`, \`_batch_fk_prepared()\`
  - \`damped_axial_proposals()\`
  - \`candidate_fk_points()\`, \`axial_gpu_seed_batch()\`
  - \`optimizer_fk_batch()\`
  - \`cone_mask()\`, \`CoverageUnion\`, \`triangle_points()\`
- \`reachability/Axial_IK.py\`
  - CPU least-squares IK and optional GPU seed recovery.
- \`reachability/ATX_Pose_Feasibility.py\`
  - Parallel CPU IK tasks, optional GPU proposals, CPU checks, and station-bound collision batches.
- \`reachability/Cartesian_Analysis.py\`
  - Cartesian candidate search and neighboring-solution continuation.

## 13. Practical lab: benchmark CPU and GPU batches

The following example demonstrates the benchmark structure with a simple vector operation. It is not a robot kinematics kernel.

~~~python
import time
import numpy as np
import cupy as cp

def cpu_work(a, b):
    return np.sin(a) * np.cos(b) + a * b

def gpu_work(a, b):
    ga = cp.asarray(a)
    gb = cp.asarray(b)
    out = cp.sin(ga) * cp.cos(gb) + ga * gb
    return cp.asnumpy(out)

for n in (32, 128, 512, 2048, 8192, 32768, 131072):
    a = np.linspace(0.1, 2.0, n, dtype=np.float64)
    b = np.linspace(0.2, 3.0, n, dtype=np.float64)

    t0 = time.perf_counter()
    expected = cpu_work(a, b)
    cpu_seconds = time.perf_counter() - t0

    # Includes H2D, kernel execution, and D2H.
    t0 = time.perf_counter()
    actual = gpu_work(a, b)
    gpu_seconds = time.perf_counter() - t0

    np.testing.assert_allclose(actual, expected, rtol=1e-12, atol=1e-12)
    print(
        f"N={n:7d} CPU={cpu_seconds:.6f}s "
        f"GPU-total={gpu_seconds:.6f}s "
        f"speedup={cpu_seconds/gpu_seconds:.2f}x"
    )
~~~

For accurate kernel-only measurements, use CUDA events and synchronize the measured stream. Keep that result separate from the end-to-end timing above.

### Exercises

1. Run the benchmark for small and large arrays. Find the CPU/GPU crossover.
2. Compare one transfer per operation with one large batched transfer.
3. Compare FP32 and FP64 output errors. Explain why a faster precision is not automatically acceptable for strict geometric decisions.
4. Implement batched FK for a planar 2R arm and compare it with scalar FK.
5. Compare finite-difference Jacobians with analytic Jacobians in a batch.
6. Implement batched DLS proposals for multiple seeds, then verify each result with an independent CPU FK function.
7. Add NaN and wrong-shape output injection. Confirm that the fallback path is selected.
8. Profile a workload with Nsight Systems and identify CPU gaps, transfers, synchronization, and kernel launches.
9. Estimate the maximum possible end-to-end speedup using Amdahl's law.
10. Demonstrate why a single IK query can be faster on CPU even when the GPU is much faster for a large batch.

## 14. Engineering checklist

- [ ] Profile a realistic workload before writing a kernel.
- [ ] Identify independent candidate dimensions and expose batch parallelism.
- [ ] Include transfer, launch, synchronization, and validation in timing.
- [ ] Keep intermediate arrays on the GPU where useful.
- [ ] Use bounded batch sizes and cancellation points.
- [ ] Choose thresholds from measured CPU/GPU crossover data.
- [ ] Validate array shapes, dtypes, and finite values.
- [ ] Retain a complete CPU fallback.
- [ ] Re-evaluate sensitive numerical boundaries with the original CPU expression.
- [ ] Do not move ROS scene ownership or robot execution into a generic GPU callback.
- [ ] Treat GPU IK/FK as numerical proposals, not safety certificates.
- [ ] Verify final FK, joint limits, Cartesian continuity, collision, dynamics, and controller interpolation independently.
- [ ] Report both kernel-only and end-to-end performance.

**Central lesson:** GPU acceleration is not achieved by sending every function to CUDA. It comes from finding large independent numerical workloads, batching them to amortize transfer and launch costs, keeping data local to the device, measuring the actual bottleneck, and preserving independent validation on the authoritative planning path.
