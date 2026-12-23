# Course 20 — High-Performance IK, FK, and Cartesian Solving

## Learning objectives

By the end of this course, students should be able to:

1. Explain why a seven-axis robot can have many valid joint solutions for one TCP position and tool direction.
2. Derive and implement damped-least-squares (DLS) inverse kinematics using a geometric Jacobian.
3. Distinguish a numerical IK proposal from a verified kinematic, collision-free, and continuous solution.
4. Use continuation, warm starts, branch tracking, multi-start seeds, and early termination to reduce repeated solver work.
5. Understand vectorized/batched FK and Jacobian evaluation, sparse optimizer Jacobians, optional GPU acceleration, and safe CPU fallback.
6. Build Cartesian paths by solving neighboring waypoints as a connected sequence rather than as unrelated IK problems.
7. Measure where time is spent and report end-to-end speed without confusing a fast numerical kernel with a fast validated planning workflow.

## 1. Why the old workflow could take tens of minutes

A Cartesian painting path may contain hundreds or thousands of TCP samples. A naive workflow can perform the following work for every sample:

- Start IK from the same generic seed set.
- Recalculate the same forward kinematics (FK) more than once during one optimizer iteration.
- Recompute fixed URDF transforms and Jacobian constants for every candidate.
- Evaluate many seeds even after a valid solution has already been found.
- Run collision checks one request at a time, creating ROS service overhead.
- Solve each target independently, ignoring the solution at the previous Cartesian point.
- Assemble large dense Jacobian matrices even when most entries are mathematically zero.
- Run expensive collision and geometry checks on candidates that are obviously outside a conservative reach envelope.

The cost compounds. If there are \(N\) Cartesian samples, \(S\) seeds per sample, \(I\) optimizer iterations, and \(C_{FK}\) cost per FK/Jacobian evaluation, a rough upper-level model is

\[
T_{IK}\approx N\,S\,I\,C_{FK}+T_{\mathrm{overhead}}.
\]

This is not a precise runtime predictor, but it shows why unnecessary repeated work becomes expensive.

The key engineering idea is not to weaken the acceptance criteria. It is to avoid calculations that cannot help, reuse calculations that are mathematically identical, and parallelize independent numerical proposals.

## 2. FK is the foundation of both FK and IK

For a serial manipulator, the TCP pose is the product of the link transforms:

\[
{}^{B}T_{TCP}(q)=
{}^{B}T_1(q_1)\,{}^{1}T_2(q_2)\cdots{}^{n}T_{TCP}.
\]

The result contains a rotation \(R(q)\) and translation \(p(q)\):

\[
{}^{B}T_{TCP}(q)=
\begin{bmatrix}R(q)&p(q)\\0&1\end{bmatrix}.
\]

A numerical IK solver repeatedly asks FK to answer: “If the joints were \(q\), where would the TCP be?” FK therefore runs inside the optimizer's residual and Jacobian calculations, not only when a user asks for the final TCP pose.

### 2.1 Geometric Jacobian

For revolute joint \(i\), let \(o_i\) be its axis origin and \(z_i\) its unit axis, both expressed in the base frame. Then

\[
J_{v,i}=z_i\times(p-o_i),\qquad J_{\omega,i}=z_i.
\]

Stacking the columns gives

\[
J(q)=\begin{bmatrix}J_v(q)\\J_\omega(q)\end{bmatrix},
\qquad
\begin{bmatrix}\dot p\\\omega\end{bmatrix}=J(q)\dot q.
\]

The OpenArmX axial painting solver uses a task with five independent geometric constraints: three TCP position coordinates and two coordinates for the nozzle direction. Rotation about the nozzle axis is deliberately left free, subject to roll and continuity constraints elsewhere. This is useful for a redundant 7-DOF arm: the solver can choose among multiple elbow/wrist configurations without unnecessarily fixing all three orientation degrees of freedom.

For desired nozzle direction \(a^*\) and current tool axis \(a(q)=R(q)e_z\), a practical local direction error is

\[
e_a=a^*-a(q).
\]

The residual used in the implementation has the form

\[
e(q)=
\begin{bmatrix}
p^*-p(q)\\
w_a(a^*-a(q))\\
w_r(q-q_{seed})/s
\end{bmatrix},
\]

where the last term regularizes the solution toward the seed, \(s\) is a joint-range scaling vector, and \(w_a,w_r\) are weights. The exact weights are application-specific; they are not universal robot constants.

### 2.2 A small numerical DLS example

Suppose a local task has two Cartesian coordinates and two joints, with

\[
J=\begin{bmatrix}1&0\\0&0.1\end{bmatrix},\qquad
e=\begin{bmatrix}0.01\\0.01\end{bmatrix}.
\]

The undamped inverse amplifies the second coordinate by a factor of ten. Damped least squares instead computes

\[
\Delta q=J^T(JJ^T+\lambda^2I)^{-1}e.
\]

With \(\lambda=0.1\),

\[
JJ^T+\lambda^2I=
\begin{bmatrix}1.01&0\\0&0.02\end{bmatrix},
\]

so

\[
\Delta q\approx
\begin{bmatrix}0.00990\\0.05000\end{bmatrix}.
\]

Damping reduces extreme updates near poorly conditioned directions. It does not make an unreachable target reachable. Joint bounds, residual tolerances, and independent FK checks are still required.

## 3. Better seeds: continuation and branch tracking

### 3.1 Warm-start from the previous Cartesian point

For a smooth Cartesian path \(T_0,T_1,\ldots,T_N\), neighboring targets are usually close. If \(q_i\) solves \(T_i\), it is a strong initial guess for \(T_{i+1}\):

\[
q_{i+1}^{(0)}=q_i.
\]

This is numerical continuation. It often reduces iterations and helps preserve the same inverse-kinematic branch.

A simple example:

\[
T_i\rightarrow q_i
\quad\Longrightarrow\quad
T_{i+1}\rightarrow \operatorname{IK}(T_{i+1};q_i).
\]

The next target is not solved from an unrelated zero or center configuration.

### 3.2 Why continuation must be bidirectional

A path can approach a singularity, a joint limit, or a branch boundary. A forward solve may fail even when a reverse traversal succeeds. A robust path solver can:

1. Try the original path direction.
2. Try the reverse direction.
3. Use a known good anchor point.
4. Trace both sides of that anchor.
5. Reject a path if a required waypoint cannot be connected.

The current axial path search in reachability/Axial_IK.py traces candidate paths in both directions, uses the previous accepted solution as the next seed, and checks joint jumps and roll. It does not bridge a dead end or silently connect two disconnected branches.

### 3.3 Multi-start seeds

A single seed can converge to the wrong branch or fail in a local minimum. A bounded seed set can include:

- Current measured or selected joint configuration.
- Joint-range center.
- A previously successful solution for a neighboring target or nearby conveyor position.
- A small deterministic set of additional seeds.
- Optional GPU-generated proposals after the original CPU search has failed.

Random seeds are a recovery mechanism, not a substitute for continuity. Too many random seeds can make the search slower. Seed count should be measured and bounded.

### 3.4 Joint-space continuity

For consecutive solutions, inspect

\[
\Delta q_i=q_{i+1}-q_i.
\]

A component-wise jump limit can reject sudden branch changes:

\[
\max_j|\Delta q_{i,j}|\leq \Delta q_{\max}.
\]

For a physical path, a more meaningful check also considers joint velocity after time parameterization:

\[
\dot q_i\approx\frac{q_{i+1}-q_i}{\Delta t_i}.
\]

A small joint jump does not itself prove collision freedom or dynamic feasibility.

## 4. Analytic Jacobians and exact-iterate reuse

Finite-difference Jacobians estimate each column by perturbing a joint:

\[
J_{:,i}\approx\frac{f(q+h e_i)-f(q)}{h}.
\]

For a seven-joint arm, this may require many extra FK calls per optimizer iteration. An analytic geometric Jacobian obtains the derivative from joint axes and origins instead.

The production axial IK implementation uses an analytic Jacobian. It also avoids evaluating FK twice when SciPy requests the residual and Jacobian at the exact same iterate:

~~~python
last_q = None
last_fk = None

def evaluate(q):
    nonlocal last_q, last_fk
    if last_q is None or not np.array_equal(q, last_q):
        last_fk = fk_and_jacobian(q)
        last_q = q.copy()
    return last_fk
~~~

In production, this is implemented with closure-local state, not a global cache. The cache is deliberately limited to the exact current iterate inside one solve. It is not reused across different targets, robot descriptions, or planning-scene states.

Why this matters: residual and Jacobian callbacks commonly receive the same q. Computing FK once and reusing that exact result removes duplicate work without changing the mathematical function.

The final acceptance FK is recomputed independently. An optimizer's cached intermediate value is not its own proof of correctness.

## 5. Batched FK and Jacobians

### 5.1 Scalar versus batched computation

Scalar FK evaluates one joint vector at a time:

~~~python
for q in joint_candidates:
    p, R, Jv, Ja = model.fk(q)
~~~

Batched FK evaluates a matrix of joint vectors:

\[
Q\in\mathbb{R}^{B\times7}
\quad\Longrightarrow\quad
P\in\mathbb{R}^{B\times3},\
R\in\mathbb{R}^{B\times3\times3}.
\]

The implementation prepares fixed URDF translations, rotations, joint axes, and skew matrices once for a proposal batch. It then evaluates the seven-joint chain for all rows using array operations.

For a revolute axis \(a\), Rodrigues' formula is

\[
R_a(\theta)=I+\sin\theta[a]_\times+
(1-\cos\theta)[a]_\times^2.
\]

The skew matrix \([a]_\times\) is constant for that joint. Preparing it once avoids rebuilding it for every candidate and every iteration.

### 5.2 Why batching helps

Batched computation reduces Python loop overhead and allows NumPy/CUDA kernels to operate on many candidates together. It is especially useful for:

- Ranking many candidate conveyor X positions.
- Matching a large set of stored joint configurations to TCP positions.
- Evaluating optimizer populations and dense collocation samples.
- Generating optional IK seed proposals for independent target poses.

Batching does not make a single tiny FK call faster in every case. Dispatch, memory transfer, and kernel-launch overhead can dominate small workloads. The implementation therefore keeps small batches on the scalar path and uses thresholds and bounded batch sizes.

### 5.3 Optional CUDA is not mandatory

The repository's compute backend supports auto, cpu, and gpu modes. CUDA is initialized lazily and passes a small arithmetic self-test. The backend falls back to CPU if CuPy, the device, or a kernel is unavailable or produces an invalid result.

The GPU is used for numerical proposal work. It is not the authority for final robot validity. The CPU path remains available and is the fallback.

## 6. Damped GPU proposals and CPU refinement

The shared numerical proposal kernel uses a damped least-squares update:

\[
\Delta q=J^T(JJ^T+\mu I)^{-1}e.
\]

The update is clipped to a bounded per-iteration step and the joint limits. The current code preserves caller-specific parameters: AT3 ranking uses 24 iterations with clipped initial seeds; optional axial recovery uses 64 iterations without initial clipping.

The correct architecture is:

1. GPU computes candidate joint vectors in batches.
2. Candidate arrays are checked for shape and finite values.
3. CPU recomputes FK and checks joint bounds and target position/nozzle-axis error.
4. The live planning scene checks collision where required.
5. Cartesian connectivity and downstream trajectory validation remain separate gates.

A GPU result is a proposal, not a certificate. If CUDA fails, the CPU implementation is used. If the CPU check rejects a GPU proposal, the proposal is rejected.

## 7. Cheap screening before expensive IK or collision checks

A good solver orders tests from cheap to expensive.

### 7.1 Conservative geometric reach envelope

A reach envelope derived from the loaded URDF can reject obviously impossible target positions before invoking iterative IK. A conservative upper bound is useful for screening:

\[
\|p_{target}-p_{reference}\|\leq r_{upper}.
\]

This is only a necessary geometric condition. Passing the envelope does not guarantee that the robot can achieve the target orientation, joint limits, or collision constraints.

The current reachability/World_X_Search.py computes a conservative hand-reach bound from the actual loaded chain rather than hardcoded robot dimensions. It uses the result to form a possible World-X interval and skips X candidates that fail the bound.

### 7.2 Sparse probes are filters, not proof

A few representative waypoints can quickly test whether an X candidate is promising. A sparse probe must never be reported as a complete path. The full set of required poses still needs to be solved and checked before acceptance.

The same distinction applies to AT3's candidate ranking: it orders alternatives using a limited numerical probe set but retains every candidate X. Ranking is not a feasibility filter.

## 8. Early stopping and staged seed expansion

Suppose one target has several seeds. Once a seed yields a candidate that passes all checks required at that stage, additional seeds for that same target may be unnecessary.

The current ATX fast batch:

- Processes targets in seed-index rounds.
- Solves independent targets in parallel.
- Performs CPU FK and joint-limit checks on every candidate.
- Batches collision checks for verified candidates at the same verified product station.
- Stops solving a target after it has an accepted result.
- Continues unresolved targets with later seeds.

This reduces wasted work while retaining the original ordered seed policy. It does not reuse collision replies across stations and does not skip CPU FK.

For multiple independent targets, a process pool distributes CPU IK work. A parent process owns the ROS planning scene and collision-service coordination. This avoids allowing several worker processes to mutate one shared MoveIt scene.

## 9. Cartesian solving is more than solving each waypoint

A list of individually reachable poses is not necessarily a valid Cartesian path.

A valid painting stroke needs all of the following:

1. Each required TCP pose is reachable.
2. The chosen IK solutions remain on a continuous joint-space branch.
3. Joint jumps are bounded.
4. TCP position and nozzle direction satisfy their tolerances.
5. The interpolated motion between samples is valid.
6. Joint velocity and acceleration satisfy configured limits after time parameterization.
7. Collision checks pass along the motion, not only at sparse endpoints.
8. The final controller interpolation is independently validated when execution is prepared.

A path can fail even if every waypoint has an IK solution: the solutions may belong to disconnected branches, the connecting motion may collide, or the required joint velocities may exceed limits.

### 9.1 Cartesian interpolation

For positions:

\[
p(u)=(1-u)p_0+up_1,\qquad u\in[0,1].
\]

For orientations, use quaternion SLERP rather than linear interpolation of Euler angles:

\[
R(u)=\operatorname{SLERP}(R_0,R_1,u).
\]

Then solve the ordered pose sequence with continuation. The IK solver returns joint configurations; it does not decide the Cartesian geometry.

### 9.2 Adaptive subdivision

If a Cartesian segment is too long or changes orientation too quickly, subdivide it. A simple midpoint test compares the actual FK pose from the interpolated joint state against the desired Cartesian midpoint. If the deviation exceeds tolerance, add samples or reject the segment.

Subdivision should be driven by geometric error, orientation error, curvature, singularity proximity, and collision clearance—not just a fixed waypoint count.

### 9.3 Preserve the distinction between path and trajectory

A Cartesian path is geometric. A trajectory assigns time:

\[
q(t)=q(s(t)).
\]

Only after the path is continuous and valid should timing be optimized. The AT2 workflow validates the actual retimed FK path, joint limits, dynamic constraints, and collision conditions. A fast IK solve is only one part of the complete analysis.

## 10. Sparse optimizer Jacobians

Trajectory optimizers often use many joint knots. The spline and chord-length derivatives have structure: each Cartesian chord depends only on its two neighboring joint knots.

A dense matrix multiplication wastes work on known zero blocks. If \(L\) is the chord-length Jacobian, each row has nonzero blocks only for knots i and i+1. The implementation builds those blocks directly and stores the result as a SciPy CSR sparse matrix.

This is an exact structural optimization of the same chain-rule product, not a relaxation of the objective.

The integrated hole optimizer also reuses a batched FK/Jacobian evaluation for all knots and interior collocation samples. Fixed-X surface validation caches immutable source-edge geometry and SLERP interpolators, and reuses the scalar FK result already calculated for that exact sample rather than calling FK again.

## 11. What changed in the OpenArmX implementation

The following items are confirmed in the inspected feature/validated-painting-control source and commit history. They explain the engineering improvements; they are not a claim that every solver call is now instantaneous.

| Area | Implemented improvement | Why it helps |
|---|---|---|
| Axial IK | Analytic geometric Jacobian and bounded least-squares solve | Avoids finite-difference FK calls and limits unstable updates. |
| Residual/Jacobian evaluation | Reuse FK when both callbacks receive the exact same joint vector | Removes duplicate FK inside one optimizer iterate. |
| Path continuation | Previous accepted joint solution seeds the next Cartesian target; forward/reverse tracing | Fewer cold starts and better branch continuity. |
| Recovery seeds | Current state, joint center, deterministic additional seeds, optional GPU proposals | Recovers from seed-sensitive local minima without unbounded random search. |
| FK/Jacobian batches | Prepared URDF constants and vectorized Rodrigues FK/Jacobian kernels | Reduces Python overhead across many candidates. |
| CUDA backend | Optional FP64 batch proposals, self-test, output checks, CPU fallback | Uses available GPU compute without making CUDA a hard dependency. |
| ATX concurrency | CPU process pool for independent IK tasks; staged seed rounds | Uses multiple CPU cores and avoids solving every seed for already accepted targets. |
| Collision services | Batch verified candidates at one station; bounded request windows | Reduces service-call overhead while preserving station identity and reply checks. |
| AT3 ranking | Probe selected difficult/representative poses and rank X candidates; keep all candidates | Tests promising candidates earlier without discarding untested X positions. |
| Reach screening | URDF-derived conservative hand-reach envelope | Avoids expensive IK for clearly impossible X candidates. |
| AT2 optimizer | Batched FK/Jacobians, sparse spline/chord chain-rule matrices, immutable edge geometry cache | Reduces repeated scalar FK and dense zero arithmetic. |
| Validation | Independent CPU FK, joint bounds, live MoveIt collision, Cartesian/dynamic checks remain authoritative | Keeps speed improvements separate from correctness and safety decisions. |

### Important commit references

- 7fd49ee — “Accelerate Analyse Trajectory 2 numerical optimizers without changing validation.” Added exact-iterate FK reuse, batched FK/Jacobians for optimizer proposals, sparse chord chain-rule assembly, and reuse of immutable edge geometry. Its commit notes explicitly retain the original candidate methods and complete final CPU geometric, dynamic, and MoveIt collision validation.
- 902e68f — “Refactor shared axial proposals and AT3 numerical ranking.” Prepared fixed FK constants once per proposal batch and consolidated the shared damped axial proposal kernel. The commit records 194 offline tests passed and states that validation, speed, scene, and controller behavior were not changed by that refactor.
- 8f0b670 — “Accelerate spray cone and World X coverage unions with optional CUDA.” Added optional large-batch CUDA broad-phase arithmetic and sparse coverage unions, while retaining CPU near-boundary decisions, visibility checks, weighted sums, and exact selected-position rechecks. This improves adjacent coverage/World-X analysis work; it is not itself an IK solver speedup.

The commits above identify concrete implementation changes. They do not provide a universal end-to-end speedup percentage. A kernel benchmark, an ATX/AT3/AT2 workflow benchmark, and a real-time robot performance measurement are three different measurements.

## 12. How to benchmark correctly

Record at least:

- Number of Cartesian poses.
- Number of IK seeds attempted per pose.
- Number of optimizer iterations and FK/Jacobian evaluations.
- CPU worker count and selected compute backend.
- GPU transfer and kernel time, when applicable.
- Collision request count and total collision-service time.
- Number of accepted, rejected, and unresolved poses.
- Total wall-clock time from request start to final validated result.

Compare the same input, robot description, limits, collision scene, tolerances, and backend configuration. Run multiple repetitions and report the median and range.

Do not report only GPU kernel time as “the planner speed.” The end-to-end timer must include conversions, IK, collision checks, trajectory validation, and final result assembly.

A timeout is not proof that a pose is unreachable. An unresolved result must remain distinct from a verified failure.

## 13. Practical Python lab

The following compact example demonstrates warm-started DLS for a planar 2R arm. It is an educational model, not the OpenArmX production solver.

~~~python
import numpy as np

L1, L2 = 0.40, 0.30

def fk(q):
    q1, q2 = q
    x = L1*np.cos(q1) + L2*np.cos(q1+q2)
    y = L1*np.sin(q1) + L2*np.sin(q1+q2)
    return np.array([x, y])

def jacobian(q):
    q1, q2 = q
    return np.array([
        [-L1*np.sin(q1)-L2*np.sin(q1+q2), -L2*np.sin(q1+q2)],
        [ L1*np.cos(q1)+L2*np.cos(q1+q2),  L2*np.cos(q1+q2)],
    ])

def dls_step(q, target, damping=0.03):
    error = target - fk(q)
    J = jacobian(q)
    dq = J.T @ np.linalg.solve(J @ J.T + damping**2*np.eye(2), error)
    dq = np.clip(dq, -0.15, 0.15)
    return q + dq, np.linalg.norm(error)

# A short Cartesian sequence. Each solution seeds the next target.
targets = [
    np.array([0.55, 0.05]),
    np.array([0.54, 0.08]),
    np.array([0.53, 0.11]),
    np.array([0.52, 0.14]),
]
q = np.array([0.2, 0.5])

for index, target in enumerate(targets):
    for iteration in range(200):
        q, error = dls_step(q, target)
        if error < 1e-6:
            break
    print(index, "iterations =", iteration+1, "error =", error, "q =", q)
~~~

### Exercises

1. Replace the warm start with the same fixed seed for every target. Compare the iteration count and joint-space jumps.
2. Set the damping to 0, then move the target near a fully extended configuration. Explain the numerical behavior.
3. Add joint bounds and reject any candidate outside them.
4. Add a maximum joint-step test between adjacent Cartesian samples.
5. Solve the path in reverse and compare the resulting branch.
6. Batch FK for 1, 8, 128, and 1,024 joint vectors. Measure the crossover where batching becomes worthwhile.
7. Compare dense and sparse assembly for a banded chord-length Jacobian.
8. Add an artificial collision predicate. Verify that a fast IK result is not accepted until collision validation passes.

### Review questions

1. Why is a previous Cartesian solution usually a better seed than a fixed zero vector?
2. Why can a reachable waypoint sequence still fail as a Cartesian path?
3. What is the difference between a GPU IK proposal and an accepted IK solution?
4. Why must a batched FK kernel be checked against the actual loaded URDF chain?
5. Why is an exact-iterate cache safer than a cache shared across targets?
6. Why should collision replies not be reused at a different moving-product station?
7. Why can a sparse probe rank candidates but not certify the full path?
8. Why is end-to-end timing more meaningful than reporting only the CUDA kernel time?

## 14. Engineering checklist

- [ ] Use the active robot description and correct base/TCP frames.
- [ ] Normalize and validate target orientations before solving.
- [ ] Use an analytic Jacobian when it is correct for the loaded kinematic chain.
- [ ] Bound joint updates, solver iterations, seed count, and total runtime.
- [ ] Prefer continuation and preserve a consistent IK branch.
- [ ] Try reverse traversal or alternate anchors when path direction matters.
- [ ] Use multi-start only as a bounded recovery strategy.
- [ ] Batch independent FK/Jacobian work only above a measured size threshold.
- [ ] Treat CUDA output as a proposal and retain a tested CPU fallback.
- [ ] Check joint limits, TCP position, nozzle direction, roll, and joint continuity.
- [ ] Keep collision checks tied to the exact verified planning-scene state.
- [ ] Validate interpolated Cartesian motion, dynamics, and controller timing separately.
- [ ] Distinguish PASS, verified FAIL, and UNRESOLVED/TIMEOUT.
- [ ] Benchmark the complete workflow using identical inputs and settings.

**Central lesson:** High-performance robot solving comes from algorithm design and careful computation reuse—not from skipping correctness checks. A fast solver is valuable only when its result remains geometrically accurate, branch-continuous, collision-valid, dynamically feasible, and independently verified.
