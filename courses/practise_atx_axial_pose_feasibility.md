# Practise — ATX Axial Pose Feasibility Across Conveyor Positions

## Course purpose

ATX evaluates whether a collection of required painting poses can be reached by Robot 1 as a product moves through different World-X stations.

ATX is a pose-feasibility analysis. It takes sparse geometric target poses, transforms them into the Robot 1 frame for candidate conveyor positions, solves axial inverse kinematics, checks joint limits, and—in full mode—checks collision validity against the product at that station.

Its result describes which sampled poses were feasible at which sampled World-X stations. It does not create a continuous painting trajectory, certify coating coverage, or authorize robot motion.

\[
\boxed{\text{Pose feasibility}\ne
\text{continuous path feasibility}\ne
\text{painting execution certification}}
\]

The ATX result explicitly sets **executable** to false. It also states that unresolved poses are not proof of infeasibility.

## Learning outcomes

Students will learn to:

1. Explain why a conveyor problem must be evaluated at multiple product World-X positions.
2. Transform a product-relative target pose into the Robot 1 base frame.
3. Explain axial IK and the role of nozzle direction.
4. Understand a conservative reach envelope and why it is only a screening bound.
5. Construct a sampled World-X grid and interpret contiguous sampled intervals.
6. Explain coarse station probes and ranked detailed scanning.
7. Distinguish an IK solution from a collision-valid pose.
8. Explain exact CAD identity checks before moving the collision object.
9. Interpret the main ATX result fields and completeness.
10. Explain why partial and unresolved results must not be reported as failures.
11. Distinguish full collision validation from provisional hole IK-only mode.
12. Identify what ATX does not generate or certify.

---

## 1. The problem ATX answers

A target point fixed to a moving product changes its position relative to a stationary robot. At one World-X station, the robot may reach it; at another, it may be outside the robot's workspace or blocked by a collision.

ATX asks:

> At which sampled product World-X positions can Robot 1 reach the required target poses while satisfying the selected kinematic and collision checks?

The product is moved virtually in the planning scene during analysis. The robot itself is not commanded to move.

ATX does not prove that every point between sampled stations is feasible, that a continuous joint trajectory exists, that the robot can connect accepted poses without collision, that dynamic/controller limits pass, or that coating coverage is complete.

---

## 2. Coordinate frames and the moving product

Use:

- \(W\): World frame.
- \(R\): Robot 1 base frame.
- \(P\): Product frame.
- \(T\): Target TCP/nozzle frame.

Let \({}^{W}T_P(x)\) be the product pose in World at conveyor station x, \({}^{W}T_R\) the Robot 1 base pose in World, and \({}^{P}T_T\) the target pose fixed to the product.

The target expressed in Robot 1 base is:

\[
\boxed{
{}^{R}T_T(x)=
({}^{W}T_R)^{-1}
{}^{W}T_P(x)
{}^{P}T_T
}
\]

The product-relative target is fixed, but its transform relative to the stationary robot changes as World-X changes.

For a conveyor that translates along World-X without rotating the product:

\[
{}^{W}T_P(x)=
\begin{bmatrix}
R_P & [x,y_P,z_P]^T\\
0&1
\end{bmatrix}.
\]

The rotation \(R_P\) remains constant while the X translation changes.

---

## 3. A pose includes orientation

A rigid pose is:

\[
T=\begin{bmatrix}R&p\\0&1\end{bmatrix}
\]

where p is position and R is orientation.

For painting, orientation matters because it determines nozzle direction. Two solutions with identical XYZ but different nozzle directions are not necessarily equivalent.

For target rotation \(R^*\), the selected local nozzle axis is:

\[
\mathbf a^*=R^*\mathbf e_z,\qquad
\mathbf e_z=[0,0,1]^T.
\]

ATX's axial task seeks a joint vector satisfying:

\[
FK_p(\mathbf q)\approx\mathbf p^*
\]

and:

\[
FK_R(\mathbf q)\mathbf e_z\approx\mathbf a^*.
\]

This is an axial constraint: it constrains nozzle direction rather than necessarily fixing every rotational degree of freedom to an arbitrary full orientation matrix.

The exact solver is in **Axial_IK.py**. ATX calls its model's solve and seed methods; it does not replace axial IK with an unrelated Cartesian planner.

The inspected **_checked()** function verifies a seven-joint finite vector, joint bounds, finite FK output, TCP position error, and nozzle-axis alignment. Its numerical thresholds are 1e-5 m for position and 1e-4 for the nozzle-axis vector difference. These are numerical acceptance thresholds, not physical robot accuracy guarantees.

---

## 4. Why multiple IK seeds are used

IK can have multiple branches:

\[
FK(\mathbf q_A)\approx T^*,\qquad
FK(\mathbf q_B)\approx T^*,\qquad
\mathbf q_A\ne\mathbf q_B.
\]

The solutions may have different joint continuity and collision status.

ATX uses ordered seeds. It can use a previously accepted solution as a hint for the same target pose at a nearby conveyor station, then try additional model-generated seeds when needed.

A seed is only an initial guess. Every candidate must still pass independent joint-bound and FK checks. In full mode it must also pass collision validation.

---

## 5. Conservative reach-envelope screening

Full IK at every pose and every station can be expensive. ATX can first compute a conservative reach envelope using **hand_reach_bound(model)**.

The implementation projects each target's relative position into components parallel and perpendicular to the conveyor direction.

Let:

- \(\mathbf c\): center of the conservative reach bound.
- \(r\): radial reach bound.
- \(a\): axial extent.
- \(\mathbf d\): unit conveyor direction in the relevant robot-frame calculation.
- \(\mathbf u\): target position relative to the reach-bound center, adjusted for nozzle orientation and axial extent.

Then:

\[
u_{\parallel}=\mathbf u\cdot\mathbf d
\]

\[
\mathbf u_{\perp}=\mathbf u-u_{\parallel}\mathbf d.
\]

The target can intersect the radial envelope only if:

\[
\|\mathbf u_{\perp}\|^2\le r^2.
\]

The parallel allowance is:

\[
c_{\parallel}=\sqrt{r^2-\|\mathbf u_{\perp}\|^2}.
\]

This yields a conservative interval of possible World-X positions for that target pose. The scan uses this to avoid expensive IK work at stations where the target is outside the envelope.

### 5.1 Envelope screening is not IK

The envelope does not fully account for joint-limit combinations, singularities, exact robot geometry, or collision with the product and other scene objects.

Therefore:

\[
\text{inside reach envelope}\not\Rightarrow\text{IK PASS}.
\]

An envelope is a screening bound, not a final feasibility result. A timeout during IK is also not equivalent to a mathematically excluded target.

---

## 6. Constructing the World-X grid

The **x_grid()** function constructs sampled conveyor stations.

For lower bound \(x_{min}\), upper bound \(x_{max}\), and step \(\Delta x\):

\[
x_i=x_{min}+i\Delta x.
\]

The upper endpoint is included even when the interval is not an exact multiple of the step.

Example:

\[
x_{min}=0.40\text{ m},\quad
x_{max}=0.50\text{ m},\quad
\Delta x=0.02\text{ m}.
\]

The grid is:

\[
[0.40,\;0.42,\;0.44,\;0.46,\;0.48,\;0.50]\text{ m}.
\]

This is a sampled search. It does not establish feasibility at every real-valued X between samples.

The **intervals()** function groups consecutive passing sample indices. Unknown or failed samples break an interval. The algorithm does not bridge an untested gap and claim that the entire region is feasible.

\[
\boxed{\text{A sampled feasible interval is not a continuous proof.}}
\]

---

## 7. Ranking stations before detailed checks

ATX computes a reach-bound support score:

\[
S(x_i)=
\text{number of sparse target poses whose conservative envelope includes }x_i.
\]

Stations with larger support scores are promising because more target poses may be reachable there.

The implementation chooses up to 13 coarse stations spread across the eligible grid. Coarse stations are ordered primarily by support score, with a centrality tie-break. At a coarse probe, if more than 16 target poses are eligible, it checks a representative subset of up to 16.

A coarse probe gives an initial feasibility picture; it is not a final complete station result.

After coarse probes, the scan chooses remaining stations using measured results at known stations, nearby station locations, and support scores. This changes computation order, not the meaning of PASS or FAIL. Every pose still needs its own solver and, in full mode, collision checks.

---

## 8. Per-pose IK and collision checking

At each station x, ATX computes robot-frame target positions for eligible sparse poses.

The processing is separated deliberately:

1. The parent process owns the ROS planning scene.
2. CPU workers solve independent IK tasks.
3. The parent process performs collision checks.
4. Accepted solutions are recorded against their original pose indices.

This prevents worker processes from independently accessing inconsistent planning-scene states.

### 8.1 GPU seed proposals and CPU verification

ATX can request batch seed proposals through **axial_gpu_seed_batch()**. Those proposals are not trusted automatically. The CPU-side **_checked()** function verifies candidates with FK and joint bounds.

The CPU solver can try model-generated seeds. The V2 engine processes bounded chunks and can stop solving a pose after an admitted PASS.

GPU acceleration supplies candidate seeds; it does not certify the pose.

### 8.2 Full-mode collision validation

An IK candidate is not accepted in full ATX mode merely because its TCP pose is correct.

The collision scene must validate the candidate joint state while the product collision object is placed at the matching World-X station.

Conceptually:

\[
\operatorname{ATXPass}(i,x)=
\operatorname{IKValid}(i,x)
\land
\operatorname{JointLimitsValid}(i,x)
\land
\operatorname{CollisionValid}(i,x).
\]

A collision failure is not an IK failure. It means the candidate state is invalid in the tested scene.

The parent process owns scene placement and collision-service requests. The scene is verified after the station checks.

---

## 9. Exact CAD identity before changing the scene

A collision check is meaningful only if the collision object is the intended product.

ATX's initial-product verification is in **reachability/ATX_Pose_Feasibility.py**. Scene validation is supported by:

- **reachability/AT3_Scene.py**
- **reachability/AT4_Scene.py**

Verification includes mesh count, mesh-pose count, vertex-array dimensions, triangle-array dimensions and connectivity, rigid transform, and the complete geometry comparison using the original strict tolerance.

### 9.1 Pose mismatch is not automatically a different CAD

A collision object may retain a previous conveyor pose while a new request assumes a known original pose. ATX may recover a different live rigid pose only after proving that the object is the same CAD.

The recovery logic proposes candidate rigid transforms from the existing mesh data and checks each candidate against the complete strict product verification. A fitted transform is only a hypothesis; it cannot authorize a scene write until geometry and frame verification pass.

A previously observed diagnostic had 10,740 vertices and a maximum nearest-vertex discrepancy of about 53.73 mm against a 0.0001 mm tolerance. This was a failure example, not a normal tolerance or a universal product measurement.

### 9.2 Temporary placements and restoration

For each station, the product is temporarily placed at the requested World-X transform. The scene is verified before and after placement.

The original scene is restored after the scan, including interrupted or failed scans. The transaction must not leave the product at the last tested station.

**AT4_Scene.MovingScene** supplies moving-scene behavior for this analysis family, including bounded service calls, pose-only movement where supported, verification, and restoration. Strict baseline validation remains in **AT3_Scene.py**.

---

## 10. Interpreting a station record

A station record contains the station index, World-X, reach-bound pose count, checked pose IDs, accepted solutions, and unresolved pose IDs.

Suppose a station has 100 eligible poses:

- 70 checked and passed.
- 20 checked and not admitted.
- 10 not checked because the scan budget expired.

It is incorrect to report 70% feasibility and 30% failures. The correct report is 70 verified passes, 20 checked non-passes, 10 unresolved, and an incomplete station.

An unresolved pose is not proof of infeasibility.

---

## 11. Reading the ATX result

The full scan returns fields including:

| Field | Meaning |
|---|---|
| **status** | **ATX_POSE_FEASIBILITY_ONLY** for the full pose/collision scan. |
| **executable** | False for this feasibility result. |
| **best_x_m** | Recorded station with the largest accepted solution count. |
| **best_pass_count** | Accepted solution count at that best recorded station. |
| **best_zone_sampled_m** | Sampled intervals of fully examined stations meeting the relative support threshold. |
| **sampled_intervals** | Per-pose sampled passing station intervals. |
| **stations** | Per-station records, including checked IDs, solutions, and unresolved IDs. |
| **complete** | Whether every eligible station and every reach-bound pose was examined without interruption. |
| **elapsed_s** | Total scan elapsed time. |
| **backend, workers** | Numerical backend and worker configuration. |

### 11.1 Best station is not automatically the best painting plan

The station with the largest number of accepted sparse poses is a pose-feasibility result. It does not necessarily have the best continuous joint path, lowest joint motion, best singularity margin, highest painting speed, best coating overlap, or best collision clearance along a complete trajectory.

A later path-planning and dynamics-certification stage must evaluate those properties.

### 11.2 The 80% sampled-zone rule

The implementation builds **best_zone_sampled_m** only from fully examined stations.

Let \(P_{max}\) be the maximum accepted solution count among complete stations. A complete station is included when:

\[
P(x)\ge0.8P_{max}.
\]

Only fully examined stations contribute. An untested station cannot be included because its neighbors passed.

This zone is a sampled high-support region, not proof that every pose is feasible at every point throughout a continuous X interval. It also does not mean every individual pose passes at every station in the zone.

---

## 12. Completeness, time budgets, and uncertainty

ATX uses a scan time budget. It may stop before every eligible pose at every eligible station has been checked.

The result is complete only when every station in the configured grid is recorded, every pose inside each station's reach-bound eligibility set has been checked, and the scan has not been interrupted by an unresolved collision-service interruption.

If the scan stops early, previously verified station results are preserved and the scan is marked incomplete.

Use three distinct states:

| State | Meaning |
|---|---|
| PASS | Required checks completed and the pose was accepted. |
| FAIL / not admitted | Check completed and no valid candidate was accepted under the tested criteria. |
| UNRESOLVED | Check did not complete; feasibility is unknown. |

A timeout is not a physical impossibility.

---

## 13. Special mode: provisional hole IK-only feasibility

The source contains a restricted **hole_ik_only** mode. It is not the ordinary full ATX scan. It is allowed only for explicitly marked manual insertion-plane poses with a single group and strict metadata/geometry conditions.

The validator requires, among other things:

- One explicit group ID.
- **hole_route** set to true.
- Expected sentinel face and surface identifiers.
- Finite nozzle and surface coordinates.
- Nozzle and surface positions agreeing within the specified tolerance.
- A normalized quaternion.

In this mode, IK and joint bounds are checked, but collision validation is deliberately deferred. The result status is **ATX_HOLE_IK_PROVISIONAL**, and **collision_validation** is **DEFERRED_TO_AT2**. The result remains non-executable.

This must not be generalized to ordinary CAD surface poses. It does not mean holes are collision-free; it means the provisional result is waiting for the later required collision validation.

---

## 14. ATX is not a continuous painting-path planner

This is the most important limitation.

ATX may find many sparse target poses reachable at one World-X station. That does not mean the robot can connect those poses in the required order.

For accepted configurations:

\[
\mathbf q_1,\mathbf q_2,\ldots,\mathbf q_n,
\]

individual solutions satisfying:

\[
FK(\mathbf q_i)\approx T_i
\]

do not prove that a continuous path \(\mathbf q(s)\) exists between them while respecting joint limits, collision constraints, continuity, TCP tolerances, velocity, acceleration, and controller interpolation.

ATX reports pose feasibility only. Do not relabel its result as a complete trajectory or execution certificate.

### 14.1 Sparse surface samples

ATX consumes sparse geometric poses derived from product geometry and painting requirements. Each pose retains an index so station solutions can be traced to the original target.

The station scan evaluates targets independently. It does not automatically order them into a continuous stroke.

### 14.2 Side-surface clustering is a separate planning layer

A possible later strategy for side surfaces is to group scattered reachable points into vertically connected clusters and generate short upward/downward partial strokes as the conveyor advances.

That requires separate decisions about vertical neighborhood connectivity, maximum gap, stroke ordering, partial-stroke boundaries, conveyor synchronization, continuous joint transitions, collision checks, and dynamics certification.

This is a path-generation layer on top of pose feasibility. It must not be described as an already certified output of the ATX scan.

---

## 15. Source-code reading map

| File / function | Study question |
|---|---|
| **reachability/ATX_Pose_Feasibility.py — _checked()** | What makes an axial IK candidate numerically acceptable? |
| **reachability/ATX_Pose_Feasibility.py — _solve()** | How are ordered seeds and distinct solutions handled? |
| **reachability/ATX_Pose_Feasibility.py — _fast_batch()** | How are candidates admitted in bounded batches? |
| **reachability/ATX_Pose_Feasibility.py — _check_atx_initial_product()** | How is the same CAD verified at a different live pose? |
| **reachability/ATX_Pose_Feasibility.py — x_grid()** | How are conveyor stations sampled? |
| **reachability/ATX_Pose_Feasibility.py — intervals()** | Why do unknown samples break an interval? |
| **reachability/ATX_Pose_Feasibility.py — scan()** | How are envelope screening, station ranking, IK, and collision checks coordinated? |
| **reachability/AT3_Scene.py — Session** | What is the strict baseline scene-verification behavior? |
| **reachability/AT4_Scene.py — MovingScene** | How are temporary product placements and restoration handled? |
| **reachability/AT4_Scene.py — AnalysisBudget** | How are timeouts prevented from leaving an unrestored scene? |
| **reachability/Painting_Dynamics.py — optimize_configurations()** | How does later joint-configuration optimization differ from ATX pose feasibility? |

---

## 16. Worked numerical example

Assume five sparse target poses and four sampled World-X stations:

\[
X=[0.40,\;0.42,\;0.44,\;0.46]\text{ m}.
\]

Suppose full IK and collision checks produce:

| Pose | 0.40 m | 0.42 m | 0.44 m | 0.46 m |
|---|---|---|---|---|
| A | PASS | PASS | PASS | FAIL |
| B | PASS | PASS | PASS | PASS |
| C | FAIL | PASS | PASS | PASS |
| D | FAIL | PASS | FAIL | PASS |
| E | FAIL | FAIL | PASS | PASS |

Pass counts are 2, 4, 4, and 4. Thus:

\[
P_{max}=4,\qquad0.8P_{max}=3.2.
\]

Because the count is an integer, a station needs at least 4 accepted poses. The sampled high-support interval is:

\[
[0.42,\;0.46]\text{ m}.
\]

However, pose A fails at 0.46 m and pose D fails at 0.44 m. The interval does not mean every individual pose is feasible at every station. It means the station-level accepted-pose count meets the selected threshold.

It also does not prove feasibility between 0.42 m and 0.46 m; only the listed stations were sampled.

---

## 17. Student exercises

1. Write the transform that converts a product-relative target into the Robot 1 base frame. Explain why it changes with World-X.
2. Why is XYZ alone insufficient for a painting nozzle? Define its axis using a rotation matrix.
3. Explain why a target inside the conservative reach envelope can still fail IK or collision validation.
4. For \(x_{min}=0.30\) m, \(x_{max}=0.41\) m, and \(\Delta x=0.025\) m, list the grid including the final endpoint.
5. A station has 80 eligible poses. Only 50 checks finish before timeout. Why are the remaining 30 unresolved rather than failed?
6. Why can two joint vectors reach approximately the same target pose? Why must each be checked against limits and collisions?
7. Explain how reach-support ranking reduces computation without becoming a final feasibility result.
8. Why is a matching product name or bounding box insufficient to prove the correct CAD is present?
9. If the best complete station has 25 passing poses, calculate the 80% threshold and explain why only complete stations contribute.
10. Give three reasons why many passing ATX poses do not yet constitute a certified painting trajectory.

## 18. Engineering checklist

- [ ] Sparse pose list is nonempty and contains finite target data.
- [ ] Product and robot transforms use the intended frames.
- [ ] Nozzle direction is included in target-pose constraints.
- [ ] World-X grid is valid and within the configured sample limit.
- [ ] Reach-envelope screening is treated only as screening.
- [ ] Accepted IK candidates pass joint bounds and FK verification.
- [ ] Full mode performs collision validation at the matching product station.
- [ ] Collision object is proven to be the same CAD with strict geometry checks.
- [ ] Temporary scene placements are verified and original scene is restored.
- [ ] Checked, failed, and unresolved poses remain distinct.
- [ ] Only fully examined stations contribute to the high-support zone.
- [ ] Sampled intervals are not described as continuous guarantees.
- [ ] Result remains non-executable.
- [ ] Result is not described as proof of continuous painting coverage.

## Final concept

ATX answers a spatial feasibility question over conveyor position:

\[
\boxed{
\text{Product-relative sparse poses}
\rightarrow
\text{Robot-frame transforms at each }X
\rightarrow
\text{Reach-envelope screening}
\rightarrow
\text{Axial IK}
\rightarrow
\text{Joint/FK validation}
\rightarrow
\text{CAD collision validation}
\rightarrow
\text{Sampled feasibility report}
}
\]

Its output is evidence about individual target poses at sampled conveyor stations. It is not a continuous painting path, a time-parameterized trajectory, or execution authorization.

The essential engineering discipline is to report exactly what was checked, what passed, what failed, and what remains unknown.
