# Practise — AT4 Timed Replay, Motion Preflight, and Simulation Execution

## Course purpose

AT4 bridges a previously generated, time-compensated painting trajectory and a controller-level motion that can be inspected and, under strict conditions, executed in the Robot 1 fake-hardware simulation.

AT4 is not a Cartesian path planner. It does not solve IK to invent a new painting path, and it does not retime saved painting samples to make an invalid schedule pass. Its responsibility is to reconstruct the joint trajectory that the controller will interpolate, prove that this interpolation retains the saved painting geometry and timing, construct and validate non-painting motion phases, check the complete motion against the moving product collision scene, and only then submit one joint-trajectory action to the verified fake controller.

**Safety boundary:** the inspected AT4 executor is explicitly restricted to Robot 1 fake hardware. It does not issue real-robot commands or spray commands. AT4 replay is read-only visualization and does not command a controller.

## Learning outcomes

Students will learn to:

1. Distinguish a paint-only export, read-only replay, and preflighted fake-controller execution.
2. Validate paired AT4 CSV and joint-companion files.
3. Derive the conveyor World-X equation from a global time reference.
4. Reconstruct controller interpolation from position, velocity, and acceleration knots.
5. Verify the interpolated trajectory using forward kinematics.
6. Distinguish painting, approach, lead-in, inter-group transfer, and stopping phases.
7. Explain moving-scene collision validation.
8. Describe the execution gates and controller result checks.
9. Read the AT4 source without confusing replay and execution.

---

## 1. Three distinct validation scopes

| Stage | Responsibility | Not authorized |
|---|---|---|
| Paint-only export | Stores compensated painting samples, timestamps, product World-X positions, TCP poses, group IDs, and joint configurations. | Approach, transfer, controller execution, or spraying. |
| AT4 replay | Visualizes saved samples on their original time schedule and one conveyor clock. | IK, retiming, invented transfer joints, controller goals, or planning-scene writes. |
| AT4 execution | Reconstructs and validates controller interpolation, adds validated non-painting phases, checks the moving scene, and submits one goal to the verified fake controller. | Cartesian replanning, real-hardware control, or spray commands. |

A geometrically plausible trajectory can still fail controller interpolation, acceleration limits, approach collision checks, or moving-product collision checks. The stages must not be conflated.

---

## 2. The paired AT4 export

The replay loader in **openarmx-control/scripts/openarmx_at4_replay.py** expects two coordinated files:

- A CSV containing compensated TCP and conveyor-time samples.
- A companion file with suffix **.joints.json**, containing the corresponding seven-joint configurations and group metadata.

The CSV header is exact:

| Column | Meaning |
|---|---|
| **t** | Global sample time in seconds |
| **world_x_m** | Product/conveyor World-X position in metres |
| **x, y, z** | TCP position in the expected Robot 1 frame |
| **qx, qy, qz, qw** | TCP orientation quaternion in XYZW order |
| **group_id** | Painting group identifier |

The companion includes group ID, painting velocity, time samples, World-X samples, joint samples, and validation-scope metadata. The loader requires the export to identify itself as **PAINT_ONLY_SIMULATION**, to mark **executable** as false, and to require execution preflight.

This is deliberate: a file containing joint values cannot claim that it has passed execution preflight.

### 2.1 Why both files must agree

For sample i, the CSV contains time, product X, TCP position, and TCP orientation. The companion contains the matching joint vector:

\[
\mathbf q_i=[q_{1,i},q_{2,i},\ldots,q_{7,i}]^T.
\]

The files must agree on sample count, group order, timestamps, and World-X positions. Numeric values must be finite and the TCP quaternion must be normalized.

The live robot model must also agree with the saved joint/TCP pair:

\[
\mathbf p_i^{FK}=FK_p(\mathbf q_i),\qquad
R_i^{FK}=FK_R(\mathbf q_i).
\]

The replay implementation checks saved joint values against the live URDF position limits and verifies their FK against the saved TCP pose. It does not search for a replacement IK solution.

### 2.2 Why replay does not solve IK again

A target pose can have multiple IK branches:

\[
FK(\mathbf q_A)\approx T^*,\qquad FK(\mathbf q_B)\approx T^*,
\]

while \(\mathbf q_A\ne\mathbf q_B\). These paths may have different continuity, collision clearance, and dynamic behavior. Replay must show the saved result, not silently replace it.

---

## 3. One global conveyor clock

For constant conveyor speed \(v_c\), product World-X is:

\[
\boxed{x(t)=x_0+v_c(t-t_0)}
\]

where \(x_0\) is the first saved product position, \(t_0\) is the first saved global sample time, and \(v_c\) is in metres per second.

Example:

\[
x_0=0.500\text{ m},\quad t_0=2.000\text{ s},\quad v_c=0.030\text{ m/s}.
\]

At \(t=4.000\) s:

\[
x(4)=0.500+0.030(4-2)=0.560\text{ m}.
\]

The product has advanced 60 mm.

The loader checks that the saved World-X values agree with the configured conveyor speed and timestamps. All groups share one global time reference; a group boundary does not reset the conveyor clock.

If one group ends at 5 s and another begins at 7 s, the product continues moving during the gap. Replay marks uncovered time as **UNVALIDATED_GAP**. It does not invent a robot joint sample or imply painting during the gap.

---

## 4. AT4 replay is read-only visualization

The replay source is **openarmx-control/scripts/openarmx_at4_replay.py**.

| Function | Responsibility |
|---|---|
| **numbers()** | Checks numeric arrays, lengths, and finite values. |
| **load_pair()** | Loads and cross-checks CSV and joint companion. |
| **replay()** | Emits samples against absolute deadlines and one global clock. |
| **ros_replay()** | Publishes visualization and status topics. |
| **main()** | Parses inputs and starts replay. |

Replay calculates the remaining time to an absolute deadline:

\[
\Delta t=t_{\text{origin}}+(t_i-t_0)-t_{\text{now}}.
\]

This avoids accumulating a full extra sample delay after every late event.

ROS replay can publish joint-state samples for visualization, product pose, saved TCP pose, status, and RViz markers. It does not create a controller action client, write the planning scene, or issue global robot controller commands.

A smooth-looking marker animation is not controller certification. Visualization cannot prove that the controller polynomial respects dynamic limits or retains the intended TCP path.

---

## 5. Controller interpolation: the mathematical core

The controller does not necessarily move linearly between saved joint positions. It interpolates according to the trajectory representation and the position, velocity, and acceleration fields it receives.

For seven joints:

\[
\mathbf q(t)=[q_1(t),q_2(t),\ldots,q_7(t)]^T.
\]

At controller knot \(t_i\), the trajectory may specify:

\[
\mathbf q_i,\quad \dot{\mathbf q}_i,\quad \ddot{\mathbf q}_i.
\]

AT4 reconstructs a piecewise polynomial using:

\[
\boxed{
\mathbf q(t)=\operatorname{BPoly.from\_derivatives}
\left(t_i,[\mathbf q_i,\dot{\mathbf q}_i,\ddot{\mathbf q}_i]\right)
}
\]

For each joint, the polynomial must satisfy the knot boundary conditions and the applicable limits:

\[
q_{j,\min}\le q_j(t)\le q_{j,\max}
\]

\[
|\dot q_j(t)|\le \dot q_{j,\max}
\]

\[
|\ddot q_j(t)|\le \ddot q_{j,\max}.
\]

Jerk is checked when a jerk limit is supplied to the validator; do not assume it is always checked merely because jerk is discussed.

The implementation uses the existing **validate_bounds()** validator with derivative subdivision. The continuous polynomial is checked, not just its endpoint samples.

### 5.1 Why valid knots are not enough

Two endpoint positions can both lie inside a joint's permitted range while the interpolating polynomial overshoots between them. The same issue applies to velocity and acceleration.

Therefore:

\[
\text{valid knots}\not\Rightarrow\text{valid continuous polynomial}.
\]

### 5.2 Controller reconstruction candidates

The **paint_plan()** function tries a bounded set of reconstructions:

1. Quintic interpolation.
2. Cubic spline interpolation.
3. Clamped cubic interpolation with zero endpoint first derivatives.

For each candidate it constructs joint derivatives, creates the controller polynomial, checks dynamic bounds, verifies saved joint samples, and checks the FK TCP geometry. If no candidate passes, the fixed AT4 timing is rejected. The saved painting schedule is not silently stretched.

Sample times are represented on a nanosecond controller clock. Only sub-resolution redundant knots may be collapsed, and the original samples are still checked afterward.

---

## 6. TCP geometry verification using FK

The controller operates in joint space, but painting requirements are expressed in TCP space:

\[
T_{TCP}(t)=FK(\mathbf q(t)).
\]

AT4 compares FK of the saved joint vector and FK of the reconstructed controller polynomial against the compensated TCP pose.

Position error:

\[
e_p(t)=\|\mathbf p_{FK}(t)-\mathbf p_{ref}(t)\|.
\]

Orientation error is the angular distance of the relative rotation:

\[
e_R(t)=\operatorname{angle}(R_{ref}^TR_{FK}).
\]

The inspected executor uses:

- TCP position tolerance: 0.0001 m = 0.1 mm.
- TCP orientation tolerance: 0.1 degrees.
- Saved joint-sample reproduction tolerance: \(10^{-7}\) rad.

These are software acceptance thresholds in this implementation, not universal guarantees of physical robot accuracy.

The executor checks dense samples between saved knots using **validation_samples()**. It interpolates reference orientations with Slerp rather than treating quaternion components as four unrelated scalar coordinates.

For unit quaternions \(q_0,q_1\), Slerp follows a smooth great-circle interpolation on the unit quaternion sphere. This is appropriate for orientation interpolation because quaternion norm and rotational geometry matter.

---

## 7. A complete motion has more than painting

AT4 builds and validates distinct motion phases:

1. Stationary-conveyor joint-space approach.
2. Moving lead-in, when required by paint boundary derivatives.
3. Painting groups.
4. Joint-space transfer between groups, when a time gap exists.
5. Final stopping/braking motion.

### 7.1 Stationary-conveyor approach

The robot may need to move from its measured initial joint state to the first paint entry state. AT4 first tries a direct joint-space transfer. If collision-rejected and a route callback is available, it can request an alternative joint-only route and validate it.

The conveyor is parked during initial positioning. Its moving clock begins at the lead-in origin.

### 7.2 Moving lead-in

The first paint sample may have nonzero velocity or acceleration. A lead-in must join rest to the exact first paint boundary state:

\[
(\mathbf q,\dot{\mathbf q},\ddot{\mathbf q})_{\text{lead end}}
=
(\mathbf q,\dot{\mathbf q},\ddot{\mathbf q})_{\text{paint start}}.
\]

This is C2 continuity: position, velocity, and acceleration match.

### 7.3 Inter-group transfer

If two groups have a time gap, the robot must move from the previous group's ending joint state to the next group's starting state within that interval. If the gap has no positive duration, the boundary states must already match. AT4 cannot invent time.

The transfer is joint-space motion, not a new Cartesian painting path.

### 7.4 Final stopping motion

The final paint sample may have nonzero velocity or acceleration. A stopping phase must connect it to rest:

\[
\dot{\mathbf q}_{stop,end}=\mathbf 0,\qquad
\ddot{\mathbf q}_{stop,end}=\mathbf 0.
\]

It must satisfy dynamic and collision checks.

---

## 8. Boundary ramps and transfer timing

The **boundary_ramp()** function builds a C2 transition using bounded acceleration ramps.

For one joint, suppose:

\[
q(0)=q_0,\quad \dot q(0)=v_0,\quad \ddot q(0)=a_0.
\]

The transition must bring the joint to rest without exceeding acceleration limits. The implementation searches candidate ramp durations on a 2 ms grid. Different joints can stop at different times; a joint that has already reached rest is held there while other joints continue.

The code first tries this bounded ramp and retains an older taper as a fallback. Neither is accepted without polynomial validation.

The **transfer_plan()** function creates joint-only transfer trajectories. Its candidate time scale is influenced by velocity and acceleration:

\[
T_v\sim\frac{|\Delta q_j|}{v_{j,\max}},\qquad
T_a\sim\sqrt{\frac{|\Delta q_j|}{a_{j,\max}}}.
\]

It uses conservative per-edge weights, searches candidate durations, constructs a polynomial with the required boundary derivatives, refines its knots, and validates bounds. This is a deterministic candidate search followed by strict validation, not a claim of an exact closed-form minimum-time solution.

---

## 9. Moving-product collision validation

A stationary collision check asks whether a robot state is valid against a product at one fixed pose. AT4 must check the robot state against the product pose that exists at the same time.

Let the robot state be \(\mathbf q(t)\), and the product transform be \(T_P(t)=T_P(x(t))\). The required condition is:

\[
\operatorname{ValidState}(\mathbf q(t),T_P(t))=\text{true}.
\]

A state may be collision-free at X=0.50 m and collide with the same product at X=0.53 m.

### 9.1 Product displacement sampling

The **dense_check()** function adds collision checks so product displacement between consecutive checks does not exceed 1 mm.

For conveyor speed \(v_c\) and time interval \(\Delta t\):

\[
\Delta x=v_c\Delta t,\qquad
N\ge\left\lceil\frac{v_c\Delta t}{0.001}\right\rceil.
\]

Example: at 0.03 m/s over 0.20 s:

\[
\Delta x=0.03(0.20)=0.006\text{ m}=6\text{ mm}.
\]

At least six subdivisions are required to keep each product displacement interval at or below 1 mm.

This is a sampling policy, not a mathematical proof that collision cannot occur between every pair of samples. Reports must distinguish dense sampled validation from a formal continuous-time collision proof.

### 9.2 Scene transaction

The executor places the product collision object at the correct World-X for each check and calls the state-validity service for the matching robot joint state. The scene is verified after the check.

The original scene is restored even if a budget or service failure occurs. Temporary product placement is a transaction, not a permanent scene edit.

---

## 10. Exact CAD identity and pose-only movement

The collision object must be the intended product. Verification includes the mesh data, triangle connectivity, rigid transform, and frame interpretation, not just a product name or bounding box.

The **AT4_Scene.MovingScene** implementation can use a collision-object MOVE operation when supported. The product shape remains unchanged; only its pose changes.

Conceptually:

\[
T_{new}=T_{target}T_{old}^{-1}T_{live}.
\]

If the MoveIt version rejects MOVE, the code falls back to full ADD only after rechecking the original product and scene. The original scene is restored during cleanup.

The **AnalysisBudget** class bounds analysis time. Cleanup remains permitted after the normal analysis budget expires so the scene can be restored safely.

---

## 11. Combining all phases into one C2 trajectory

The **combine()** function creates one controller trajectory from the validated phases.

At every join:

\[
\mathbf q_A=\mathbf q_B,\quad
\dot{\mathbf q}_A=\dot{\mathbf q}_B,\quad
\ddot{\mathbf q}_A=\ddot{\mathbf q}_B.
\]

Boundary timestamps must also match. This is C2 continuity. Position-only continuity allows a velocity jump; position-and-velocity continuity can still allow an acceleration jump.

After combining, AT4 revalidates the authoritative combined polynomial against every phase's position, velocity, and acceleration knots. The controller receives the combined trajectory, so that is the representation that must pass.

---

## 12. Preflight: no action before all checks pass

The execution path verifies the runtime in a strict order.

### 12.1 ROS graph identity

AT4 verifies the expected Robot 1 MoveIt and controller-manager graph and the expected trajectory-controller endpoints. It rejects duplicate or ambiguous global nodes, unexpected namespaces, and mixed planning runtimes. A slow discovery condition is not permission to proceed.

### 12.2 Robot model and limits

The executor obtains the live Robot 1 model and verifies the seven required joints and TCP frame. It reads live joint-limit parameters and checks that they do not change during preflight.

### 12.3 Initial state and planning scene

The initial joint state must match the validated start state. The temporary product scene is restored, and the original planning scene is checked for unexpected changes.

### 12.4 Fresh stationary feedback

AT4 requires fresh simulated joint-state feedback. The robot must be stationary and agree with the expected initial state. This prevents execution from starting from a stale or already-moving state.

### 12.5 Final controller action

Only after all checks pass does AT4 create a **FollowJointTrajectory** goal for:

**/left_joint_trajectory_controller/follow_joint_trajectory**

The goal contains seven joint names and the combined position, velocity, acceleration, and time-from-start knots. It uses a synchronized future start time.

---

## 13. Execution result verification

An accepted action goal is not the same as a successful trajectory. AT4 checks:

1. The action server exists.
2. The action goal is acknowledged and accepted.
3. The synchronized start has not already passed at acknowledgement.
4. The action result reports successful completion.
5. The final live joint state matches the planned endpoint within the implementation tolerance.
6. The planning scene remains unchanged during fake execution.

If the action fails, times out, or is interrupted, cleanup attempts to cancel an accepted goal and restore the temporary scene.

The success message explicitly identifies fake-controller completion and the absence of spray or real-hardware commands.

---

## 14. Relationship to the shared dynamics optimizer

**reachability/Painting_Dynamics.py** contains bounded, acceleration-aware joint-configuration optimization and recovery routines. It includes whole-stroke fitting stages, pose-priority refinement, strict-bore recovery, and hole-specific corner allowance logic.

Students must distinguish two questions:

**Configuration optimization / trajectory preparation**
- Which joint configurations best fit the required painting poses?
- Can a smooth joint sequence be found while respecting pose and joint constraints?
- Can a candidate pass the relevant numerical retiming and geometry validators?

**AT4 controller execution preflight**
- Can the saved sequence be represented by the controller interpolation?
- Does that interpolation retain the saved TCP geometry?
- Can approach, transfer, lead-in, and stopping phases be added without violating limits?
- Is the complete motion valid against the moving collision scene?
- Is the runtime safe to receive the fake-controller action?

An optimizer result is not an AT4 execution certificate. AT4 independently validates the final controller representation.

---

## 15. Source-code reading map

| File / function | Study question |
|---|---|
| **openarmx-control/scripts/openarmx_at4_replay.py — load_pair()** | How are CSV and joint companion consistency enforced? |
| **openarmx-control/scripts/openarmx_at4_replay.py — replay()** | How is the global time schedule preserved? |
| **openarmx-control/scripts/openarmx_at4_replay.py — ros_replay()** | Why is replay visualization-only? |
| **openarmx-control/scripts/openarmx_at4_execute.py — make_plan()** | How are derivative knots converted to a polynomial? |
| **openarmx-control/scripts/openarmx_at4_execute.py — paint_plan()** | How is controller paint interpolation reconstructed? |
| **openarmx-control/scripts/openarmx_at4_execute.py — verify_geometry()** | How is FK used to verify compensated TCP geometry? |
| **openarmx-control/scripts/openarmx_at4_execute.py — boundary_ramp()** | How is a C2 rest transition built? |
| **openarmx-control/scripts/openarmx_at4_execute.py — transfer_plan()** | How is a joint-only transfer timed and checked? |
| **openarmx-control/scripts/openarmx_at4_execute.py — dense_check()** | How is collision sampling coupled to conveyor displacement? |
| **openarmx-control/scripts/openarmx_at4_execute.py — prepare()** | How are all phases assembled before execution? |
| **reachability/AT4_Scene.py — MovingScene** | How are product poses applied and restored? |
| **openarmx-control/scripts/openarmx_at4_execute.py — run()** | What must pass before the controller action is sent? |

---

## 16. Worked numerical exercise

Assume:

- First saved time: \(t_0=1.5\) s.
- First product World-X: \(x_0=0.42\) m.
- Conveyor speed: \(v_c=0.025\) m/s.
- Later sample time: \(t=3.1\) s.

Then:

\[
x(3.1)=0.42+0.025(3.1-1.5)=0.460\text{ m}.
\]

The product has advanced 40 mm.

For a 0.12 s collision-check interval:

\[
\Delta x=0.025(0.12)=0.003\text{ m}=3\text{ mm}.
\]

At least three subdivisions are required for a maximum 1 mm product displacement between checks.

If the final paint sample has nonzero joint velocity, the robot cannot simply be assumed to stop there. A validated stopping phase is required unless a subsequent phase is explicitly continuous and has matching boundary derivatives.

---

## 17. Student exercises

1. Explain why **executable: false** and **execution_preflight_required: true** are important in the joint companion.
2. A product starts at 0.75 m at time 4 s and moves at 0.04 m/s. Calculate World-X at 6.5 s.
3. Explain why valid joint knots do not prove that the interpolating polynomial is valid.
4. Why does AT4 perform FK between saved samples?
5. Write the three equations required for a C2 join.
6. Why does collision-free at product X=0.40 m not imply collision-free at X=0.45 m?
7. List four things replay deliberately does not do.
8. Why must moving-scene checks finish and the original scene be restored before sending the action?
9. Explain why successful fake-controller execution does not authorize real hardware or spraying.

## 18. Engineering checklist

- [ ] Exact CSV schema and valid joint companion.
- [ ] Matching sample counts, group IDs, timestamps, and World-X values.
- [ ] Finite values and normalized quaternions.
- [ ] Saved joints agree with the live Robot 1 model and TCP poses.
- [ ] One consistent conveyor clock across groups.
- [ ] Controller interpolation reproduces saved joint samples.
- [ ] Joint position, velocity, and acceleration limits pass.
- [ ] Interpolated FK TCP path passes position and orientation tolerances.
- [ ] Lead-in, approach, inter-group transfer, and stopping phases are valid.
- [ ] Every phase passes moving-product collision checks.
- [ ] Combined C2 controller polynomial is revalidated.
- [ ] Original planning scene is restored.
- [ ] ROS graph, controller, URDF, limits, initial state, and scene are rechecked.
- [ ] Target is the verified Robot 1 fake controller only.
- [ ] Action result and final joint state are verified.

## Final concept

AT4 is not simply “play the saved CSV.” It is a controller-level certification and simulation-execution pipeline:

\[
\boxed{
\text{Saved paint samples}
\rightarrow
\text{Controller interpolation}
\rightarrow
\text{TCP/FK verification}
\rightarrow
\text{Approach and transfer construction}
\rightarrow
\text{Moving-scene collision preflight}
\rightarrow
\text{Fake-controller action}
\rightarrow
\text{Result verification}
}
\]

Each stage proves something different and can reject the plan. A student must understand both what is proved and what is not proved.
