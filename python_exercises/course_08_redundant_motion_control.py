"""Course 15: redundant manipulator kinematics and motion-control foundations.

Educational NumPy implementation. Offline only; not a certified robot controller.
Space-twist convention: [angular; linear]. Distances are metres, angles radians.
"""
from dataclasses import dataclass
import numpy as np


def skew(w):
    w = np.asarray(w, dtype=float)
    if w.shape != (3,):
        raise ValueError("Expected a 3-vector")
    return np.array([[0.0, -w[2], w[1]],
                     [w[2], 0.0, -w[0]],
                     [-w[1], w[0], 0.0]])


def revolute_screw(axis, point):
    """Return S=[w; v], v=-w x point, for a revolute axis."""
    w = np.asarray(axis, dtype=float)
    p = np.asarray(point, dtype=float)
    if w.shape != (3,) or p.shape != (3,) or not np.all(np.isfinite(w)) or not np.all(np.isfinite(p)):
        raise ValueError("axis and point must be finite 3-vectors")
    norm = np.linalg.norm(w)
    if norm < 1e-12:
        raise ValueError("Joint axis must be nonzero")
    w = w / norm
    return np.concatenate((w, -np.cross(w, p)))


def twist_exp(screw, theta):
    """SE(3) exponential for a unit-axis revolute screw [w; v]."""
    S = np.asarray(screw, dtype=float)
    if S.shape != (6,) or not np.all(np.isfinite(S)) or not np.isfinite(theta):
        raise ValueError("Expected finite screw vector and angle")
    w, v = S[:3], S[3:]
    wn = np.linalg.norm(w)
    if abs(wn - 1.0) > 1e-6:
        raise ValueError("Revolute screw angular axis must be normalized")
    W = skew(w)
    W2 = W @ W
    R = np.eye(3) + np.sin(theta)*W + (1-np.cos(theta))*W2
    V = np.eye(3)*theta + (1-np.cos(theta))*W + (theta-np.sin(theta))*W2
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = V @ v
    return T


def adjoint(T):
    T = np.asarray(T, dtype=float)
    if T.shape != (4, 4):
        raise ValueError("T must be 4x4")
    R, p = T[:3, :3], T[:3, 3]
    A = np.zeros((6, 6))
    A[:3, :3] = R
    A[3:, :3] = skew(p) @ R
    A[3:, 3:] = R
    return A


def fk_space(screw_axes, home, q):
    S = np.asarray(screw_axes, dtype=float)
    M = np.asarray(home, dtype=float)
    q = np.asarray(q, dtype=float)
    if S.ndim != 2 or S.shape[0] != 6 or q.shape != (S.shape[1],) or M.shape != (4, 4):
        raise ValueError("Expected screw_axes 6xN, q N, and home 4x4")
    if not np.all(np.isfinite(S)) or not np.all(np.isfinite(q)) or not np.all(np.isfinite(M)):
        raise ValueError("Kinematic inputs must be finite")
    T = np.eye(4)
    for i in range(q.size):
        T = T @ twist_exp(S[:, i], q[i])
    return T @ M


def space_jacobian(screw_axes, q):
    S = np.asarray(screw_axes, dtype=float)
    q = np.asarray(q, dtype=float)
    if S.ndim != 2 or S.shape[0] != 6 or q.shape != (S.shape[1],):
        raise ValueError("Expected screw_axes 6xN and q N")
    J = np.zeros_like(S)
    T = np.eye(4)
    for i in range(q.size):
        J[:, i] = adjoint(T) @ S[:, i]
        T = T @ twist_exp(S[:, i], q[i])
    return J


def position_jacobian(screw_axes, home, q):
    """Translational Jacobian in the space frame for the end-effector origin."""
    T = fk_space(screw_axes, home, q)
    Js = space_jacobian(screw_axes, q)
    Jv = Js[3:, :] - skew(T[:3, 3]) @ Js[:3, :]
    return Jv


def finite_difference_position_jacobian(screw_axes, home, q, step=1e-6):
    q = np.asarray(q, dtype=float)
    if step <= 0:
        raise ValueError("step must be positive")
    J = np.empty((3, q.size))
    for i in range(q.size):
        d = np.zeros_like(q)
        d[i] = step
        J[:, i] = (fk_space(screw_axes, home, q+d)[:3, 3] -
                   fk_space(screw_axes, home, q-d)[:3, 3]) / (2*step)
    return J


def nullspace_projector(J, rcond=1e-10):
    J = np.asarray(J, dtype=float)
    if J.ndim != 2 or not np.all(np.isfinite(J)) or rcond <= 0:
        raise ValueError("J must be finite 2D matrix and rcond positive")
    return np.eye(J.shape[1]) - np.linalg.pinv(J, rcond=rcond) @ J


def damped_pseudoinverse(J, damping=0.03):
    J = np.asarray(J, dtype=float)
    if J.ndim != 2 or damping <= 0 or not np.all(np.isfinite(J)):
        raise ValueError("J must be finite 2D matrix and damping positive")
    return J.T @ np.linalg.solve(J @ J.T + damping**2*np.eye(J.shape[0]), np.eye(J.shape[0]))


def joint_limit_avoidance_gradient(q, lower, upper, margin=0.05, max_abs=20.0):
    """Gradient-ascent direction for a reciprocal-square joint-limit barrier."""
    q, lo, hi = map(lambda x: np.asarray(x, dtype=float), (q, lower, upper))
    if q.ndim != 1 or lo.shape != q.shape or hi.shape != q.shape:
        raise ValueError("q, lower, upper must be matching vectors")
    if np.any(lo >= hi) or margin <= 0 or max_abs <= 0:
        raise ValueError("Invalid joint limits or gradient parameters")
    left, right = q-lo, hi-q
    if np.any(left <= margin) or np.any(right <= margin):
        raise ValueError("Configuration is at or inside the joint-limit safety margin")
    grad = 2.0/left**3 - 2.0/right**3
    return np.clip(grad, -max_abs, max_abs)


def smallest_singular_value(J):
    J = np.asarray(J, dtype=float)
    if J.ndim != 2 or not np.all(np.isfinite(J)):
        raise ValueError("J must be a finite matrix")
    values = np.linalg.svd(J, compute_uv=False)
    return float(values[-1]) if values.size else 0.0


def singularity_margin_gradient(jacobian_function, q, step=1e-5):
    q = np.asarray(q, dtype=float)
    if q.ndim != 1 or step <= 0:
        raise ValueError("q must be a vector and step positive")
    grad = np.empty_like(q)
    for i in range(q.size):
        d = np.zeros_like(q)
        d[i] = step
        grad[i] = (smallest_singular_value(jacobian_function(q+d)) -
                   smallest_singular_value(jacobian_function(q-d))) / (2*step)
    return grad


def redundant_position_ik(screw_axes, home, target, seed, lower, upper,
                          damping=0.04, null_gain=0.08, limit_gain=0.015,
                          singularity_gain=0.02, tolerance=1e-5,
                          max_iterations=1200, max_joint_step=0.08,
                          singularity_step=1e-5):
    """Position-only DLS IK with projected joint-limit and sigma_min objectives.

    Returns explicit convergence status. Finite integration can still cause task
    drift; the TCP residual is recomputed after every update.
    """
    q = np.asarray(seed, dtype=float).copy()
    target = np.asarray(target, dtype=float)
    lo, hi = np.asarray(lower, float), np.asarray(upper, float)
    n = q.size
    if target.shape != (3,) or lo.shape != (n,) or hi.shape != (n,) or q.shape != (n,):
        raise ValueError("Expected target (3,), seed/lower/upper matching N-vectors")
    if np.any(lo >= hi) or np.any(q <= lo) or np.any(q >= hi):
        raise ValueError("Seed must be strictly inside joint limits")
    if damping <= 0 or tolerance <= 0 or max_iterations < 1 or max_joint_step <= 0:
        raise ValueError("Invalid solver parameters")
    if not np.all(np.isfinite(target)) or not np.all(np.isfinite(q)):
        raise ValueError("Inputs must be finite")

    def J_at(configuration):
        return position_jacobian(screw_axes, home, configuration)

    for iteration in range(max_iterations + 1):
        current = fk_space(screw_axes, home, q)[:3, 3]
        error = target-current
        residual = float(np.linalg.norm(error))
        if residual <= tolerance:
            return {"success": True, "q": q, "residual": residual, "iterations": iteration}
        if iteration == max_iterations:
            break
        J = J_at(q)
        Jsharp = damped_pseudoinverse(J, damping)
        N = nullspace_projector(J)
        grad_limit = joint_limit_avoidance_gradient(q, lo, hi, margin=1e-3)
        grad_sing = singularity_margin_gradient(J_at, q, step=singularity_step)
        secondary = N @ (limit_gain*grad_limit + singularity_gain*grad_sing)
        dq = Jsharp @ error + null_gain*secondary
        norm = float(np.linalg.norm(dq))
        if norm > max_joint_step:
            dq *= max_joint_step/norm
        candidate = q+dq
        # Enforce a strict interior margin. This is a teaching safeguard, not a QP.
        candidate = np.minimum(np.maximum(candidate, lo+1e-4), hi-1e-4)
        q = candidate
    final_error = target-fk_space(screw_axes, home, q)[:3, 3]
    return {"success": False, "q": q, "residual": float(np.linalg.norm(final_error)),
            "iterations": max_iterations}


def make_seven_dof_teaching_arm():
    """A synthetic 7R arm model for algorithm exercises, not a real robot model."""
    axes = np.array([[0, 0, 1], [0, 1, 0], [0, 1, 0],
                     [1, 0, 0], [0, 1, 0], [1, 0, 0], [0, 0, 1]], float)
    points = np.array([[0, 0, 0], [0, 0, 0.12], [0.16, 0, 0.12],
                       [0.32, 0, 0.12], [0.48, 0, 0.12],
                       [0.64, 0, 0.12], [0.76, 0, 0.12]], float)
    screws = np.column_stack([revolute_screw(a, p) for a, p in zip(axes, points)])
    home = np.eye(4)
    home[:3, 3] = [0.84, 0.0, 0.12]
    limits = np.full(7, 2.6)
    return screws, home, -limits, limits


@dataclass
class CartesianImpedance1D:
    """One-dimensional virtual mass-spring-damper model for offline study."""
    mass: float
    damping: float
    stiffness: float
    position: float = 0.0
    velocity: float = 0.0

    def step(self, desired_position, external_force, dt):
        if self.mass <= 0 or self.damping < 0 or self.stiffness < 0 or dt <= 0:
            raise ValueError("Invalid impedance parameters or time step")
        acceleration = (external_force
                        - self.damping*self.velocity
                        - self.stiffness*(self.position-desired_position)) / self.mass
        self.velocity += acceleration*dt
        self.position += self.velocity*dt
        return self.position, self.velocity, acceleration



def _nearest_index(nodes, target):
    return min(range(len(nodes)), key=lambda i: float(np.linalg.norm(nodes[i]-target)))


def _steer(source, target, step_size):
    delta = target-source
    distance = float(np.linalg.norm(delta))
    if distance <= step_size:
        return target.copy()
    return source + delta*(step_size/distance)


def _trace_tree(nodes, parents, index):
    path = []
    while index != -1:
        path.append(nodes[index].copy())
        index = parents[index]
    return path[::-1]


def rrt_connect(start, goal, bounds, state_valid, edge_valid,
                step_size=0.15, max_iterations=4000, seed=0):
    """Bidirectional RRT-Connect in a generic Euclidean configuration space.

    state_valid(q) checks a configuration; edge_valid(a,b) must validate the
    entire interpolated edge, not just its endpoints. Joint-angle wrapping and
    robot-specific collision checking belong in these callbacks.
    """
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    limits = np.asarray(bounds, float)
    if start.ndim != 1 or goal.shape != start.shape or limits.shape != (start.size, 2):
        raise ValueError("start/goal must be matching vectors and bounds Nx2")
    if not np.all(np.isfinite(start)) or not np.all(np.isfinite(goal)) or not np.all(np.isfinite(limits)):
        raise ValueError("Planner inputs must be finite")
    if np.any(limits[:, 0] >= limits[:, 1]) or step_size <= 0 or max_iterations < 1:
        raise ValueError("Invalid bounds or planner parameters")
    if not state_valid(start) or not state_valid(goal):
        raise ValueError("Start and goal must be valid states")
    if np.linalg.norm(start-goal) <= 1e-12:
        return np.vstack((start, goal))
    rng = np.random.default_rng(seed)
    nodes_a, parents_a = [start.copy()], [-1]
    nodes_b, parents_b = [goal.copy()], [-1]
    a_is_start = True

    def extend(nodes, parents, target):
        nearest = _nearest_index(nodes, target)
        candidate = _steer(nodes[nearest], target, step_size)
        if np.linalg.norm(candidate-nodes[nearest]) <= 1e-12:
            return "reached", nearest
        if not state_valid(candidate) or not edge_valid(nodes[nearest], candidate):
            return "trapped", nearest
        nodes.append(candidate)
        parents.append(nearest)
        idx = len(nodes)-1
        status = "reached" if np.linalg.norm(candidate-target) <= 1e-10 else "advanced"
        return status, idx

    for _ in range(max_iterations):
        sample = rng.uniform(limits[:, 0], limits[:, 1])
        status_a, idx_a = extend(nodes_a, parents_a, sample)
        if status_a != "trapped":
            # CONNECT: repeatedly extend the opposite tree toward the new node.
            while True:
                status_b, idx_b = extend(nodes_b, parents_b, nodes_a[idx_a])
                if status_b != "advanced":
                    break
            if status_b == "reached" and np.linalg.norm(nodes_b[idx_b]-nodes_a[idx_a]) <= 1e-8:
                path_a = _trace_tree(nodes_a, parents_a, idx_a)
                path_b = _trace_tree(nodes_b, parents_b, idx_b)
                if a_is_start:
                    return np.asarray(path_a + path_b[-2::-1])
                return np.asarray(path_b + path_a[-2::-1])
        nodes_a, nodes_b = nodes_b, nodes_a
        parents_a, parents_b = parents_b, parents_a
        a_is_start = not a_is_start
    return None


def rrt_star(start, goal, bounds, state_valid, edge_valid,
             step_size=0.15, max_iterations=3000, goal_threshold=0.2,
             neighbor_radius=0.35, seed=0):
    """Basic RRT* with parent selection, rewiring, and descendant cost updates.

    This is an educational Euclidean-space implementation. A production planner
    needs a robot-aware metric, robust continuous collision checking, informed
    sampling/termination criteria, and dynamic feasibility validation.
    """
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    limits = np.asarray(bounds, float)
    if start.ndim != 1 or goal.shape != start.shape or limits.shape != (start.size, 2):
        raise ValueError("start/goal must be matching vectors and bounds Nx2")
    if not np.all(np.isfinite(start)) or not np.all(np.isfinite(goal)) or not np.all(np.isfinite(limits)):
        raise ValueError("Planner inputs must be finite")
    if (np.any(limits[:, 0] >= limits[:, 1]) or step_size <= 0 or
            max_iterations < 1 or goal_threshold <= 0 or neighbor_radius <= 0):
        raise ValueError("Invalid RRT* parameters")
    if not state_valid(start) or not state_valid(goal):
        raise ValueError("Start and goal must be valid states")
    if np.linalg.norm(start-goal) <= 1e-12:
        return np.vstack((start, goal))
    rng = np.random.default_rng(seed)
    nodes, parents, costs = [start.copy()], [-1], [0.0]
    best_goal_parent, best_goal_cost = None, float("inf")

    def descendants_cost_update(root):
        queue = [root]
        while queue:
            parent_idx = queue.pop(0)
            for child_idx, p_idx in enumerate(parents):
                if p_idx == parent_idx:
                    costs[child_idx] = costs[parent_idx] + float(np.linalg.norm(nodes[child_idx]-nodes[parent_idx]))
                    queue.append(child_idx)

    for _ in range(max_iterations):
        sample = goal if rng.random() < 0.12 else rng.uniform(limits[:, 0], limits[:, 1])
        nearest = _nearest_index(nodes, sample)
        candidate = _steer(nodes[nearest], sample, step_size)
        if (np.linalg.norm(candidate-nodes[nearest]) <= 1e-12 or
                not state_valid(candidate) or not edge_valid(nodes[nearest], candidate)):
            continue
        near = [i for i, node in enumerate(nodes)
                if np.linalg.norm(node-candidate) <= neighbor_radius]
        if nearest not in near:
            near.append(nearest)
        parent = min(
            (i for i in near if edge_valid(nodes[i], candidate)),
            key=lambda i: costs[i] + float(np.linalg.norm(nodes[i]-candidate)),
            default=nearest
        )
        nodes.append(candidate)
        parents.append(parent)
        costs.append(costs[parent] + float(np.linalg.norm(nodes[parent]-candidate)))
        new_idx = len(nodes)-1

        # Rewire neighbors through the new node when this lowers their cost.
        ancestors = set()
        k = parent
        while k != -1:
            ancestors.add(k)
            k = parents[k]
        for idx in near:
            if idx == parent or idx in ancestors:
                continue
            proposed = costs[new_idx] + float(np.linalg.norm(nodes[idx]-candidate))
            if proposed + 1e-12 < costs[idx] and edge_valid(candidate, nodes[idx]):
                parents[idx] = new_idx
                costs[idx] = proposed
                descendants_cost_update(idx)

        goal_distance = float(np.linalg.norm(candidate-goal))
        if goal_distance <= goal_threshold and edge_valid(candidate, goal):
            total = costs[new_idx] + goal_distance
            if total < best_goal_cost:
                best_goal_parent, best_goal_cost = new_idx, total

    if best_goal_parent is None:
        return None
    return np.asarray(_trace_tree(nodes, parents, best_goal_parent) + [goal.copy()])


def demo():
    S, M, lo, hi = make_seven_dof_teaching_arm()
    q_goal = np.array([0.25, -0.35, 0.45, 0.2, -0.3, 0.25, -0.15])
    target = fk_space(S, M, q_goal)[:3, 3]
    result = redundant_position_ik(S, M, target, np.zeros(7), lo, hi)
    print("7-DOF position IK:", result)
    if result["success"]:
        print("Final TCP:", fk_space(S, M, result["q"])[:3, 3])
        print("Minimum singular value:", smallest_singular_value(position_jacobian(S, M, result["q"])))
    model = CartesianImpedance1D(mass=1.0, damping=12.0, stiffness=80.0)
    for _ in range(100):
        model.step(0.1, 0.0, 0.01)
    print("Impedance simulation position:", model.position)


if __name__ == "__main__":
    demo()
