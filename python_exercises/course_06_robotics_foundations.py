"""Python-first robotics foundations lab. Requires NumPy; educational models only."""
from dataclasses import dataclass
import heapq
import math
import numpy as np


def rotation_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def make_transform(R, t):
    R, t = np.asarray(R, float), np.asarray(t, float)
    if R.shape != (3, 3) or t.shape != (3,) or not np.all(np.isfinite(R)) or not np.all(np.isfinite(t)):
        raise ValueError("Expected finite 3x3 rotation and 3D translation")
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-8) or not np.isclose(np.linalg.det(R), 1., atol=1e-8):
        raise ValueError("R must be a proper rotation matrix")
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def invert_transform(T):
    T = np.asarray(T, float)
    if T.shape != (4, 4) or not np.allclose(T[3], [0, 0, 0, 1]):
        raise ValueError("Expected homogeneous 4x4 transform")
    R, t = T[:3, :3], T[:3, 3]
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-8):
        raise ValueError("Rotation is not orthonormal")
    Ti = np.eye(4)
    Ti[:3, :3], Ti[:3, 3] = R.T, -R.T @ t
    return Ti


def transform_point(T_A_B, point_B):
    p = np.asarray(point_B, float)
    if p.shape != (3,) or not np.all(np.isfinite(p)):
        raise ValueError("Expected finite 3D point")
    return T_A_B[:3, :3] @ p + T_A_B[:3, 3]


def fk_2r(q, lengths):
    q, L = np.asarray(q, float), np.asarray(lengths, float)
    if q.shape != (2,) or L.shape != (2,) or np.any(L <= 0) or not np.all(np.isfinite(q)) or not np.all(np.isfinite(L)):
        raise ValueError("Expected two finite angles and positive link lengths")
    q1, q2 = q
    l1, l2 = L
    return np.array([l1*np.cos(q1)+l2*np.cos(q1+q2), l1*np.sin(q1)+l2*np.sin(q1+q2)])


def ik_2r(target, lengths):
    x, y = np.asarray(target, float)
    l1, l2 = np.asarray(lengths, float)
    if not np.all(np.isfinite([x, y, l1, l2])) or min(l1, l2) <= 0:
        raise ValueError("Invalid target or link lengths")
    c2 = (x*x+y*y-l1*l1-l2*l2)/(2*l1*l2)
    if c2 < -1-1e-10 or c2 > 1+1e-10:
        raise ValueError("Target unreachable")
    c2 = float(np.clip(c2, -1, 1))
    out = []
    for s2 in (math.sqrt(max(0, 1-c2*c2)), -math.sqrt(max(0, 1-c2*c2))):
        q2 = math.atan2(s2, c2)
        q1 = math.atan2(y, x)-math.atan2(l2*s2, l1+l2*c2)
        q = np.array([q1, q2])
        if not any(np.allclose(q, old) for old in out):
            out.append(q)
    return out


def jacobian_2r(q, lengths):
    q1, q2 = np.asarray(q, float)
    l1, l2 = np.asarray(lengths, float)
    return np.array([[-l1*np.sin(q1)-l2*np.sin(q1+q2), -l2*np.sin(q1+q2)],
                     [l1*np.cos(q1)+l2*np.cos(q1+q2), l2*np.cos(q1+q2)]])


def quintic_trajectory(start, finish, duration, samples=101):
    if duration <= 0 or samples < 2 or not np.all(np.isfinite([start, finish, duration])):
        raise ValueError("Invalid trajectory parameters")
    t = np.linspace(0, duration, samples)
    u = t/duration
    s, ds, dds = 10*u**3-15*u**4+6*u**5, 30*u**2-60*u**3+30*u**4, 60*u-180*u**2+120*u**3
    delta = finish-start
    return t, start+delta*s, delta*ds/duration, delta*dds/duration**2


@dataclass
class PID:
    kp: float
    ki: float
    kd: float
    integral_limit: float = 1.0
    integral: float = 0.0
    previous_error: float | None = None

    def update(self, setpoint, measurement, dt):
        if dt <= 0 or not math.isfinite(dt):
            raise ValueError("dt must be finite and positive")
        e = setpoint-measurement
        self.integral = float(np.clip(self.integral+e*dt, -self.integral_limit, self.integral_limit))
        de = 0.0 if self.previous_error is None else (e-self.previous_error)/dt
        self.previous_error = e
        return self.kp*e+self.ki*self.integral+self.kd*de


@dataclass
class TwoLinkParameters:
    l1: float = 1.0
    l2: float = 0.8
    m1: float = 2.0
    m2: float = 1.5
    lc1: float = 0.5
    lc2: float = 0.4
    i1: float = 0.15
    i2: float = 0.08
    gravity: float = 9.81


def two_link_dynamics(q, qd, torque, p=TwoLinkParameters()):
    q1, q2 = np.asarray(q, float)
    d1, d2 = np.asarray(qd, float)
    tau = np.asarray(torque, float)
    if tau.shape != (2,) or not np.all(np.isfinite([q1, q2, d1, d2, *tau])):
        raise ValueError("Expected finite two-element q, qd, torque")
    c2, s2 = np.cos(q2), np.sin(q2)
    m11 = p.i1+p.i2+p.m1*p.lc1**2+p.m2*(p.l1**2+p.lc2**2+2*p.l1*p.lc2*c2)
    m12 = p.i2+p.m2*(p.lc2**2+p.l1*p.lc2*c2)
    m22 = p.i2+p.m2*p.lc2**2
    M = np.array([[m11, m12], [m12, m22]])
    h = -p.m2*p.l1*p.lc2*s2
    Cqd = np.array([h*(2*d1*d2+d2**2), -h*d1**2])
    G = np.array([(p.m1*p.lc1+p.m2*p.l1)*p.gravity*np.cos(q1)+p.m2*p.lc2*p.gravity*np.cos(q1+q2),
                  p.m2*p.lc2*p.gravity*np.cos(q1+q2)])
    return np.linalg.solve(M, tau-Cqd-G)


def astar(grid, start, goal):
    grid = np.asarray(grid)
    if grid.ndim != 2:
        raise ValueError("grid must be 2D")
    rows, cols = grid.shape
    for r, c in (start, goal):
        if not (0 <= r < rows and 0 <= c < cols) or grid[r, c] != 0:
            raise ValueError("start and goal must be free grid cells")
    heuristic = lambda a: abs(a[0]-goal[0])+abs(a[1]-goal[1])
    queue, parent, cost = [(heuristic(start), 0, start)], {start: None}, {start: 0}
    while queue:
        _, g, cur = heapq.heappop(queue)
        if g != cost[cur]:
            continue
        if cur == goal:
            path, node = [], cur
            while node is not None:
                path.append(node)
                node = parent[node]
            return path[::-1]
        r, c = cur
        for nxt in ((r-1,c), (r+1,c), (r,c-1), (r,c+1)):
            nr, nc = nxt
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr,nc] == 0:
                ng = g+1
                if ng < cost.get(nxt, math.inf):
                    cost[nxt], parent[nxt] = ng, cur
                    heapq.heappush(queue, (ng+heuristic(nxt), ng, nxt))
    return []


def back_project_depth_pixel(u, v, depth_m, fx, fy, cx, cy):
    vals = [u, v, depth_m, fx, fy, cx, cy]
    if not np.all(np.isfinite(vals)) or depth_m <= 0 or fx <= 0 or fy <= 0:
        raise ValueError("Depth and focal lengths must be positive and finite")
    return np.array([(u-cx)*depth_m/fx, (v-cy)*depth_m/fy, depth_m])


def fuse_scalar_measurements(values, variances):
    x, var = np.asarray(values, float), np.asarray(variances, float)
    if x.ndim != 1 or x.size == 0 or var.shape != x.shape:
        raise ValueError("Expected equal nonempty vectors")
    if not np.all(np.isfinite(x)) or not np.all(np.isfinite(var)) or np.any(var <= 0):
        raise ValueError("Measurements finite; variances positive")
    w = 1/var
    return float(np.sum(w*x)/np.sum(w)), float(1/np.sum(w))


def demo():
    L, q = [1., 0.8], np.deg2rad([30, 60])
    target = fk_2r(q, L)
    print("FK target (m):", target)
    for solution in ik_2r(target, L):
        print("IK (rad):", solution, "FK residual:", np.linalg.norm(fk_2r(solution, L)-target))
    print("Jacobian:\n", jacobian_2r(q, L))
    _, pos, vel, acc = quintic_trajectory(0, 1, 2)
    print("Quintic endpoint velocity:", vel[[0, -1]])
    print("Quintic endpoint acceleration:", acc[[0, -1]])
    print("PID sample:", PID(2, 0.2, 0.05).update(1, 0.2, 0.01))
    print("2R acceleration:", two_link_dynamics([0.3, 0.5], [0.1, -0.2], [2, 1]))
    grid = np.zeros((7, 9), int)
    grid[2:6, 4] = 1
    print("A* path:", astar(grid, (0, 0), (6, 8)))
    print("Camera point:", back_project_depth_pixel(400, 300, 1.2, 600, 600, 320, 240))
    print("Fused estimate:", fuse_scalar_measurements([10, 14], [1, 4]))


if __name__ == "__main__":
    demo()
