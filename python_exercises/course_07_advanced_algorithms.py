"""Advanced robotics algorithms implemented for education (NumPy only)."""
from dataclasses import dataclass
import math
import numpy as np


def fk_2r(q, lengths=(1.0, 0.8)):
    q = np.asarray(q, dtype=float)
    L1, L2 = lengths
    if q.shape != (2,) or not np.all(np.isfinite(q)) or min(L1, L2) <= 0:
        raise ValueError("Expected two finite joint angles and positive link lengths")
    q1, q2 = q
    return np.array([L1*np.cos(q1)+L2*np.cos(q1+q2),
                     L1*np.sin(q1)+L2*np.sin(q1+q2)])


def jacobian_2r(q, lengths=(1.0, 0.8)):
    q1, q2 = np.asarray(q, dtype=float)
    L1, L2 = lengths
    return np.array([
        [-L1*np.sin(q1)-L2*np.sin(q1+q2), -L2*np.sin(q1+q2)],
        [ L1*np.cos(q1)+L2*np.cos(q1+q2),  L2*np.cos(q1+q2)],
    ])


def finite_difference_jacobian(function, q, step=1e-6):
    q = np.asarray(q, dtype=float)
    if q.ndim != 1 or not np.all(np.isfinite(q)) or step <= 0:
        raise ValueError("q must be a finite vector and step positive")
    y = np.asarray(function(q), dtype=float)
    if y.ndim != 1 or not np.all(np.isfinite(y)):
        raise ValueError("function must return a finite vector")
    J = np.empty((y.size, q.size))
    for j in range(q.size):
        d = np.zeros_like(q)
        d[j] = step
        J[:, j] = (np.asarray(function(q+d))-np.asarray(function(q-d)))/(2*step)
    return J


def damped_least_squares_ik(target, seed, lengths=(1.0, 0.8), damping=0.05,
                            tolerance=1e-8, max_iterations=300, max_step=0.2):
    target, q = np.asarray(target, float), np.asarray(seed, float).copy()
    if target.shape != (2,) or q.shape != (2,) or not np.all(np.isfinite(target)) or not np.all(np.isfinite(q)):
        raise ValueError("target and seed must be finite 2D vectors")
    if damping <= 0 or tolerance <= 0 or max_iterations < 1 or max_step <= 0:
        raise ValueError("damping, tolerance, iterations, and max_step must be positive")
    for iteration in range(max_iterations+1):
        error = target-fk_2r(q, lengths)
        residual = float(np.linalg.norm(error))
        if residual <= tolerance:
            return {"success": True, "q": q, "residual": residual, "iterations": iteration}
        if iteration == max_iterations:
            break
        J = jacobian_2r(q, lengths)
        dq = J.T @ np.linalg.solve(J@J.T+damping**2*np.eye(2), error)
        norm = float(np.linalg.norm(dq))
        if norm > max_step:
            dq *= max_step/norm
        q += dq
    return {"success": False, "q": q, "residual": float(np.linalg.norm(target-fk_2r(q, lengths))),
            "iterations": max_iterations}


def manipulability(q, lengths=(1.0, 0.8)):
    J = jacobian_2r(q, lengths)
    return float(np.sqrt(max(0.0, np.linalg.det(J@J.T))))


def trapezoidal_profile(distance, max_velocity, acceleration, samples=201):
    if not all(np.isfinite([distance, max_velocity, acceleration])) or distance <= 0 or max_velocity <= 0 or acceleration <= 0 or samples < 3:
        raise ValueError("distance, velocity, acceleration and samples must be positive")
    t_acc_limit = max_velocity/acceleration
    t_acc = min(t_acc_limit, math.sqrt(distance/acceleration))
    peak_velocity = acceleration*t_acc
    t_cruise = max(0.0, (distance-acceleration*t_acc*t_acc)/peak_velocity)
    total = 2*t_acc+t_cruise
    t = np.linspace(0.0, total, samples)
    s = np.empty_like(t)
    v = np.empty_like(t)
    a = np.empty_like(t)
    for i, ti in enumerate(t):
        if ti < t_acc:
            s[i], v[i], a[i] = 0.5*acceleration*ti**2, acceleration*ti, acceleration
        elif ti <= t_acc+t_cruise:
            s[i] = 0.5*acceleration*t_acc**2+peak_velocity*(ti-t_acc)
            v[i], a[i] = peak_velocity, 0.0
        else:
            tau = ti-t_acc-t_cruise
            s[i] = 0.5*acceleration*t_acc**2+peak_velocity*t_cruise+peak_velocity*tau-0.5*acceleration*tau**2
            v[i], a[i] = peak_velocity-acceleration*tau, -acceleration
    s[-1], v[-1], a[-1] = distance, 0.0, -acceleration
    return {"time": t, "position": s, "velocity": v, "acceleration": a,
            "acceleration_time": t_acc, "cruise_time": t_cruise, "duration": total}


def quintic_coefficients(q0, qf, v0, vf, a0, af, duration):
    values = [q0, qf, v0, vf, a0, af, duration]
    if not np.all(np.isfinite(values)) or duration <= 0:
        raise ValueError("Boundary values must be finite and duration positive")
    T = duration
    A = np.array([[T**3, T**4, T**5],
                  [3*T**2, 4*T**3, 5*T**4],
                  [6*T, 12*T**2, 20*T**3]], dtype=float)
    b = np.array([qf-q0-v0*T-0.5*a0*T**2,
                  vf-v0-a0*T, af-a0], dtype=float)
    c3, c4, c5 = np.linalg.solve(A, b)
    return np.array([q0, v0, 0.5*a0, c3, c4, c5])


def evaluate_polynomial_trajectory(coefficients, time):
    c = np.asarray(coefficients, float)
    if c.shape != (6,) or not np.all(np.isfinite(c)) or not np.all(np.isfinite(time)):
        raise ValueError("Expected six finite coefficients and finite time values")
    t = np.asarray(time, float)
    position = sum(c[i]*t**i for i in range(6))
    velocity = sum(i*c[i]*t**(i-1) for i in range(1, 6))
    acceleration = sum(i*(i-1)*c[i]*t**(i-2) for i in range(2, 6))
    return position, velocity, acceleration


def point_segment_distance(point, start, end):
    p, a, b = map(lambda x: np.asarray(x, float), (point, start, end))
    if p.shape != (2,) or a.shape != (2,) or b.shape != (2,):
        raise ValueError("Expected 2D points")
    d = b-a
    denom = float(d@d)
    u = 0.0 if denom == 0 else float(np.clip((p-a)@d/denom, 0.0, 1.0))
    return float(np.linalg.norm(p-(a+u*d)))


def segment_intersects_circle(start, end, center, radius, clearance=0.0):
    if radius < 0 or clearance < 0:
        raise ValueError("radius and clearance must be nonnegative")
    return point_segment_distance(center, start, end) <= radius+clearance


def rrt_2d(start, goal, bounds, obstacles, step_size=0.25, goal_bias=0.1,
           max_iterations=5000, goal_threshold=0.25, clearance=0.0, seed=0):
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    (xmin, xmax), (ymin, ymax) = bounds
    if start.shape != (2,) or goal.shape != (2,) or not np.all(np.isfinite([*start, *goal])):
        raise ValueError("start and goal must be finite 2D points")
    if xmin >= xmax or ymin >= ymax or step_size <= 0 or not 0 <= goal_bias <= 1 or max_iterations < 1:
        raise ValueError("Invalid bounds or RRT parameters")
    circles = [(np.asarray(c, float), float(r)) for c, r in obstacles]
    def valid(p):
        return xmin <= p[0] <= xmax and ymin <= p[1] <= ymax and all(
            np.linalg.norm(p-c) > r+clearance for c, r in circles)
    def edge_free(a, b):
        return all(not segment_intersects_circle(a, b, c, r, clearance) for c, r in circles)
    if not valid(start) or not valid(goal):
        raise ValueError("Start and goal must be collision-free and within bounds")
    rng = np.random.default_rng(seed)
    nodes, parents = [start], [-1]
    for _ in range(max_iterations):
        sample = goal if rng.random() < goal_bias else np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])
        nearest = min(range(len(nodes)), key=lambda i: float(np.linalg.norm(nodes[i]-sample)))
        delta = sample-nodes[nearest]
        norm = float(np.linalg.norm(delta))
        if norm < 1e-12:
            continue
        new = nodes[nearest]+delta*min(step_size, norm)/norm
        if not valid(new) or not edge_free(nodes[nearest], new):
            continue
        nodes.append(new)
        parents.append(nearest)
        idx = len(nodes)-1
        if np.linalg.norm(new-goal) <= goal_threshold and edge_free(new, goal):
            nodes.append(goal.copy())
            parents.append(idx)
            path, k = [], len(nodes)-1
            while k != -1:
                path.append(nodes[k])
                k = parents[k]
            return np.asarray(path[::-1])
    return None


def rigid_transform_kabsch(source, target):
    P, Q = np.asarray(source, float), np.asarray(target, float)
    if P.ndim != 2 or P.shape[1] != 3 or Q.shape != P.shape or P.shape[0] < 3:
        raise ValueError("source and target must be matching Nx3 arrays, N>=3")
    if not np.all(np.isfinite(P)) or not np.all(np.isfinite(Q)):
        raise ValueError("Point sets must be finite")
    pbar, qbar = P.mean(axis=0), Q.mean(axis=0)
    H = (P-pbar).T@(Q-qbar)
    U, _, Vt = np.linalg.svd(H)
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(Vt.T@U.T)
    R = Vt.T@correction@U.T
    t = qbar-R@pbar
    fitted = (R@P.T).T+t
    rms = float(np.sqrt(np.mean(np.sum((fitted-Q)**2, axis=1))))
    return R, t, rms


@dataclass
class ScalarKalman:
    estimate: float
    variance: float
    process_variance: float
    measurement_variance: float

    def __post_init__(self):
        if not np.all(np.isfinite([self.estimate, self.variance, self.process_variance, self.measurement_variance])):
            raise ValueError("Kalman parameters must be finite")
        if self.variance < 0 or self.process_variance < 0 or self.measurement_variance <= 0:
            raise ValueError("Variances must be nonnegative and measurement variance positive")

    def update(self, measurement):
        if not np.isfinite(measurement):
            raise ValueError("measurement must be finite")
        predicted_variance = self.variance+self.process_variance
        gain = predicted_variance/(predicted_variance+self.measurement_variance)
        innovation = measurement-self.estimate
        self.estimate += gain*innovation
        self.variance = (1-gain)*predicted_variance
        return {"estimate": self.estimate, "variance": self.variance,
                "gain": gain, "innovation": innovation}


@dataclass
class FilteredPID:
    kp: float
    ki: float
    kd: float
    output_min: float = -float("inf")
    output_max: float = float("inf")
    integral_limit: float = 10.0
    derivative_alpha: float = 0.2
    integral: float = 0.0
    filtered_derivative: float = 0.0
    previous_measurement: float | None = None

    def update(self, setpoint, measurement, dt):
        if dt <= 0 or not np.isfinite(dt) or self.output_min >= self.output_max or not 0 <= self.derivative_alpha <= 1:
            raise ValueError("Invalid PID timing or limits")
        error = setpoint-measurement
        raw_d = 0.0 if self.previous_measurement is None else -(measurement-self.previous_measurement)/dt
        self.filtered_derivative = (1-self.derivative_alpha)*self.filtered_derivative+self.derivative_alpha*raw_d
        self.previous_measurement = measurement
        proposed_integral = float(np.clip(self.integral+error*dt, -self.integral_limit, self.integral_limit))
        raw = self.kp*error+self.ki*proposed_integral+self.kd*self.filtered_derivative
        output = float(np.clip(raw, self.output_min, self.output_max))
        saturated_high = raw > self.output_max and error > 0
        saturated_low = raw < self.output_min and error < 0
        if not (saturated_high or saturated_low):
            self.integral = proposed_integral
        raw = self.kp*error+self.ki*self.integral+self.kd*self.filtered_derivative
        return float(np.clip(raw, self.output_min, self.output_max))


def demo():
    target = np.array([1.0, 0.8])
    result = damped_least_squares_ik(target, [0.2, 0.4])
    print("DLS IK:", result)
    print("Manipulability:", manipulability(result["q"]))
    profile = trapezoidal_profile(1.0, 0.6, 1.2)
    print("Trapezoid duration:", profile["duration"], "final position:", profile["position"][-1])
    coeff = quintic_coefficients(0, 1, 0, 0, 0, 0, 2)
    print("Quintic endpoint states:", evaluate_polynomial_trajectory(coeff, np.array([0., 2.])))
    path = rrt_2d([0.1, 0.1], [0.9, 0.9], ((0, 1), (0, 1)), [([0.5, 0.5], 0.18)], seed=7)
    print("RRT found path:", path is not None, "waypoints:", None if path is None else len(path))
    print("Kalman update:", ScalarKalman(0, 1, 0.01, 0.1).update(1.0))


if __name__ == "__main__":
    demo()
