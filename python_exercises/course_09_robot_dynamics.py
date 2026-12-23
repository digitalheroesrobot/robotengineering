"""Course 16: planar 2R robot dynamics and control, NumPy only.
Offline educational code; not a physical robot controller.
Units: radians, metres, kg, seconds, N*m.
"""
import numpy as np

DEFAULT_PARAMS = {
    "l1": 1.0, "l2": 0.9, "m1": 2.0, "r1": 0.5, "I1": 0.12,
    "m2": 1.5, "r2": 0.45, "I2": 0.08, "g": 9.81,
}


def _vec2(x, name):
    x = np.asarray(x, dtype=float)
    if x.shape != (2,) or not np.all(np.isfinite(x)):
        raise ValueError(f"{name} must be a finite 2-vector")
    return x


def validate_parameters(p):
    required = ("l1", "l2", "m1", "r1", "I1", "m2", "r2", "I2", "g")
    if any(key not in p for key in required):
        raise ValueError("Missing dynamic parameter")
    if not all(np.isfinite(p[key]) for key in required):
        raise ValueError("Parameters must be finite")
    if any(p[key] <= 0 for key in ("l1", "l2", "m1", "r1", "I1", "m2", "r2", "I2")):
        raise ValueError("Lengths, masses, and inertias must be positive")
    if p["r1"] > p["l1"] or p["r2"] > p["l2"] or p["g"] < 0:
        raise ValueError("COM distances or gravity are invalid")


def mass_matrix(q, p=DEFAULT_PARAMS):
    validate_parameters(p)
    q = _vec2(q, "q")
    l1, m1, r1, I1 = p["l1"], p["m1"], p["r1"], p["I1"]
    m2, r2, I2 = p["m2"], p["r2"], p["I2"]
    coupling = m2*l1*r2*np.cos(q[1])
    return np.array([
        [I1+I2+m1*r1**2+m2*(l1**2+r2**2)+2*coupling,
         I2+m2*r2**2+coupling],
        [I2+m2*r2**2+coupling, I2+m2*r2**2]
    ])


def coriolis_matrix(q, qd, p=DEFAULT_PARAMS):
    validate_parameters(p)
    q, qd = _vec2(q, "q"), _vec2(qd, "qd")
    h = p["m2"]*p["l1"]*p["r2"]*np.sin(q[1])
    q1d, q2d = qd
    return np.array([[-h*q2d, -h*(q1d+q2d)], [h*q1d, 0.0]])


def gravity_vector(q, p=DEFAULT_PARAMS):
    validate_parameters(p)
    q = _vec2(q, "q")
    q1, q2 = q
    g, m1, r1, m2, l1, r2 = (
        p["g"], p["m1"], p["r1"], p["m2"], p["l1"], p["r2"]
    )
    return np.array([
        (m1*r1+m2*l1)*g*np.cos(q1)+m2*r2*g*np.cos(q1+q2),
        m2*r2*g*np.cos(q1+q2)
    ])


def inverse_dynamics_lagrange(q, qd, qdd, p=DEFAULT_PARAMS):
    q, qd, qdd = _vec2(q, "q"), _vec2(qd, "qd"), _vec2(qdd, "qdd")
    return mass_matrix(q, p)@qdd+coriolis_matrix(q, qd, p)@qd+gravity_vector(q, p)


def forward_dynamics(q, qd, tau, p=DEFAULT_PARAMS):
    q, qd, tau = _vec2(q, "q"), _vec2(qd, "qd"), _vec2(tau, "tau")
    rhs = tau-coriolis_matrix(q, qd, p)@qd-gravity_vector(q, p)
    return np.linalg.solve(mass_matrix(q, p), rhs)


def _cross2(a, b):
    return float(a[0]*b[1]-a[1]*b[0])


def _radial_acceleration(length, angle, omega, alpha):
    return length*np.array([
        -np.sin(angle)*alpha-np.cos(angle)*omega**2,
         np.cos(angle)*alpha-np.sin(angle)*omega**2
    ])


def inverse_dynamics_newton_euler_2r(q, qd, qdd, p=DEFAULT_PARAMS):
    """Planar 2R force/moment balance; gravity acts in negative Y."""
    validate_parameters(p)
    q, qd, qdd = _vec2(q, "q"), _vec2(qd, "qd"), _vec2(qdd, "qdd")
    q1, q2 = q
    q1d, q2d = qd
    q1dd, q2dd = qdd
    l1, m1, r1, I1 = p["l1"], p["m1"], p["r1"], p["I1"]
    m2, r2, I2, g = p["m2"], p["r2"], p["I2"], p["g"]
    theta2, omega2, alpha2 = q1+q2, q1d+q2d, q1dd+q2dd

    a1 = _radial_acceleration(r1, q1, q1d, q1dd)
    a_joint2 = _radial_acceleration(l1, q1, q1d, q1dd)
    a2 = a_joint2+_radial_acceleration(r2, theta2, omega2, alpha2)
    F1 = m1*(a1+np.array([0.0, g]))
    F2 = m2*(a2+np.array([0.0, g]))

    r_com1 = np.array([r1*np.cos(q1), r1*np.sin(q1)])
    r_joint2 = np.array([l1*np.cos(q1), l1*np.sin(q1)])
    r_com2 = r_joint2+np.array([r2*np.cos(theta2), r2*np.sin(theta2)])
    r_com2_joint2 = np.array([r2*np.cos(theta2), r2*np.sin(theta2)])

    tau1 = I1*q1dd+_cross2(r_com1, F1)+I2*alpha2+_cross2(r_com2, F2)
    tau2 = I2*alpha2+_cross2(r_com2_joint2, F2)
    return np.array([tau1, tau2])


def gravity_compensation(q, p=DEFAULT_PARAMS):
    return gravity_vector(q, p)


def computed_torque(q, qd, q_des, qd_des, qdd_des,
                    kp=(80.0, 60.0), kd=(18.0, 14.0), p=DEFAULT_PARAMS):
    q, qd, q_des, qd_des, qdd_des = (
        _vec2(q, "q"), _vec2(qd, "qd"), _vec2(q_des, "q_des"),
        _vec2(qd_des, "qd_des"), _vec2(qdd_des, "qdd_des")
    )
    kp, kd = _vec2(kp, "kp"), _vec2(kd, "kd")
    if np.any(kp <= 0) or np.any(kd <= 0):
        raise ValueError("Gains must be positive")
    virtual_acc = qdd_des+kd*(qd_des-qd)+kp*(q_des-q)
    return mass_matrix(q, p)@virtual_acc+coriolis_matrix(q, qd, p)@qd+gravity_vector(q, p)


def planar_jacobian(q, p=DEFAULT_PARAMS):
    q = _vec2(q, "q")
    q1, q2 = q
    l1, l2 = p["l1"], p["l2"]
    return np.array([
        [-l1*np.sin(q1)-l2*np.sin(q1+q2), -l2*np.sin(q1+q2)],
        [l1*np.cos(q1)+l2*np.cos(q1+q2), l2*np.cos(q1+q2)]
    ])


def operational_space_inertia(M, J):
    M, J = np.asarray(M, float), np.asarray(J, float)
    if M.ndim != 2 or M.shape[0] != M.shape[1] or J.ndim != 2 or J.shape[1] != M.shape[0]:
        raise ValueError("M must be square and J must have matching columns")
    if np.linalg.matrix_rank(J) < J.shape[0]:
        raise ValueError("Task Jacobian must have full row rank")
    return np.linalg.inv(J@np.linalg.solve(M, J.T))


def wrench_to_joint_torque(J, wrench):
    J, wrench = np.asarray(J, float), np.asarray(wrench, float)
    if J.ndim != 2 or wrench.shape != (J.shape[0],):
        raise ValueError("Wrench dimension must match Jacobian rows")
    return J.T@wrench


def identify_joint_drive_parameters(qd, qdd, tau):
    """Least-squares estimate [equivalent inertia, viscous friction, Coulomb friction]."""
    qd, qdd, tau = [np.asarray(v, float) for v in (qd, qdd, tau)]
    if qd.ndim != 1 or qdd.shape != qd.shape or tau.shape != qd.shape or qd.size < 3:
        raise ValueError("Inputs must be matching vectors with at least 3 samples")
    if not all(np.all(np.isfinite(v)) for v in (qd, qdd, tau)):
        raise ValueError("Identification data must be finite")
    Y = np.column_stack((qdd, qd, np.tanh(qd/1e-3)))
    if np.linalg.matrix_rank(Y) < 3:
        raise ValueError("Insufficient excitation: regressor is rank deficient")
    theta, _, _, _ = np.linalg.lstsq(Y, tau, rcond=None)
    return theta, float(np.sqrt(np.mean((tau-Y@theta)**2)))


def mpc_double_integrator_step(state, reference, dt=0.05, horizon=12,
                               q_weight=20.0, velocity_weight=2.0,
                               input_weight=0.2, max_acceleration=3.0,
                               iterations=300):
    """Bounded scalar double-integrator MPC using projected-gradient optimization."""
    x0, ref = np.asarray(state, float), np.asarray(reference, float)
    if x0.shape != (2,) or ref.shape != (2,) or not np.all(np.isfinite(x0)) or not np.all(np.isfinite(ref)):
        raise ValueError("state and reference must be finite [position, velocity]")
    if dt <= 0 or horizon < 1 or input_weight <= 0 or max_acceleration <= 0 or iterations < 1:
        raise ValueError("Invalid MPC parameters")
    A = np.array([[1.0, dt], [0.0, 1.0]])
    B = np.array([[0.5*dt*dt], [dt]])
    Q = np.diag([q_weight, velocity_weight])
    powers = [np.linalg.matrix_power(A, k) for k in range(horizon+1)]
    Sx = np.vstack([powers[k] for k in range(1, horizon+1)])
    Su = np.zeros((2*horizon, horizon))
    for k in range(horizon):
        for j in range(k+1):
            Su[2*k:2*k+2, j:j+1] = powers[k-j]@B
    target = np.tile(ref, horizon)-Sx@x0
    Qbar = np.kron(np.eye(horizon), Q)
    H = Su.T@Qbar@Su+input_weight*np.eye(horizon)
    f = -Su.T@Qbar@target
    lipschitz = float(np.linalg.eigvalsh(H)[-1])
    if lipschitz <= 0:
        raise ValueError("MPC Hessian must be positive definite")
    U = np.zeros(horizon)
    for _ in range(iterations):
        updated = np.clip(U-(H@U+f)/lipschitz, -max_acceleration, max_acceleration)
        if np.linalg.norm(updated-U) < 1e-10:
            U = updated
            break
        U = updated
    predicted = (Sx@x0+Su@U).reshape(horizon, 2)
    return float(U[0]), predicted, U


def simulate_computed_torque(q0, qd0, q_des, duration=2.0, dt=0.002, p=DEFAULT_PARAMS):
    q, qd, q_des = _vec2(q0, "q0").copy(), _vec2(qd0, "qd0").copy(), _vec2(q_des, "q_des")
    if duration <= 0 or dt <= 0:
        raise ValueError("duration and dt must be positive")
    count = int(round(duration/dt))
    history = []
    for step in range(count):
        tau = computed_torque(q, qd, q_des, [0, 0], [0, 0], p=p)
        qdd = forward_dynamics(q, qd, tau, p)
        qd += qdd*dt
        q += qd*dt
        if step % max(1, count//100) == 0:
            history.append((step*dt, q.copy(), qd.copy(), tau.copy()))
    return history


def demo():
    q, qd, qdd = np.array([0.4, -0.7]), np.array([0.2, -0.1]), np.array([0.5, 0.3])
    print("Lagrangian:", inverse_dynamics_lagrange(q, qd, qdd))
    print("Newton-Euler:", inverse_dynamics_newton_euler_2r(q, qd, qdd))
    print("Gravity compensation:", gravity_compensation(q))
    print("Operational-space inertia:", operational_space_inertia(mass_matrix(q), planar_jacobian(q)))
    print("Computed-torque final state:", simulate_computed_torque([0.2, -0.4], [0, 0], [0.5, -0.8])[-1][1])


if __name__ == "__main__":
    demo()
