"""Python 3.10.x reference lab for robotics fundamentals."""
import math
import numpy as np


def degrees_to_radians(degrees):
    value = float(degrees)
    if not math.isfinite(value):
        raise ValueError("angle must be finite")
    return math.radians(value)


def millimeters_to_meters(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("length must be finite")
    return value / 1000.0


def vector_dot(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    if a.ndim != 1 or b.shape != a.shape or not np.all(np.isfinite(a)) or not np.all(np.isfinite(b)):
        raise ValueError("expected finite vectors with equal one-dimensional shape")
    return float(np.dot(a, b))


def vector_cross(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    if a.shape != (3,) or b.shape != (3,) or not np.all(np.isfinite(a)) or not np.all(np.isfinite(b)):
        raise ValueError("cross product requires finite 3D vectors")
    return np.cross(a, b)


def rotation_x(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])


def rotation_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


def rotation_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def make_transform(rotation, translation):
    R, t = np.asarray(rotation, float), np.asarray(translation, float)
    if R.shape != (3, 3) or t.shape != (3,) or not np.all(np.isfinite(R)) or not np.all(np.isfinite(t)):
        raise ValueError("expected finite 3x3 rotation and 3D translation")
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-9) or not np.isclose(np.linalg.det(R), 1., atol=1e-9):
        raise ValueError("rotation must be proper and orthonormal")
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def invert_transform(T):
    T = np.asarray(T, float)
    if T.shape != (4, 4) or not np.all(np.isfinite(T)) or not np.allclose(T[3], [0, 0, 0, 1], atol=1e-10):
        raise ValueError("expected finite homogeneous 4x4 transform")
    R, t = T[:3, :3], T[:3, 3]
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-8) or not np.isclose(np.linalg.det(R), 1., atol=1e-8):
        raise ValueError("transform rotation must be proper and orthonormal")
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = R.T, -R.T @ t
    return out


def transform_point(T_A_B, point_B):
    T, p = np.asarray(T_A_B, float), np.asarray(point_B, float)
    if T.shape != (4, 4) or p.shape != (3,) or not np.all(np.isfinite(T)) or not np.all(np.isfinite(p)):
        raise ValueError("expected finite 4x4 transform and 3D point")
    return T[:3, :3] @ p + T[:3, 3]


def dh_transform(a, alpha, d, theta):
    """Standard DH: Rz(theta) @ Tz(d) @ Tx(a) @ Rx(alpha)."""
    if not np.all(np.isfinite([a, alpha, d, theta])):
        raise ValueError("DH parameters must be finite")
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st*ca, st*sa, a*ct],
                     [st, ct*ca, -ct*sa, a*st],
                     [0., sa, ca, d],
                     [0., 0., 0., 1.]])


def fk_2r(q, lengths):
    q, L = np.asarray(q, float), np.asarray(lengths, float)
    if q.shape != (2,) or L.shape != (2,) or not np.all(np.isfinite(q)) or not np.all(np.isfinite(L)) or np.any(L <= 0):
        raise ValueError("expected two finite angles and two positive link lengths")
    q1, q2 = q
    l1, l2 = L
    return np.array([l1*math.cos(q1)+l2*math.cos(q1+q2),
                     l1*math.sin(q1)+l2*math.sin(q1+q2)])


def ik_2r(target, lengths):
    target, L = np.asarray(target, float), np.asarray(lengths, float)
    if target.shape != (2,) or L.shape != (2,) or not np.all(np.isfinite(target)) or not np.all(np.isfinite(L)) or np.any(L <= 0):
        raise ValueError("expected finite 2D target and positive link lengths")
    x, y = target
    l1, l2 = L
    c2 = (x*x+y*y-l1*l1-l2*l2)/(2*l1*l2)
    if c2 < -1-1e-10 or c2 > 1+1e-10:
        raise ValueError("target unreachable")
    c2 = float(np.clip(c2, -1, 1))
    s_abs = math.sqrt(max(0., 1-c2*c2))
    solutions = []
    for s2 in (s_abs, -s_abs):
        q2 = math.atan2(s2, c2)
        q1 = math.atan2(y, x)-math.atan2(l2*s2, l1+l2*c2)
        candidate = np.array([q1, q2])
        if not any(np.allclose(candidate, old, atol=1e-10) for old in solutions):
            solutions.append(candidate)
    return solutions


def jacobian_2r(q, lengths):
    q, L = np.asarray(q, float), np.asarray(lengths, float)
    if q.shape != (2,) or L.shape != (2,) or not np.all(np.isfinite(q)) or not np.all(np.isfinite(L)) or np.any(L <= 0):
        raise ValueError("expected finite two-joint state and positive link lengths")
    q1, q2 = q
    l1, l2 = L
    return np.array([[-l1*math.sin(q1)-l2*math.sin(q1+q2), -l2*math.sin(q1+q2)],
                     [l1*math.cos(q1)+l2*math.cos(q1+q2), l2*math.cos(q1+q2)]])


def quintic_trajectory(start, finish, duration, samples=101):
    if not np.all(np.isfinite([start, finish, duration])) or duration <= 0 or samples < 2:
        raise ValueError("finite endpoints, positive duration, and at least two samples required")
    t = np.linspace(0., duration, int(samples))
    u = t/duration
    s = 10*u**3-15*u**4+6*u**5
    ds = (30*u**2-60*u**3+30*u**4)/duration
    dds = (60*u-180*u**2+120*u**3)/duration**2
    delta = finish-start
    return t, start+delta*s, delta*ds, delta*dds


def demo():
    a, b = [1., 2., 0.], [0., 1., 3.]
    print("dot:", vector_dot(a, b), "cross:", vector_cross(a, b))
    q, lengths = np.deg2rad([30., 60.]), [1., .8]
    target = fk_2r(q, lengths)
    print("2R FK target (m):", target)
    for solution in ik_2r(target, lengths):
        print("IK (rad):", solution, "FK residual:", np.linalg.norm(fk_2r(solution, lengths)-target))
    print("Jacobian:\\n", jacobian_2r(q, lengths))
    T = make_transform(rotation_z(math.pi/2), [1., 0., 0.])
    print("transformed point:", transform_point(T, [.1, .2, .3]))
    print("standard DH sample:\\n", dh_transform(.4, math.pi/2, .2, math.pi/4))


if __name__ == "__main__":
    demo()
