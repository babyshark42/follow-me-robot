"""LQR steering along the breadcrumb trail (no ROS here).

Speed is left to the P follower's caps (distance, curvature, braking,
caution); only the turn rate comes from LQR.

Error model about the closest point of the trail (cart frame):
    e_lat'  = v * sin(e_head)  ~  v * e_head
    e_head' = w - v * kappa
Discrete, dt = control period, with u = w - v*kappa (the trail's own turn
rate is fed forward):
    x[k+1] = A(v) x[k] + B u[k],  A = [[1, v dt], [0, 1]],  B = [[0], [dt]]
    J = sum x' Q x + u' R u,  Q = diag(q_lat, q_head)
The gain K(v) comes from the discrete Riccati equation, solved once for a
grid of speeds and interpolated (the model changes with v; at v = 0 the
sideways error cannot be steered at all, so the grid starts at V_MIN).
    w = v * kappa - K(v) [e_lat, e_head]
"""

import math

import numpy as np
from scipy.linalg import solve_discrete_are

from smart_cart_behaviour.mpc_tracker import TrailPath

V_MIN = 0.1
V_GRID = np.linspace(V_MIN, 0.8, 15)
KAPPA_MAX = 2.0           # 1/m, crumb noise can make the trail look sharper


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def lqr_gain(v, dt, q_lat, q_head, r):
    """Return the LQR gain K (1x2) for speed v."""
    A = np.array([[1.0, v * dt], [0.0, 1.0]])
    B = np.array([[0.0], [dt]])
    Q = np.diag([q_lat, q_head])
    R = np.array([[r]])
    P = solve_discrete_are(A, B, Q, R)
    return np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)


class LqrSteering:
    """Gain-scheduled LQR on the lateral and heading error to the trail."""

    def __init__(self, dt=0.05, q_lat=4.0, q_head=1.0, r=1.0):
        self.dt = dt
        self.gains = np.array([lqr_gain(v, dt, q_lat, q_head, r)[0] for v in V_GRID])
        self.last = {}

    def gain(self, v):
        v = min(max(v, V_GRID[0]), V_GRID[-1])
        return np.array([np.interp(v, V_GRID, self.gains[:, j]) for j in range(2)])

    @staticmethod
    def errors(points):
        """(e_lat, e_head, s) of the cart (origin, facing +x) to the trail.

        points: trail in the cart frame, without the cart itself
        (crumbs ..., user). The closest segment is used; before the first
        crumb its line is extended, so a cart beside the trail start gets
        its real sideways offset.
        """
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        if len(pts) == 1:
            return 0.0, _wrap(-math.atan2(pts[0, 1], pts[0, 0])), 0.0
        best = None
        cum = 0.0
        for i in range(len(pts) - 1):
            a, b = pts[i], pts[i + 1]
            seg = b - a
            length = float(np.linalg.norm(seg))
            if length < 1e-6:
                continue
            t = seg / length
            along = float(-a @ t)                      # origin projected on the line
            clamp = min(max(along, 0.0 if i > 0 else -np.inf), length)
            dist = float(np.linalg.norm(a + clamp * t))
            if best is None or dist < best[0]:
                lat = float(t[0] * (0 - a[1]) - t[1] * (0 - a[0]))   # left of the line +
                best = (dist, lat, math.atan2(t[1], t[0]), cum + max(clamp, 0.0))
            cum += length
        if best is None:
            return 0.0, _wrap(-math.atan2(pts[-1, 1], pts[-1, 0])), 0.0
        _, e_lat, theta, s = best
        return e_lat, _wrap(0.0 - theta), s

    def command(self, points, v):
        """Turn rate for forward speed v along the trail `points` (cart frame)."""
        e_lat, e_head, s = self.errors(points)
        path = TrailPath(points)
        kappa = 0.0
        if len(points) >= 3:
            kappa = max(-KAPPA_MAX, min(KAPPA_MAX, path.curvature(s)))
        k = self.gain(v)
        w = v * kappa - float(k @ np.array([e_lat, e_head]))
        self.last = {'e_lat': e_lat, 'e_head': e_head, 'kappa': kappa,
                     'k_lat': float(k[0]), 'k_head': float(k[1])}
        return w
