"""Model predictive trail tracking for the breadcrumb follower (no ROS here).

The breadcrumb trail (cart -> crumbs -> user) is a reference path the user
has already walked, so the controller does not have to guess where the user
goes next: it plans the next HORIZON steps along that trail.

Model (cart frame, linearised about the reference point s_k on the trail)
    e_lat[k+1]  = e_lat[k] + dt * v_ref[k] * e_head[k]
    e_head[k+1] = e_head[k] + dt * w[k] - (theta[k+1] - theta[k])
e_lat = sideways offset from the trail (left +), e_head = cart heading minus
trail heading theta. Inputs u = [v, w].

QP over x[1..N], u[0..N-1] and slacks s[1..N]
    min  sum w_lat e_lat^2 + w_head e_head^2            (terminal x3)
       + sum w_v (v - v_ref)^2 + w_w (w - w_ref)^2
       + sum w_dv dv^2 + w_dw dw^2 + w_slack (s^2 + s)
    s.t. 0 <= v[k] <= v_cap[k]           speed caps along the trail
         |w[k]| <= W_MAX
         v[k] - v[k-1] <= ACCEL * dt     (braking is not limited)
         |w[k] - w[k-1]| <= ALPHA * dt
         right[k] - s[k] <= e_lat[k] <= left[k] + s[k],  s >= 0
left/right come from shelf hits beside the reference point: the cart body
(half width + margin) must stay clear of them. They are soft so the QP is
always feasible.
"""

import math
import time

import numpy as np
import osqp
from scipy import sparse


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class TrailPath:
    """Arc-length lookup on a polyline [(x, y), ...] in the cart frame."""

    def __init__(self, points):
        self.pts = np.asarray(points, dtype=float).reshape(-1, 2)
        seg = np.linalg.norm(np.diff(self.pts, axis=0), axis=1)
        self.cum = np.concatenate(([0.0], np.cumsum(seg)))
        self.length = float(self.cum[-1])

    def point(self, s):
        if len(self.pts) == 1 or s <= 0.0:
            return self.pts[0].copy()
        if s >= self.length:
            return self.pts[-1].copy()
        i = int(np.searchsorted(self.cum, s, side='right')) - 1
        i = min(i, len(self.pts) - 2)
        seg = self.cum[i + 1] - self.cum[i]
        t = 0.0 if seg <= 0.0 else (s - self.cum[i]) / seg
        return self.pts[i] + t * (self.pts[i + 1] - self.pts[i])

    def heading(self, s, ds=0.15):
        if self.length <= 1e-6:
            return 0.0
        a = self.point(max(0.0, min(s, self.length) - ds))
        b = self.point(min(self.length, max(s, 0.0) + ds))
        if np.linalg.norm(b - a) < 1e-6:
            return 0.0
        return math.atan2(b[1] - a[1], b[0] - a[0])

    def curvature(self, s, ds=0.2):
        if self.length <= 2.0 * ds:
            return 0.0
        s = min(max(s, ds), self.length - ds)
        return _wrap(self.heading(s + ds, ds / 2) - self.heading(s - ds, ds / 2)) / (2 * ds)


class MpcTracker:
    """Tracks a trail with a linear time-varying MPC solved by OSQP."""

    def __init__(self, dt=0.1, horizon=20, v_max=0.8, w_max=1.2,
                 accel=1.0, alpha=2.0, half_width=0.29, keep=0.12,
                 body_half_len=0.40, w_lat=6.0, w_head=1.0, w_v=2.0,
                 w_w=0.05, w_dv=0.5, w_dw=0.3, w_slack=2000.0, min_ref_speed=0.05):
        self.dt, self.N = dt, horizon
        self.v_max, self.w_max = v_max, w_max
        self.accel, self.alpha = accel, alpha
        self.half_width, self.keep, self.body_half_len = half_width, keep, body_half_len
        self.w_lat, self.w_head, self.w_v, self.w_w = w_lat, w_head, w_v, w_w
        self.w_dv, self.w_dw, self.w_slack = w_dv, w_dw, w_slack
        self.min_ref_speed = min_ref_speed
        self._prev_z = None
        self.last_info = {}

    # ── Reference along the trail ────────────────────────────────────────

    def reference(self, path, speed_cap, heading_scale=1.0):
        """Step the reference along the trail at the capped speed.

        speed_cap(s, kappa) -> m/s is the caller's cap at arc length s.
        Returns s, theta, v_ref, v_cap (s/theta have N+1 entries).
        """
        n = self.N
        s = np.zeros(n + 1)
        theta = np.zeros(n + 1)
        v_cap = np.zeros(n)
        theta[0] = path.heading(0.0)
        for k in range(n):
            cap = max(0.0, min(self.v_max, speed_cap(s[k], path.curvature(s[k]))))
            v_cap[k] = cap
            s[k + 1] = min(path.length, s[k] + max(cap * heading_scale,
                                                   self.min_ref_speed) * self.dt)
            theta[k + 1] = theta[k] + _wrap(path.heading(s[k + 1]) - theta[k])
        return s, theta, v_cap * heading_scale, v_cap

    def corridor(self, path, s, theta, obstacles):
        """(left, right) bound on e_lat per step from shelf hits beside the
        reference point; +-inf where nothing is beside it."""
        n = self.N
        left = np.full(n, np.inf)
        right = np.full(n, -np.inf)
        if obstacles is None or len(obstacles) == 0:
            return left, right
        obs = np.asarray(obstacles, dtype=float).reshape(-1, 2)
        clear = self.half_width + self.keep
        for k in range(1, n + 1):
            p = path.point(s[k])
            t = np.array([math.cos(theta[k]), math.sin(theta[k])])
            nrm = np.array([-t[1], t[0]])
            d = obs - p
            along = d @ t
            lat = d @ nrm
            near = np.abs(along) <= self.body_half_len
            lp = lat[near & (lat > 0.0)]
            rn = lat[near & (lat < 0.0)]
            if len(lp):
                left[k - 1] = float(lp.min()) - clear
            if len(rn):
                right[k - 1] = float(rn.max()) + clear
        return left, right

    # ── QP ───────────────────────────────────────────────────────────────

    def solve(self, points, speed_cap, obstacles=None, u_prev=(0.0, 0.0)):
        """First command (v, w) of the optimal plan, or None if OSQP fails.

        points: trail polyline in the cart frame, starting at the cart.
        """
        t0 = time.perf_counter()
        path = TrailPath(points)
        n, dt = self.N, self.dt
        theta0 = path.heading(0.0)
        e_head0 = _wrap(0.0 - theta0)
        scale = max(0.0, math.cos(e_head0))
        s, theta, v_ref, v_cap = self.reference(path, speed_cap, scale)
        left, right = self.corridor(path, s, theta, obstacles)
        x0 = np.array([0.0, e_head0])
        w_ref = np.diff(theta) / dt

        nx, nu = 2 * n, 2 * n
        ix = lambda k, j: 2 * (k - 1) + j          # noqa: E731  x[k], k = 1..N
        iu = lambda k, j: nx + 2 * k + j           # noqa: E731  u[k], k = 0..N-1
        isl = lambda k: nx + nu + (k - 1)          # noqa: E731  slack[k], k = 1..N
        nz = nx + nu + n

        # Cost
        diag = np.zeros(nz)
        q = np.zeros(nz)
        for k in range(1, n + 1):
            f = 3.0 if k == n else 1.0
            diag[ix(k, 0)] = f * self.w_lat
            diag[ix(k, 1)] = f * self.w_head
            diag[isl(k)] = self.w_slack
            q[isl(k)] = self.w_slack
        for k in range(n):
            diag[iu(k, 0)] = self.w_v
            diag[iu(k, 1)] = self.w_w
            q[iu(k, 0)] = -self.w_v * v_ref[k]
            q[iu(k, 1)] = -self.w_w * w_ref[k]
        P = sparse.lil_matrix((nz, nz))
        P.setdiag(diag)
        # Input-rate penalties: w (u_k - u_{k-1})^2, u_{-1} = u_prev
        for j, w in ((0, self.w_dv), (1, self.w_dw)):
            for k in range(n):
                P[iu(k, j), iu(k, j)] += w
                if k > 0:
                    P[iu(k - 1, j), iu(k - 1, j)] += w
                    P[iu(k, j), iu(k - 1, j)] -= w
                    P[iu(k - 1, j), iu(k, j)] -= w
                else:
                    q[iu(0, j)] -= w * u_prev[j]
        P = sparse.triu(P.tocsc() * 2.0, format='csc')
        q = q * 2.0

        rows, lo, hi = [], [], []

        def row(entries, lb, ub):
            rows.append(entries)
            lo.append(lb)
            hi.append(ub)

        # Dynamics
        for k in range(n):
            vr = max(v_ref[k], self.min_ref_speed)
            dth = theta[k + 1] - theta[k]
            # e_lat[k+1] - e_lat[k] - dt vr e_head[k] = 0
            ent = [(ix(k + 1, 0), 1.0)]
            if k == 0:
                c = x0[0] + dt * vr * x0[1]
            else:
                ent += [(ix(k, 0), -1.0), (ix(k, 1), -dt * vr)]
                c = 0.0
            row(ent, c, c)
            # e_head[k+1] - e_head[k] - dt w[k] = -dth
            ent = [(ix(k + 1, 1), 1.0), (iu(k, 1), -dt)]
            if k == 0:
                c = x0[1] - dth
            else:
                ent.append((ix(k, 1), -1.0))
                c = -dth
            row(ent, c, c)
        # Input bounds and rates
        inf = np.inf
        for k in range(n):
            row([(iu(k, 0), 1.0)], 0.0, v_cap[k])
            row([(iu(k, 1), 1.0)], -self.w_max, self.w_max)
            if k == 0:
                row([(iu(0, 0), 1.0)], -inf, u_prev[0] + self.accel * dt)
                row([(iu(0, 1), 1.0)], u_prev[1] - self.alpha * dt, u_prev[1] + self.alpha * dt)
            else:
                row([(iu(k, 0), 1.0), (iu(k - 1, 0), -1.0)], -inf, self.accel * dt)
                row([(iu(k, 1), 1.0), (iu(k - 1, 1), -1.0)],
                    -self.alpha * dt, self.alpha * dt)
        # Soft corridor
        for k in range(1, n + 1):
            row([(isl(k), 1.0)], 0.0, inf)
            if np.isfinite(left[k - 1]):
                row([(ix(k, 0), 1.0), (isl(k), -1.0)], -inf, left[k - 1])
            if np.isfinite(right[k - 1]):
                row([(ix(k, 0), 1.0), (isl(k), 1.0)], right[k - 1], inf)

        data, ri, ci = [], [], []
        for r, ent in enumerate(rows):
            for c, v in ent:
                ri.append(r)
                ci.append(c)
                data.append(v)
        A = sparse.csc_matrix((data, (ri, ci)), shape=(len(rows), nz))
        lo, hi = np.array(lo), np.array(hi)

        z, status = self._run(P, q, A, lo, hi, warm=True)
        if z is None:
            z, status = self._run(P, q, A, lo, hi, warm=False)
        solve_ms = (time.perf_counter() - t0) * 1e3
        self.last_info = {'status': status, 'solve_ms': solve_ms, 'v_cap': v_cap,
                          'left': left, 'right': right, 's': s, 'theta': theta}
        if z is None:
            self._prev_z = None
            return None
        self.last_info.update({
            'e_lat': z[0:nx:2], 'e_head': z[1:nx:2], 'v': z[nx:nx + nu:2],
            'w': z[nx + 1:nx + nu:2], 'slack': z[nx + nu:]})
        # Shift the plan one step for the next warm start
        shifted = z.copy()
        shifted[:nx - 2] = z[2:nx]
        shifted[nx:nx + nu - 2] = z[nx + 2:nx + nu]
        shifted[nx + nu:nz - 1] = z[nx + nu + 1:]
        self._prev_z = shifted
        v = float(np.clip(z[iu(0, 0)], 0.0, self.v_max))
        w = float(np.clip(z[iu(0, 1)], -self.w_max, self.w_max))
        return v, w

    def _run(self, P, q, A, lo, hi, warm):
        prob = osqp.OSQP()
        prob.setup(P, q, A, lo, hi, verbose=False, polishing=True,
                   eps_abs=1e-4, eps_rel=1e-4, max_iter=4000)
        if warm and self._prev_z is not None and len(self._prev_z) == P.shape[0]:
            prob.warm_start(x=self._prev_z)
        res = prob.solve(raise_error=False)
        status = str(res.info.status)
        if status not in ('solved', 'solved inaccurate') or res.x is None:
            return None, status
        return np.asarray(res.x), status
