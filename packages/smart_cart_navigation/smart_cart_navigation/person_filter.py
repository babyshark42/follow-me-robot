"""UWB anchor geometry and the Kalman filters for the user's position."""

import numpy as np


# UWB anchor positions on the cart (base_link, metres) - shared by the
# simulator and both followers so all use the same geometry
ANCHORS = np.array([
    [ 0.32,  0.23],   # A0 front-left
    [ 0.32, -0.23],   # A1 front-right
    [-0.32,  0.23],   # A2 rear-left
    [-0.32, -0.23],   # A3 rear-right
])


class Kalman2D:
    """Random-walk filter: state [x, y], the user is assumed to stay put."""

    def __init__(self):
        self.x = np.zeros((2, 1))
        self.P = np.eye(2) * 1000        # uncertainty (start high)
        self.Q = np.eye(2) * 0.05        # process noise per update
        # Measurement noise: variance [m^2] of the trilaterated position,
        # not of a single range (ranges have sigma 0.08 m, but the short
        # 0.64 x 0.46 m anchor baseline spreads that to ~0.3 m sideways at 3 m)
        self.R = np.eye(2) * 0.3
        self.H = np.eye(2)

    def update(self, z, dt=None):
        """One predict + correct step with measurement z = [x, y].

        dt is ignored: Q is per measurement (the tag reports at 20 Hz).
        """
        z = np.array(z, dtype=float).reshape(2, 1)
        P_pred = self.P + self.Q
        y = z - self.H @ self.x
        S = self.H @ P_pred @ self.H.T + self.R
        K = P_pred @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(2) - K @ self.H) @ P_pred
        return self.x.flatten()


class KalmanCV:
    """Constant-velocity Kalman filter: state [x, y, vx, vy].

    Kalman2D assumes the person stays put between updates (random walk), so
    its estimate trails a walking person (~0.23 m at 0.6 m/s with Q = 0.005).
    Here the person keeps their velocity and accel_std says how quickly it
    may change; offline at 20 Hz the lag drops to ~0.08 m with similar noise
    while standing.
    """

    def __init__(self, dt=0.05, accel_std=1.0, r=0.3):
        self.accel_std = accel_std
        self.H = np.hstack((np.eye(2), np.zeros((2, 2))))
        self.R = np.eye(2) * r
        self.x = np.zeros((4, 1))
        self.P = np.diag([1000.0, 1000.0, 1.0, 1.0])
        self._set_dt(dt)

    def _set_dt(self, dt):
        self.dt = dt
        self.F = np.eye(4)
        self.F[0, 2] = self.F[1, 3] = dt
        g = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.Q = g @ g.T * self.accel_std ** 2

    def update(self, z, dt=None):
        """Predict over dt (time since the last measurement), then correct."""
        if dt is not None and abs(dt - self.dt) > 1e-6:
            self._set_dt(dt)
        z = np.array(z, dtype=float).reshape(2, 1)
        x = self.F @ self.x
        P = self.F @ self.P @ self.F.T + self.Q
        S = self.H @ P @ self.H.T + self.R
        K = P @ self.H.T @ np.linalg.inv(S)
        self.x = x + K @ (z - self.H @ x)
        self.P = (np.eye(4) - K @ self.H) @ P
        return self.x[:2].flatten()
