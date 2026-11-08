import numpy as np


# UWB anchor positions on the cart (metres) - shared by the simulator and
# follow_me_node so both always use the same geometry
ANCHORS = np.array([
    [ 0.32,  0.23],   # A0 front-left
    [ 0.32, -0.23],   # A1 front-right
    [-0.32,  0.23],   # A2 rear-left
    [-0.32, -0.23],   # A3 rear-right
])


class Kalman2D:
    def __init__(self):
        # state: [x, y]
        self.x = np.zeros((2, 1))

        # uncertainty (start high)
        self.P = np.eye(2) * 1000

        # process noise (movement smoothness)
        self.Q = np.eye(2) * 0.05

        # measurement noise (UWB noise ~0.08m)
        self.R = np.eye(2) * 0.3

        # measurement model
        self.H = np.eye(2)

    def update(self, z):
        # z = [x, y]
        z = np.array(z).reshape(2, 1)

        # prediction
        P_pred = self.P + self.Q

        # update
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
        self.F = np.eye(4)
        self.F[0, 2] = self.F[1, 3] = dt
        g = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.Q = g @ g.T * accel_std ** 2
        self.H = np.hstack((np.eye(2), np.zeros((2, 2))))
        self.R = np.eye(2) * r
        self.x = np.zeros((4, 1))
        self.P = np.diag([1000.0, 1000.0, 1.0, 1.0])

    def update(self, z):
        z = np.array(z, dtype=float).reshape(2, 1)
        x = self.F @ self.x
        P = self.F @ self.P @ self.F.T + self.Q
        S = self.H @ P @ self.H.T + self.R
        K = P @ self.H.T @ np.linalg.inv(S)
        self.x = x + K @ (z - self.H @ x)
        self.P = (np.eye(4) - K @ self.H) @ P
        return self.x[:2].flatten()
