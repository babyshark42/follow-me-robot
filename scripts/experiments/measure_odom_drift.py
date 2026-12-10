#!/usr/bin/env python3
"""
Wheel odometry vs EKF (wheel odometry + IMU) against Gazebo ground truth.

    python3 scripts/experiments/measure_odom_drift.py               # drive_mu 1.0
    python3 scripts/experiments/measure_odom_drift.py --mu 0.3      # slippery wheels
    python3 scripts/experiments/measure_odom_drift.py --drive ros2_control

Starts its own headless simulation with localization:=ekf (the EKF owns
odom -> base_link; wheel odometry is still on /odom), stops the follow-me /
navigation / safety nodes, then drives a fixed sequence of spins, straights
and circles directly on /cmd_vel in the open area behind the spawn point.
Both estimates are aligned to ground truth at the start, so the numbers
are the drift accumulated during the sequence. Also checks that odom -> base_link
on /tf comes from one publisher only (the EKF).
"""

import math
import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import Twist, TwistStamped, Vector3
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from compare_followers import LOG_DIR, start_sim, yaw_of  # noqa: E402
from measure_slip import stop_nodes, wrap  # noqa: E402

# (name, v, w, seconds); stays within ~2 m of the spawn point (-8, 0)
SEQUENCE = [
    ('spin 180',          0.0,  1.2, 2.6),
    ('straight',          0.6,  0.0, 2.5),
    ('circle left',       0.6,  0.8, 7.9),
    ('spin 360 right',    0.0, -1.5, 4.2),
    ('circle right fast', 0.8, -1.2, 5.2),
    ('s-curve',           0.6,  1.0, 3.0),
    ('s-curve back',      0.6, -1.0, 3.0),
    ('straight back',    -0.4,  0.0, 3.0),
    ('spin 360 left',     0.0,  1.5, 4.2),
    ('stop',              0.0,  0.0, 1.5),
]


class Probe(Node):

    def __init__(self, drive):
        super().__init__('measure_odom_drift')
        # ros2_control listens on a stamped topic (obstacle_stop_node, which
        # converts, is stopped)
        self.stamped = drive == 'ros2_control'
        if self.stamped:
            self.pub_st = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.gt = self.wheel = self.ekf = None
        self.rows = []                      # (gt, wheel, ekf) at 20 Hz
        self.tf_stamps = []                 # stamps of odom -> base_link on /tf
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(TFMessage, '/tf', self._tf_cb, 100)
        self.create_subscription(Odometry, '/smart_cart/ground_truth',
                                 lambda m: setattr(self, 'gt', self._pose(m)), 10)
        self.create_subscription(Odometry, '/odom',
                                 lambda m: setattr(self, 'wheel', self._pose(m)), 10)
        self.create_subscription(Odometry, '/odometry/filtered',
                                 lambda m: setattr(self, 'ekf', self._pose(m)), 10)

    def drive(self, v, w):
        tw = Twist(linear=Vector3(x=v), angular=Vector3(z=w))
        if self.stamped:
            msg = TwistStamped(twist=tw)
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_st.publish(msg)
        else:
            self.pub.publish(tw)

    @staticmethod
    def _pose(m):
        p = m.pose.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))


    def _tf_cb(self, msg):
        for t in msg.transforms:
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base_link':
                st = t.header.stamp
                self.tf_stamps.append(st.sec + st.nanosec * 1e-9)


def align(ref_gt, ref_est):
    """Transform mapping estimate poses into the world, matched at the start."""
    dyaw = wrap(ref_gt[2] - ref_est[2])
    c, s = math.cos(dyaw), math.sin(dyaw)

    def f(p):
        dx, dy = p[0] - ref_est[0], p[1] - ref_est[1]
        return (ref_gt[0] + c * dx - s * dy, ref_gt[1] + s * dx + c * dy,
                wrap(p[2] + dyaw))
    return f


def main():
    mu = sys.argv[sys.argv.index('--mu') + 1] if '--mu' in sys.argv else '1.0'
    drive = sys.argv[sys.argv.index('--drive') + 1] if '--drive' in sys.argv else 'gz'
    os.makedirs(LOG_DIR, exist_ok=True)
    log = open(os.path.join(LOG_DIR, f'odom_drift_mu{mu}_{drive}_sim.log'), 'w')
    sim = start_sim(log, random_people=False, drive=drive,
                    localization='ekf', drive_mu=mu)
    stop_nodes()
    time.sleep(3)
    rclpy.init()
    n = Probe(drive)
    try:
        t0 = time.monotonic()
        while None in (n.gt, n.wheel, n.ekf):
            rclpy.spin_once(n, timeout_sec=0.1)
            if time.monotonic() - t0 > 30:
                raise RuntimeError(f'missing input gt={n.gt} wheel={n.wheel} ekf={n.ekf}')
        for _ in range(20):
            rclpy.spin_once(n, timeout_sec=0.05)
        wheel_w = align(n.gt, n.wheel)
        ekf_w = align(n.gt, n.ekf)
        phase_end = []
        for name, v, w, dur in SEQUENCE:
            t_end = time.monotonic() + dur
            next_log = time.monotonic()
            while time.monotonic() < t_end:
                n.drive(v, w)
                rclpy.spin_once(n, timeout_sec=0.02)
                if time.monotonic() >= next_log:
                    n.rows.append((n.gt, wheel_w(n.wheel), ekf_w(n.ekf)))
                    next_log += 0.05
            phase_end.append((name, n.gt, wheel_w(n.wheel), ekf_w(n.ekf)))
        n.drive(0.0, 0.0)
    finally:
        n.destroy_node()
        rclpy.shutdown()
        os.killpg(sim.pid, signal.SIGINT)
        try:
            sim.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(sim.pid, signal.SIGKILL)
        log.close()

    def err(g, e):
        return math.hypot(g[0] - e[0], g[1] - e[1]), math.degrees(abs(wrap(g[2] - e[2])))

    print(f'drive={drive} drive_mu={mu}')
    print(f"{'phase':<20} {'wheel pos':>10} {'ekf pos':>9} {'wheel yaw':>10} {'ekf yaw':>8}")
    for name, g, wo, eo in phase_end:
        wp, wy = err(g, wo)
        ep, ey = err(g, eo)
        print(f'{name:<20} {wp:9.3f}m {ep:8.3f}m {wy:9.1f}° {ey:7.1f}°')
    w_e = [err(g, wo) for g, wo, _ in n.rows]
    e_e = [err(g, eo) for g, _, eo in n.rows]

    def rms(xs):
        return math.sqrt(sum(x * x for x in xs) / len(xs))
    print(f"{'RMS over the run':<20} {rms([p for p, _ in w_e]):9.3f}m "
          f'{rms([p for p, _ in e_e]):8.3f}m {rms([y for _, y in w_e]):9.1f}° '
          f'{rms([y for _, y in e_e]):7.1f}°')
    path = sum(math.hypot(b[0][0] - a[0][0], b[0][1] - a[0][1])
               for a, b in zip(n.rows, n.rows[1:]))
    print(f'path length (ground truth) {path:.1f} m')
    # One publisher (EKF, 30 Hz) gives evenly spaced, increasing stamps; the
    # wheel odometry on /tf as well would add 20 Hz and out-of-order stamps
    st = n.tf_stamps
    span = st[-1] - st[0]
    back = sum(1 for a, b in zip(st, st[1:]) if b <= a)
    print(f'odom -> base_link on /tf: {len(st) / span:.1f} msg/s (sim time), '
          f'{back} out of order -> {"one publisher" if back == 0 else "MORE THAN ONE"}')


if __name__ == '__main__':
    main()
