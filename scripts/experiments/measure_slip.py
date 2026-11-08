#!/usr/bin/env python3
"""
Measure how much the cart slips in simulation: sideways speed in the body
frame (a differential drive should have none), achieved vs commanded turn
rate, and how far wheel odometry (/odom) drifts from Gazebo ground truth.

    python3 scripts/experiments/measure_slip.py                 # cart from the launch
    python3 scripts/experiments/measure_slip.py --urdf X.urdf   # swap in another cart

Starts its own headless simulation, stops the follow-me / navigation /
safety nodes so nothing else drives the cart, then drives a fixed sequence
directly on /cmd_vel in the open area behind the spawn point (x < -7).
"""

import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from compare_followers import LOG_DIR, start_sim, yaw_of  # noqa: E402

CART_SPAWN = (-8.0, 0.0, 0.0)
AXLE_X = 0.25      # driven (front) wheels, base_link frame
# (name, v, w, seconds)
SEQUENCE = [
    ('spin in place',        0.0, 1.2, 2.6),   # ~180°, now facing -x (open)
    ('straight 0.6',         0.6, 0.0, 4.0),
    ('arc 0.6 / 0.8',        0.6, 0.8, 5.0),
    ('arc 0.8 / 1.2 (max)',  0.8, 1.2, 4.0),
    ('stop',                 0.0, 0.0, 1.5),
]
STOP_NODES = ('follow_me_node', 'navigation_node', 'obstacle_stop_node')


def stop_nodes():
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                args = [a.decode(errors='ignore') for a in f.read().split(b'\0')]
        except OSError:
            continue
        if any(a.endswith(tuple('/' + n for n in STOP_NODES)) for a in args):
            os.kill(int(pid), signal.SIGINT)


def swap_cart(urdf):
    """Replace the launched cart with another URDF at the same spawn pose."""
    subprocess.run(['gz', 'service', '-s', '/world/supermarket/remove',
                    '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '3000', '--req', 'name: "smart_cart" type: MODEL'],
                   check=True, stdout=subprocess.DEVNULL)
    time.sleep(1)
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-name', 'smart_cart',
                    '-file', urdf, '-x', str(CART_SPAWN[0]), '-y', str(CART_SPAWN[1]),
                    '-z', '0.25'], check=True, stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL)
    time.sleep(3)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Probe(Node):

    def __init__(self):
        super().__init__('measure_slip')
        self.gt = self.odom = None
        self.gt_hist = []         # (sim stamp [s], pose) of every ground-truth msg
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/smart_cart/ground_truth', self._gt_cb, 10)
        self.create_subscription(Odometry, '/odom',
                                 lambda m: setattr(self, 'odom', self._pose(m)), 10)

    def _gt_cb(self, m):
        self.gt = self._pose(m)
        st = m.header.stamp
        self.gt_hist.append((st.sec + st.nanosec * 1e-9, self.gt))

    @staticmethod
    def _pose(m):
        p = m.pose.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))


def odom_in_world(o):
    sx, sy, syaw = CART_SPAWN
    c, s = math.cos(syaw), math.sin(syaw)
    return (sx + c * o[0] - s * o[1], sy + s * o[0] + c * o[1], wrap(syaw + o[2]))


def main():
    os.makedirs(LOG_DIR, exist_ok=True)
    log = open(os.path.join(LOG_DIR, 'slip_sim.log'), 'w')
    sim = start_sim(log)
    stop_nodes()
    if '--urdf' in sys.argv:
        swap_cart(os.path.abspath(sys.argv[sys.argv.index('--urdf') + 1]))
    time.sleep(2)
    rclpy.init()
    n = Probe()
    rows = []
    try:
        while n.gt is None or n.odom is None:
            rclpy.spin_once(n, timeout_sec=0.1)
        for name, v, w, dur in SEQUENCE:
            first = len(n.gt_hist)
            t_end = time.monotonic() + dur
            while time.monotonic() < t_end:
                n.pub.publish(Twist(linear=Vector3(x=v), angular=Vector3(z=w)))
                rclpy.spin_once(n, timeout_sec=0.05)
            rows.append((name, v, w, n.gt_hist[first:], n.gt, n.odom))
        n.pub.publish(Twist())
    finally:
        n.destroy_node()
        rclpy.shutdown()
        os.killpg(sim.pid, signal.SIGINT)
        try:
            sim.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(sim.pid, signal.SIGKILL)
        log.close()

    print(f"{'phase':<22} {'cmd v':>6} {'cmd w':>6} {'real w':>7} {'max side':>9} "
          f"{'mean side':>9} {'odom err':>9} {'odom yaw err':>13}")
    for name, v, w, hist, g_end, o_end in rows:
        side, yaw_rates = [], []
        for (ta, ga), (tb, gb) in zip(hist, hist[1:]):
            dt = tb - ta
            if dt <= 0:
                continue
            # Velocity of the driven-axle midpoint: the only point a
            # differential drive moves strictly forward
            ax, ay = ga[0] + AXLE_X * math.cos(ga[2]), ga[1] + AXLE_X * math.sin(ga[2])
            bx, by = gb[0] + AXLE_X * math.cos(gb[2]), gb[1] + AXLE_X * math.sin(gb[2])
            vx, vy = (bx - ax) / dt, (by - ay) / dt
            side.append(abs(-math.sin(ga[2]) * vx + math.cos(ga[2]) * vy))
            yaw_rates.append(wrap(gb[2] - ga[2]) / dt)
        # skip the first 0.5 s (acceleration limits)
        steady = side[len(side) // 8:] or [0.0]
        rate = sum(yaw_rates[len(yaw_rates) // 4:]) / max(1, len(yaw_rates) * 3 // 4)
        ox, oy, oyaw = odom_in_world(o_end)
        err = math.hypot(g_end[0] - ox, g_end[1] - oy)
        yerr = math.degrees(abs(wrap(g_end[2] - oyaw)))
        print(f'{name:<22} {v:6.2f} {w:6.2f} {rate:7.2f} {max(steady):9.3f} '
              f'{sum(steady) / len(steady):9.3f} {err:9.3f} {yerr:12.1f}°')
    print('side = sideways speed of the driven-axle midpoint [m/s] (0 without slip)')
    print('odom err = |odom - ground truth| accumulated since spawn, at the end of each phase')


if __name__ == '__main__':
    main()
