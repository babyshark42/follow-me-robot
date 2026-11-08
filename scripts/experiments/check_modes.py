#!/usr/bin/env python3
"""
Check the remote buttons on a moving cart (no random pedestrians):

  1. STOP while following  -> /cmd_vel goes to zero at once, cart brakes
  2. during STOP           -> cart stays put while the user walks on
  3. FOLLOW again          -> cart catches up and holds 1.1-1.6 m
  4. IDLE                  -> cart stays put while the user walks away

    python3 scripts/experiments/check_modes.py [breadcrumb|direct]

Prints PASS/FAIL per check, measured from Gazebo ground truth.
"""

import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from compare_followers import LOG_DIR, Runner, start_sim  # noqa: E402


class Probe(Runner):

    def __init__(self):
        super().__init__()
        self.cmd = None
        self.cmd_t = None
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)

    def _cmd_cb(self, m):
        self.cmd, self.cmd_t = m, time.monotonic()

    def spin_for(self, sec, walk_to=None):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if walk_to:
                self.walk_to(*walk_to)

    def press(self, mode):
        self.mode_pub.publish(String(data=mode))
        t = time.monotonic()
        while self.mode != mode and time.monotonic() - t < 3.0:
            rclpy.spin_once(self, timeout_sec=0.02)
        return t

    def gap(self):
        return math.hypot(self.person[0] - self.cart[0], self.person[1] - self.cart[1])


def main():
    follower = sys.argv[1] if len(sys.argv) > 1 else 'breadcrumb'
    os.makedirs(LOG_DIR, exist_ok=True)
    log = open(os.path.join(LOG_DIR, f'modes_{follower}_sim.log'), 'w')
    sim = start_sim(log, follower, random_people=False)
    time.sleep(3)
    rclpy.init()
    n = Probe()
    results = []

    def check(name, ok, detail):
        results.append((name, ok, detail))

    try:
        while n.cart is None or n.person is None:
            rclpy.spin_once(n, timeout_sec=0.1)
        while n.mode != 'FOLLOW':
            n.press('FOLLOW')

        # Walk until the cart is driving properly
        while n.person[0] < -3.0:
            n.spin_for(0.05, walk_to=(0.0, 0.0))
        speed_before = n.cmd.linear.x if n.cmd else 0.0

        # 1. STOP while moving
        t_press = n.press('STOP')
        zero_t = None
        while time.monotonic() - t_press < 2.0:
            rclpy.spin_once(n, timeout_sec=0.01)
            n.walk_to(0.0, 0.0)
            if zero_t is None and n.cmd and n.cmd_t > t_press and n.cmd.linear.x == 0.0:
                zero_t = n.cmd_t
        stopped_at = n.cart
        latency = (zero_t - t_press) * 1000 if zero_t else math.inf
        check('STOP: /cmd_vel to zero', speed_before > 0.2 and latency < 200,
              f'cart was at {speed_before:.2f} m/s, zero after {latency:.0f} ms')

        # 2. Stays put during STOP while the user walks on
        n.spin_for(4.0, walk_to=(0.0, 0.0))
        moved = math.hypot(n.cart[0] - stopped_at[0], n.cart[1] - stopped_at[1])
        check('STOP: cart stays put', moved < 0.05,
              f'moved {moved:.3f} m in 4 s, user now {n.gap():.2f} m away')

        # 3. FOLLOW again: catches up and holds
        n.press('FOLLOW')
        n.spin_for(12.0, walk_to=(0.0, 0.0))
        check('FOLLOW again: holds distance', 1.0 <= n.gap() <= 1.6,
              f'distance after 12 s: {n.gap():.2f} m')

        # 4. IDLE: stays put while the user walks away
        n.press('IDLE')
        n.spin_for(0.5)
        idle_at = n.cart
        n.spin_for(6.0, walk_to=(1.2, -0.3))
        moved = math.hypot(n.cart[0] - idle_at[0], n.cart[1] - idle_at[1])
        check('IDLE: cart stays put', moved < 0.05,
              f'moved {moved:.3f} m while the user walked to {n.gap():.2f} m')
        n.person_pub.publish(Twist())
    finally:
        n.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(sim.pid, signal.SIGINT)
            sim.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(sim.pid, signal.SIGKILL)
        log.close()

    for name, ok, detail in results:
        print(f'{"PASS" if ok else "FAIL"}  {name:<32} {detail}')


if __name__ == '__main__':
    main()
