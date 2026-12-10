#!/usr/bin/env python3
"""
Summon mode ("come to me") in Gazebo, measured from ground truth.

    python3 scripts/experiments/summon_test.py                  # all scenarios
    python3 scripts/experiments/summon_test.py behind_shelf other_aisle
    python3 scripts/experiments/summon_test.py --launch localization:=ekf open

Each scenario starts its own headless simulation with the cart and the user
spawned at the scenario's poses (launch args cart_x/cart_y/cart_yaw and
person_x/person_y), the user standing still, calls /nav/set_mode SUMMON and
waits until navigation_node is back in IDLE (summon_node asks for it on
arrival or when it gives up) or RUN_TIMEOUT_SEC.

Writes log/summon_test/summon_<scenario>.png and prints a table:
reached (final gap to the user's centre <= REACHED_M and state DONE), time,
cart path length vs straight-line distance, smallest gap to a shelf, time
touching one, and the Bug2 states visited.
"""

import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from smart_cart_interfaces.srv import SetMode

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from compare_followers import (ROOT, TOUCH_M, clearance, load_boxes,  # noqa: E402
                               start_sim, yaw_of)

LOG_DIR = os.path.join(ROOT, 'log', 'summon_test')
# name: (cart x, y, yaw), (user x, y), launch extras, description
SCENARIOS = {
    'open':         ((-8.0, 0.0, 0.0), (-4.0, 1.5), {}, 'free line of sight'),
    'facing_away':  ((-5.0, 0.0, math.pi), (-8.5, 1.0), {},
                     'user behind the cart, other start pose'),
    'behind_shelf': ((3.5, 0.0, 0.0), (3.5, 3.0), {},
                     'user in the next aisle, shelf A in between'),
    'other_aisle':  ((3.5, 3.0, math.pi), (3.5, -3.0), {},
                     'upper aisle to lower aisle: two shelves in between'),
    # UWB is heard up to 10 m (uwb_simulator_node), so SUMMON is refused
    # from further away
    'far':          ((-4.5, 0.0, 0.0), (4.5, 3.0), {},
                     '9.5 m down the main aisle and round shelf A'),
    'nlos':         ((3.5, 3.0, math.pi), (3.5, -3.0), {'nlos': '0.3'},
                     'other_aisle with UWB NLOS +0.3 m through shelves'),
    'crowded':      ((3.5, 0.0, 0.0), (3.5, 3.0), {'random_people': 'true'},
                     'behind_shelf with 3 random pedestrians'),
}
DEFAULT_RUN = ['open', 'facing_away', 'behind_shelf', 'other_aisle', 'far', 'nlos',
               'crowded']
REACHED_M = 1.4          # arrive_dist 1.0 + UWB error
RUN_TIMEOUT_SEC = 240.0


class Probe(Node):

    def __init__(self):
        super().__init__('summon_test')
        self.cart = self.user = None
        self.mode = None
        self.states = []
        self.create_subscription(Odometry, '/smart_cart/ground_truth',
                                 lambda m: setattr(self, 'cart', self._pose(m)), 10)
        self.create_subscription(Odometry, '/person/ground_truth',
                                 lambda m: setattr(self, 'user', self._pose(m)), 10)
        self.create_subscription(String, '/nav/current_mode',
                                 lambda m: setattr(self, 'mode', m.data), 10)
        self.create_subscription(String, '/summon/state',
                                 lambda m: self.states.append(m.data), 10)
        self.client = self.create_client(SetMode, '/nav/set_mode')

    @staticmethod
    def _pose(m):
        p = m.pose.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))

    def request(self, mode):
        if not self.client.wait_for_service(timeout_sec=5.0):
            return False
        fut = self.client.call_async(SetMode.Request(mode=mode))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.done() and fut.result().success


def run(name, extra_launch):
    cart0, user0, extra, _ = SCENARIOS[name]
    extra = dict(extra)
    random_people = extra.pop('random_people', 'false') == 'true'
    nlos = float(extra.pop('nlos', 0.0))
    extra.update(extra_launch)
    os.makedirs(LOG_DIR, exist_ok=True)
    log = open(os.path.join(LOG_DIR, f'{name}_sim.log'), 'w')
    sim = start_sim(log, random_people=random_people, nlos=nlos,
                    cart_x=cart0[0], cart_y=cart0[1], cart_yaw=f'{cart0[2]:.4f}',
                    person_x=user0[0], person_y=user0[1], **extra)
    time.sleep(3)
    rclpy.init()
    n = Probe()
    boxes = load_boxes()
    trace = []
    try:
        t0 = time.monotonic()
        while n.cart is None or n.user is None:
            rclpy.spin_once(n, timeout_sec=0.1)
            if time.monotonic() - t0 > 30:
                raise RuntimeError('no ground truth')
        start_cart, start_user = n.cart, n.user
        while not n.request('SUMMON'):
            for _ in range(5):
                rclpy.spin_once(n, timeout_sec=0.1)
            if time.monotonic() - t0 > 60:
                raise RuntimeError('SUMMON refused')
        t0 = time.monotonic()
        seen_summon = False
        while time.monotonic() - t0 < RUN_TIMEOUT_SEC:
            rclpy.spin_once(n, timeout_sec=0.05)
            seen_summon |= n.mode == 'SUMMON'
            if not trace or time.monotonic() - t0 - trace[-1][0] >= 0.1:
                trace.append((time.monotonic() - t0, n.cart, n.user,
                              n.states[-1].split()[0] if n.states else 'GO'))
            if seen_summon and n.mode == 'IDLE':
                break
        duration = time.monotonic() - t0
        for _ in range(10):
            rclpy.spin_once(n, timeout_sec=0.05)
    finally:
        n.destroy_node()
        rclpy.shutdown()
        os.killpg(sim.pid, signal.SIGINT)
        try:
            sim.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(sim.pid, signal.SIGKILL)
        log.close()

    gaps = [clearance(c, boxes) for _, c, _, _ in trace]
    touch = sum(0.1 for g in gaps if g < TOUCH_M)
    k = min(range(len(gaps)), key=gaps.__getitem__)
    print(f'   closest to a shelf: {gaps[k]:.2f} m at t={trace[k][0]:.1f} s, cart '
          f'({trace[k][1][0]:.2f},{trace[k][1][1]:.2f},{math.degrees(trace[k][1][2]):.0f}°) '
          f'in {trace[k][3]}', flush=True)
    path = sum(math.dist(a[1][:2], b[1][:2]) for a, b in zip(trace, trace[1:]))
    final = math.dist(trace[-1][1][:2], trace[-1][2][:2])
    done = any(s.startswith('DONE') for s in n.states)
    return dict(name=name, trace=trace, reached=done and final <= REACHED_M,
                final=final, duration=duration, path=path,
                straight=math.dist(start_cart[:2], start_user[:2]),
                min_gap=min(gaps), touch=touch, states=n.states,
                timed_out=duration >= RUN_TIMEOUT_SEC, extra=extra_launch)


def plot(r):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig, ax = plt.subplots(figsize=(9, 5))
    for bx, by, sx, sy, _ in load_boxes():
        ax.add_patch(Rectangle((bx - sx / 2, by - sy / 2), sx, sy,
                               color='#9e9e9e', alpha=0.6, lw=0))
    cx = [t[1][0] for t in r['trace']]
    cy = [t[1][1] for t in r['trace']]
    ux, uy = r['trace'][-1][2][:2]
    ax.plot(cx, cy, '-', color='#e0561b', lw=2.2, label='cart')
    # Boundary following drawn over the path (left / right of the shelf)
    for state, color in (('WALL_LEFT', '#7b3fbf'), ('WALL_RIGHT', '#1a9e6a')):
        wx = [t[1][0] if t[3] == state else float('nan') for t in r['trace']]
        wy = [t[1][1] if t[3] == state else float('nan') for t in r['trace']]
        ax.plot(wx, wy, '-', color=color, lw=2.6, label=state.lower())
    ax.plot(cx[0], cy[0], 'o', color='#e0561b')
    ax.plot(ux, uy, 's', color='#1e6fd9', label='user')
    ax.add_patch(plt.Circle((ux, uy), 1.0, fill=False, ls='--', color='#1e6fd9'))
    ax.set_xlim(-9.5, 14.5)
    ax.set_ylim(-5.5, 5.5)
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    ax.set_title(f"summon {r['name']}: reached={r['reached']}, {r['duration']:.0f} s, "
                 f"path {r['path']:.1f} m (straight {r['straight']:.1f} m), "
                 f"shelf gap {r['min_gap']:.2f} m", fontsize=9)
    ax.legend(loc='lower right', fontsize=8)
    fig.tight_layout()
    tag = ''.join(f'_{k}{v}' for k, v in r['extra'].items())
    out = os.path.join(LOG_DIR, f"summon_{r['name']}{tag}.png")
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return out


def main():
    args = sys.argv[1:]
    extra = {}
    while '--launch' in args:
        i = args.index('--launch')
        k, v = args[i + 1].split(':=')
        extra[k] = v
        del args[i:i + 2]
    names = args or DEFAULT_RUN
    results = []
    for name in names:
        print(f'== {name}: {SCENARIOS[name][3]}', flush=True)
        r = run(name, extra)
        print(f"   states: {' -> '.join(r['states'])}", flush=True)
        print(f'   wrote {plot(r)}', flush=True)
        results.append(r)
    print(f"{'scenario':<13} {'reached':>7} {'final':>6} {'time s':>7} {'path':>6} "
          f"{'straight':>8} {'shelf gap':>9} {'touch s':>7}")
    for r in results:
        print(f"{r['name']:<13} {str(r['reached']):>7} {r['final']:6.2f} "
              f"{r['duration']:7.1f} {r['path']:6.1f} {r['straight']:8.1f} "
              f"{r['min_gap']:9.2f} {r['touch']:7.1f}")


if __name__ == '__main__':
    main()
