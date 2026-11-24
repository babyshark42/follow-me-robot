#!/usr/bin/env python3
"""
Offline twin of the simulation for tuning and comparing the followers.

Runs the real follower nodes (follow_me_breadcrumb_node = P, and
follow_me_mpc_node = MPC) without Gazebo: the user walks a route of
compare_followers.py at 0.6 m/s, the LiDAR is ray-cast against the shelf
boxes of the world and the user's body, UWB ranges get the simulator's
noise, and the cart is a unicycle with the DiffDrive limits (1.0 m/s^2,
2.0 rad/s^2). No wheel slip, no other people, no safety layer - use it to
tune, then confirm in Gazebo with compare_followers.py.

    python3 scripts/experiments/mpc_offline.py                 # uturn, tight, walkback
    python3 scripts/experiments/mpc_offline.py --route tight
    python3 scripts/experiments/mpc_offline.py --set w_lat=10 w_dw=0.5   # MPC weights
"""

import math
import os
import sys

import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan
from smart_cart_interfaces.msg import UwbRanges
from std_msgs.msg import String

from smart_cart_behaviour.follow_me_breadcrumb_node import FollowMeBreadcrumbNode
from smart_cart_behaviour.follow_me_mpc_node import FollowMeMpcNode
from smart_cart_navigation.person_filter import ANCHORS

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from compare_followers import (  # noqa: E402
    clearance, load_boxes, person_gap, PERSON_R, PERSON_SPEED, REACHED_M, ROUTES)

DT = 0.05
CART_START = (-8.0, 0.0, 0.0)
USER_START = (-6.0, 0.0)
LIDAR_X = 0.25
ACCEL, ALPHA = 1.0, 2.0
# Parts of the cart itself in the LiDAR plane (base_link x, y, radius): the
# UWB anchor spheres and the basket's corner posts. They hide parts of the
# scan in Gazebo too, which matters for telling shelf ends from people.
SELF_CIRCLES = [(x, y, 0.026) for x, y in ANCHORS] + [
    (0.255, 0.175, 0.008), (0.255, -0.175, 0.008),
    (-0.295, 0.175, 0.008), (-0.295, -0.175, 0.008)]
HOLD_END_SEC = 12.0
TIMEOUT_SEC = 150.0
UWB_NOISE, UWB_BIAS = 0.08, 0.02


class Capture:
    def __init__(self):
        self.msg = None

    def publish(self, msg):
        self.msg = msg


def raycast(origin, yaw, boxes, circles, n=360, rmax=12.0):
    """Ranges of a 360-beam LiDAR at origin (world) against boxes and circles
    ((x, y, r) in the world: the user and the cart's own masts)."""
    ang = -math.pi + np.arange(n) * 2 * math.pi / n
    dirs = np.column_stack((np.cos(ang + yaw), np.sin(ang + yaw)))
    best = np.full(n, np.inf)
    for bx, by, sx, sy, byaw in boxes:
        c, s = math.cos(-byaw), math.sin(-byaw)
        ox, oy = origin[0] - bx, origin[1] - by
        lo = np.array([c * ox - s * oy, s * ox + c * oy])
        ld = np.column_stack((c * dirs[:, 0] - s * dirs[:, 1], s * dirs[:, 0] + c * dirs[:, 1]))
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (np.array([-sx / 2, -sy / 2]) - lo) / ld
            t2 = (np.array([sx / 2, sy / 2]) - lo) / ld
        tmin = np.nanmax(np.minimum(t1, t2), axis=1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=1)
        hit = (tmax >= tmin) & (tmax > 0)
        t = np.where(tmin > 0, tmin, tmax)
        best = np.where(hit & (t < best), t, best)
    for cx, cy, r in circles:
        d = np.array(origin) - np.array((cx, cy))
        b = dirs @ d
        disc = b * b - (d @ d - r ** 2)
        t = -b - np.sqrt(np.maximum(disc, 0.0))
        best = np.where((disc > 0) & (t > 0) & (t < best), t, best)
    best[best > rmax] = np.inf
    return best


def scan_msg(ranges):
    msg = LaserScan()
    msg.angle_min, msg.angle_max = -math.pi, math.pi
    msg.angle_increment = 2 * math.pi / len(ranges)
    msg.range_min, msg.range_max = 0.12, 12.0
    msg.ranges = [float(r) for r in ranges]
    return msg


def run(kind, route, seed=1):
    """Follow one route with one follower; parameters come from rclpy.init."""
    rng = np.random.default_rng(seed)
    node = (FollowMeMpcNode if kind == 'mpc' else FollowMeBreadcrumbNode)()
    sim_t = 0.0
    node._now = lambda: sim_t
    node._update_cart = lambda: True
    node._cmd_pub = Capture()
    node._marker_pub = Capture()
    node._mode_cb(String(data='FOLLOW'))

    boxes = load_boxes()
    cart = list(CART_START)
    user = list(USER_START)
    v = w = 0.0
    wps = list(ROUTES[route])
    stamp = 0
    trace, solve_ms = [], []
    end_t = None
    while sim_t < TIMEOUT_SEC:
        # user walks the route
        if wps:
            dx, dy = wps[0][0] - user[0], wps[0][1] - user[1]
            dist = math.hypot(dx, dy)
            step = PERSON_SPEED * DT
            if dist <= step:
                user = list(wps.pop(0))
            else:
                user[0] += step * dx / dist
                user[1] += step * dy / dist
        elif end_t is None:
            end_t = sim_t + HOLD_END_SEC
        if end_t and sim_t > end_t:
            break
        # sensors
        node._cart = tuple(cart)
        node._mode_t = sim_t                    # navigation_node heartbeat
        c, s = math.cos(cart[2]), math.sin(cart[2])
        lidar = (cart[0] + c * LIDAR_X, cart[1] + s * LIDAR_X)
        if round(sim_t / DT) % 2 == 0:          # 10 Hz
            circles = [(user[0], user[1], PERSON_R)] + [
                (cart[0] + c * x - s * y, cart[1] + s * x + c * y, r)
                for x, y, r in SELF_CIRCLES]
            node._scan_cb(scan_msg(raycast(lidar, cart[2], boxes, circles)))
        ux, uy = user[0] - cart[0], user[1] - cart[1]
        local = np.array([c * ux + s * uy, -s * ux + c * uy])
        msg = UwbRanges()
        stamp += int(DT * 1e9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10 ** 9)
        msg.ranges = [float(np.linalg.norm(local - a) + UWB_BIAS + rng.normal(0, UWB_NOISE))
                      for a in ANCHORS]
        node._uwb_cb(msg)
        node._control_loop()
        cmd = node._cmd_pub.msg
        if kind == 'mpc' and node._tracker.last_info:
            solve_ms.append(node._tracker.last_info['solve_ms'])
        # unicycle with DiffDrive acceleration limits
        tv = cmd.linear.x if cmd else 0.0
        tw = cmd.angular.z if cmd else 0.0
        v += max(-ACCEL * DT, min(ACCEL * DT, tv - v))
        w += max(-ALPHA * DT, min(ALPHA * DT, tw - w))
        cart[0] += v * math.cos(cart[2]) * DT
        cart[1] += v * math.sin(cart[2]) * DT
        cart[2] += w * DT
        trace.append((sim_t, tuple(cart), tuple(user), v, w))
        sim_t += DT
    node.destroy_node()

    gaps = [clearance(c, boxes) for _, c, _, _, _ in trace]
    final = math.dist(trace[-1][1][:2], trace[-1][2])
    ws = np.array([t[4] for t in trace])
    return {
        'kind': kind, 'route': route, 'trace': trace,
        'reached': not wps and final <= REACHED_M,
        'min_gap': min(gaps), 'final': final, 'time': trace[-1][0],
        'min_user': min(person_gap(c, u) for _, c, u, _, _ in trace),
        'mean_abs_dw': float(np.mean(np.abs(np.diff(ws)))) / DT,
        'solve_ms': (float(np.median(solve_ms)), float(np.max(solve_ms))) if solve_ms else None,
    }


def main():
    args = sys.argv[1:]
    routes = ['uturn', 'tight', 'walkback']
    if '--route' in args:
        i = args.index('--route')
        routes = [args[i + 1]]
        del args[i:i + 2]
    overrides = {}
    if '--set' in args:
        i = args.index('--set')
        for kv in args[i + 1:]:
            k, val = kv.split('=')
            overrides[k] = float(val)
        del args[i:]
    kinds = args or ['breadcrumb', 'mpc']
    rclpy.init(args=['--ros-args'] + [x for k, v in overrides.items()
                                      for x in ('-p', f'{k}:={v}')])
    print(f"{'route':<9} {'follower':<11} {'reached':>7} {'min gap':>8} {'stop at':>8} "
          f"{'user gap':>9} {'|dw/dt|':>8} {'time':>6} {'solve ms':>12}")
    for route in routes:
        for kind in kinds:
            r = run(kind, route)
            sm = f"{r['solve_ms'][0]:.1f}/{r['solve_ms'][1]:.1f}" if r['solve_ms'] else '-'
            print(f"{route:<9} {kind:<11} {str(r['reached']):>7} {r['min_gap']:8.2f} "
                  f"{r['final']:8.2f} {r['min_user']:9.2f} {r['mean_abs_dw']:8.2f} "
                  f"{r['time']:6.1f} {sm:>12}", flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
