#!/usr/bin/env python3
"""
How much of the cart's surroundings the LiDAR can see, per sensor layout.

    python3 scripts/experiments/scan_coverage.py

Geometry only (no Gazebo): beams are cast in the LiDAR's plane against the
parts of the cart in that plane, taken from the URDF. Gazebo cannot show
this: goods in the basket start 4.5 cm from the LiDAR, inside its 0.12 m
minimum range, so gpu_lidar does not render them and returns "nothing"
(+inf) through them - a real LiDAR also reports nothing valid that close,
which the follower would read as free space.

Test points lie on a ring 0.3 m outside the cart body. A point is visible
if it is inside the field of view and no part of the cart stops the beam
before it. Prints the visible share in front of, beside and behind the cart.
"""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mpc_offline import raycast  # noqa: E402

HALF_L, HALF_W = 0.35, 0.25        # body (base_link), floor to 0.40 m
RING_M = 0.30
ANCHORS = [(0.32, 0.23, 0.026), (0.32, -0.23, 0.026),
           (-0.32, 0.23, 0.026), (-0.32, -0.23, 0.026)]   # spheres at 0.415 m
POSTS = [(0.255, 0.175, 0.008), (0.255, -0.175, 0.008),
         (-0.295, 0.175, 0.008), (-0.295, -0.175, 0.008)]  # basket, 0.40-0.80 m
GOODS = (-0.02, 0.0, 0.45, 0.30, 0.0)   # box in the basket, 0.40-0.60 m
BODY = (0.0, 0.0, 2 * HALF_L, 2 * HALF_W, 0.0)

# name, LiDAR x, half field of view, boxes and circles in the LiDAR plane
CASES = [
    ('basket (0.425 m)', 0.25, math.pi, [], ANCHORS + POSTS),
    ('basket + goods', 0.25, math.pi, [GOODS], ANCHORS + POSTS),
    ('bumper (0.25 m)', 0.40, math.radians(135), [BODY], []),
]


def ring_points(step=0.05):
    xs = np.arange(-HALF_L - RING_M, HALF_L + RING_M + 1e-9, step)
    ys = np.arange(-HALF_W - RING_M, HALF_W + RING_M + 1e-9, step)
    pts = [(x, y) for x in xs for y in (-HALF_W - RING_M, HALF_W + RING_M)]
    pts += [(x, y) for y in ys[1:-1] for x in (-HALF_L - RING_M, HALF_L + RING_M)]
    return [(x, y, 'front' if x > HALF_L else 'rear' if x < -HALF_L else 'side')
            for x, y in pts]


def coverage(lidar_x, half_fov, boxes, circles, n=3600):
    ranges = raycast((lidar_x, 0.0), 0.0, boxes, circles, n=n, rmax=50.0)
    ang = -math.pi + np.arange(n) * 2 * math.pi / n
    in_fov = np.abs(ang) <= half_fov + 1e-9
    near = np.isfinite(ranges) & (ranges < 1.0)          # stopped by the cart
    blind_deg = 360.0 * np.sum(~in_fov | near) / n
    vis = {'front': [0, 0], 'side': [0, 0], 'rear': [0, 0]}
    for x, y, region in ring_points():
        a = math.atan2(y, x - lidar_x)
        i = int(round((a + math.pi) / (2 * math.pi) * n)) % n
        seen = in_fov[i] and not (ranges[i] < math.hypot(x - lidar_x, y) - 1e-3)
        vis[region][0] += seen
        vis[region][1] += 1
    return blind_deg, {k: 100.0 * a / b for k, (a, b) in vis.items()}


def main():
    print(f"{'layout':<18} {'blind':>6} {'front':>6} {'side':>6} {'rear':>6}")
    for name, lx, half_fov, boxes, circles in CASES:
        blind, vis = coverage(lx, half_fov, boxes, circles)
        print(f'{name:<18} {blind:5.0f}° {vis["front"]:5.0f}% {vis["side"]:5.0f}% '
              f'{vis["rear"]:5.0f}%')


if __name__ == '__main__':
    main()
