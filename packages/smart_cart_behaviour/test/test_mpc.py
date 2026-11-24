"""Unit tests for the MPC trail tracker (no ROS needed)."""

import math

import numpy as np
from smart_cart_behaviour.mpc_tracker import MpcTracker, TrailPath


def cap_to(user_dist, kp=0.6, follow=1.0, v_max=0.8):
    """Speed cap like the follower's: slows down as the user gets near."""
    def cap(s, kappa):
        return max(0.0, min(v_max, kp * (user_dist - s - follow)))
    return cap


def rollout(tracker, points, steps, obstacles=None):
    """Close the loop on a unicycle. points (world) end at a standing user;
    passed points are dropped like the follower drops passed crumbs."""
    x, y, yaw = 0.0, 0.0, 0.0
    u = (0.0, 0.0)
    trace = []
    points = list(points)
    for _ in range(steps):
        while len(points) > 1 and math.dist(points[0], (x, y)) < 0.35:
            points.pop(0)
        c, s = math.cos(yaw), math.sin(yaw)
        local = [((px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c)
                 for px, py in points]
        cap = cap_to(TrailPath([(0.0, 0.0), *local]).length)
        obs = None
        if obstacles is not None:
            d = obstacles - [x, y]
            obs = np.column_stack((d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c))
        out = tracker.solve([(0.0, 0.0), *local], cap, obs, u)
        assert out is not None
        u = out
        x += tracker.dt * u[0] * math.cos(yaw)
        y += tracker.dt * u[0] * math.sin(yaw)
        yaw += tracker.dt * u[1]
        trace.append((x, y, yaw, *u))
    return np.array(trace)


def test_trail_path_lookup():
    p = TrailPath([(0, 0), (1, 0), (1, 1)])
    assert p.length == 2.0
    assert np.allclose(p.point(1.5), (1.0, 0.5))
    assert abs(p.heading(1.6) - math.pi / 2) < 1e-6
    assert p.curvature(1.0) > 1.0                 # the 90 degree bend


def test_drives_straight_and_respects_limits():
    m = MpcTracker()
    tr = rollout(m, [(1.0, 0.0), (2.0, 0.0), (4.0, 0.0)], 60)
    assert np.all(tr[:, 3] >= -1e-6) and np.all(tr[:, 3] <= m.v_max + 1e-6)
    assert np.all(np.abs(tr[:, 4]) <= m.w_max + 1e-6)
    assert np.all(np.diff(tr[:, 3]) <= m.accel * m.dt + 1e-4)   # accel limit
    assert np.max(np.abs(tr[:, 1])) < 0.02                       # stays on the line
    assert 2.6 < tr[-1, 0] < 3.05                                # stops ~1 m short


def test_follows_a_bend():
    m = MpcTracker()
    pts = [(1.0, 0.0), (1.5, 0.0), (2.0, 0.5), (2.0, 1.5), (2.0, 4.0)]
    tr = rollout(m, pts, 120)
    # Ends up going along the vertical part of the trail
    assert abs(tr[-1, 0] - 2.0) < 0.15 and tr[-1, 1] > 1.5


def test_corridor_pushes_away_from_a_shelf():
    m = MpcTracker()
    shelf = np.array([[x, 0.33] for x in np.arange(0.0, 3.0, 0.05)])   # 0.33 m left
    pts = [(1.0, 0.0), (2.0, 0.0), (5.0, 0.0)]
    m.solve([(0.0, 0.0), *pts], cap_to(5.0), shelf)
    assert np.all(m.last_info['left'] < 0.0)       # trail itself is too close
    tr = rollout(m, pts, 30, shelf)
    # Starts 0.04 m from the shelf; moves right until the 0.12 m margin is
    # (almost) met, and never closer than at the start
    gaps = 0.33 - tr[:, 1] - m.half_width
    assert gaps[-1] > 0.10
    assert gaps.min() > 0.039


def test_slows_before_a_sharp_bend():
    m = MpcTracker()
    pts = [(0.6, 0.0), (1.2, 0.0), (1.2, 3.0)]

    def cap(s, kappa):
        return min(0.8, 0.8 / max(abs(kappa), 1e-3))
    m.solve([(0.0, 0.0), *pts], cap, None, (0.8, 0.0))
    assert min(m.last_info['v_cap']) < 0.5         # the bend ahead is in the plan


def test_solves_fast():
    m = MpcTracker()
    pts = [(1.0, 0.0), (1.5, 0.3), (2.0, 1.0), (2.0, 3.0)]
    shelf = np.array([[x, -0.5] for x in np.arange(0.0, 3.0, 0.05)])
    times = []
    for _ in range(20):
        m.solve([(0.0, 0.0), *pts], cap_to(4.0), shelf, (0.4, 0.1))
        times.append(m.last_info['solve_ms'])
    assert np.median(times) < 20.0
