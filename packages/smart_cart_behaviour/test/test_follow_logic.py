"""Unit tests for the follow / safety logic (no simulator needed).

    colcon test --base-paths packages --packages-select smart_cart_behaviour \
        --pytest-args -k follow_logic
"""

import math
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import Twist, Vector3
from sensor_msgs.msg import LaserScan

from smart_cart_behaviour.follow_me_breadcrumb_node import (
    FollowMeBreadcrumbNode, path_length, point_along, trilaterate)
from smart_cart_behaviour.follow_me_node import FollowMeNode
from smart_cart_behaviour.obstacle_stop_node import ObstacleStopNode
from smart_cart_navigation.uwb_filter_node import ANCHORS, Kalman2D, KalmanCV


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def scan(hits, default=math.inf):
    """360-beam LaserScan; `hits` maps angle in degrees -> range."""
    msg = LaserScan()
    msg.angle_min, msg.angle_max = -math.pi, math.pi
    msg.angle_increment = 2 * math.pi / 360
    msg.range_min, msg.range_max = 0.12, 12.0
    ranges = [default] * 360
    for deg, r in hits.items():
        ranges[int(round((math.radians(deg) + math.pi) / msg.angle_increment)) % 360] = r
    msg.ranges = ranges
    return msg


# ── UWB ──────────────────────────────────────────────────────────────────

@pytest.mark.parametrize('p', [(2.0, 1.0), (-1.5, 0.3), (0.5, -3.0)])
def test_trilateration_exact(p):
    p = np.array(p)
    d = [np.linalg.norm(p - a) for a in ANCHORS]
    assert np.allclose(trilaterate(d), p, atol=1e-9)


def test_kalman_converges_to_constant_position():
    kf = Kalman2D()
    rng = np.random.default_rng(0)
    for _ in range(200):
        out = kf.update([1.0 + rng.normal(0, 0.3), -2.0 + rng.normal(0, 0.3)])
    assert np.allclose(out, [1.0, -2.0], atol=0.2)


# ── Trail helpers ────────────────────────────────────────────────────────

def test_constant_velocity_kalman_lags_less_than_random_walk():
    # Person walking 0.6 m/s along x, no noise, 20 Hz for 4 s
    rw, cv = Kalman2D(), KalmanCV(dt=0.05, accel_std=1.0)
    rw.Q = np.eye(2) * 0.005
    for k in range(80):
        z = (0.6 * 0.05 * k, 1.0)
        p_rw, p_cv = rw.update(z), cv.update(z)
    assert z[0] - p_rw[0] > 0.15          # random walk trails the person
    assert abs(z[0] - p_cv[0]) < 0.03     # constant velocity keeps up
    assert p_cv[1] == pytest.approx(1.0, abs=0.01)


def test_point_along_and_length():
    path = [(0, 0), (1, 0), (1, 1)]
    assert path_length(path) == pytest.approx(2.0)
    assert point_along(path, 0.5) == pytest.approx((0.5, 0.0))
    assert point_along(path, 1.5) == pytest.approx((1.0, 0.5))
    assert point_along(path, 9.0) == (1, 1)           # past the end -> last point


def test_trail_drops_crumbs_the_cart_has_passed():
    node = FollowMeBreadcrumbNode()
    try:
        node._cart = (2.0, 0.0, 0.0)                  # at x = 2 m facing +x
        # Crumb passed 0.5 m off-line (too far for CRUMB_REACHED_M) and
        # crumbs still ahead
        node._crumbs.extend([(1.6, 0.5), (2.6, 0.3), (3.0, 0.3)])
        node._update_trail((3.5, 0.3))
        assert list(node._crumbs)[0] == (2.6, 0.3)
        assert node._crumbs[-1] == (3.5, 0.3)

        # Turning on the spot must not drop crumbs still ahead on the trail
        before = list(node._crumbs)
        for yaw in (1.5, 3.1, -1.5):
            node._cart = (2.0, 0.0, yaw)
            node._update_trail((3.5, 0.3))
        assert list(node._crumbs) == before
    finally:
        node.destroy_node()


def test_trail_ignores_jitter_of_a_standing_person():
    node = FollowMeBreadcrumbNode()
    try:
        node._cart = (0.0, 0.0, 0.0)
        node._crumbs.extend([(1.0, 0.0), (1.4, 0.0), (1.8, 0.0)])
        # Estimate swinging ±0.22 m across (2.2, 0) while the person stands:
        # each sample is a crumb spacing from the last one
        for p in [(2.2, 0.22), (2.2, -0.22)] * 6:
            node._update_trail(p)
        path = [node._cart[:2], *node._crumbs, (2.2, 0.0)]
        assert path_length(path) < 2.2 + 1.0     # piling up would add ~4 m
    finally:
        node.destroy_node()


# ── LiDAR filters ────────────────────────────────────────────────────────

def test_direct_follower_ignores_own_body():
    node = FollowMeNode()
    try:
        # 0.20 m at ±70° is the cart's own frame (lidar at x = 0.25 m)
        node._scan = scan({70: 0.20, -70: 0.20, 75: 1.3})
        front, left, right = node._obstacle_sectors()
        assert left == pytest.approx(1.3)
        assert right == math.inf
    finally:
        node.destroy_node()


def test_direct_follower_ignores_followed_person():
    node = FollowMeNode()
    try:
        node._scan = scan({0: 0.97})                  # person at 1.25 m from centre
        node._person_xy = (1.25, 0.0)
        assert node._obstacle_sectors()[0] == math.inf
        node._person_xy = (3.0, 2.0)                  # person elsewhere -> obstacle
        assert node._obstacle_sectors()[0] == pytest.approx(0.97)
    finally:
        node.destroy_node()


def test_breadcrumb_front_is_a_corridor():
    node = FollowMeBreadcrumbNode()
    try:
        # Shelf corner 0.5 m ahead but 0.45 m to the side: outside the
        # 0.35 m corridor, so not "in front" (a ±40° cone would count it)
        x, y = 0.5 + 0.25, 0.45                       # base_link
        ang = math.degrees(math.atan2(y, x - 0.25))
        node._scan = scan({round(ang): math.hypot(x - 0.25, y)})
        front, _, _ = node._obstacle_sectors((5.0, 0.0))
        assert front == math.inf
        node._scan = scan({0: 0.5})                   # straight ahead -> blocked
        assert node._obstacle_sectors((5.0, 0.0))[0] == pytest.approx(0.5)
    finally:
        node.destroy_node()


def test_breadcrumb_side_gap_shelves_and_people():
    node = FollowMeBreadcrumbNode()
    try:
        def hit(x, y):                                # base_link point -> beam
            ang = math.degrees(math.atan2(y, x - 0.25))
            return {round(ang): math.hypot(x - 0.25, y)}

        # Shelf face 0.36 m left of centre along the whole cart -> gap 0.07 m
        shelf = scan({d: 0.36 / math.sin(math.radians(d)) for d in range(10, 171)})
        node._cart = (0.0, 0.0, 0.0)
        node._scan = shelf
        for t in (0.0, 0.25, 0.5, 0.75, 1.0):         # seen there for a second
            node._remember_scan(t)
        (left, right), people = node._side_gaps((5.0, 0.0), now=1.0)
        assert left == pytest.approx(0.07, abs=0.02)
        assert right == math.inf and people == (math.inf, math.inf)

        # A person-sized object there is not a shelf: the cart must not steer
        node._scan = scan(hit(0.30, 0.36))
        shelves, (p_left, p_right) = node._side_gaps((5.0, 0.0), now=1.0)
        assert shelves == (math.inf, math.inf)
        assert p_left == pytest.approx(0.07, abs=0.02) and p_right == math.inf

        # Beside the rear half: a person still counts (the cart is driving
        # past them), a shelf does not (turning cannot help there)
        node._scan = scan(hit(-0.30, 0.36))
        shelves, (p_left, _) = node._side_gaps((5.0, 0.0), now=1.0)
        assert shelves == (math.inf, math.inf)
        assert p_left == pytest.approx(0.07, abs=0.02)
    finally:
        node.destroy_node()


def shelf_right(y=-0.5, x_max=3.0, extra=None):
    """Scan of a shelf face along the cart at lateral offset y (lidar frame)."""
    hits = {d: abs(y) / math.sin(math.radians(-d)) for d in range(-89, 0)
            if abs(y) / math.tan(math.radians(-d)) < x_max}
    hits.update(extra or {})
    return scan(hits)


def test_breadcrumb_caution_zone():
    node = FollowMeBreadcrumbNode()
    try:
        node._cart = (0.0, 0.0, 0.0)
        node._scan = shelf_right()                    # long shelf face beside
        assert node._caution((5.0, 0.0), now=0.0)     # no old scan: moving
        # Same shelf for a second while the cart drives forward
        for t in (0.0, 0.25, 0.5, 0.75, 1.0):
            node._cart = (0.2 * t, 0.0, 0.0)
            node._remember_scan(t)
        assert not node._caution((5.0, 0.0), now=1.0)
        node._scan = shelf_right(extra={30: 1.0})     # someone standing ahead-left
        for t in (1.25, 1.5, 1.75, 2.0, 2.25):        # ... for a second
            node._remember_scan(t)
        assert node._caution((5.0, 0.0), now=2.25)
        node._scan = shelf_right(extra={5: 1.2})      # in the corridor: always
        assert node._caution((5.0, 0.0), now=2.25)
        node._scan = scan({-80: 1.2})                 # beside, not ahead
        assert not node._caution((5.0, 0.0))
        node._scan = scan({0: 1.0})                   # the followed user
        assert not node._caution((1.25, 0.0))
    finally:
        node.destroy_node()


def test_breadcrumb_caution_sees_a_shelf_that_moved():
    # A long object outside the corridor that was elsewhere a second ago
    node = FollowMeBreadcrumbNode()
    try:
        node._cart = (0.0, 0.0, 0.0)
        node._scan = shelf_right(y=-0.75)
        node._remember_scan(0.0)
        node._scan = shelf_right(y=-0.5)
        assert node._caution((5.0, 0.0), now=1.0)
    finally:
        node.destroy_node()


# ── Safety layer ─────────────────────────────────────────────────────────

class Capture:
    def __init__(self):
        self.msg = None

    def publish(self, msg):
        self.msg = msg


@pytest.mark.parametrize('dist, k', [(0.3, 0.0), (0.6, 0.5), (1.0, 0.8), (3.0, 1.0)])
def test_safety_scales_speed(dist, k):
    node = ObstacleStopNode()
    try:
        node._cmd_pub = Capture()
        node._readings = {'lidar': (dist, time.monotonic())}
        node._cmd_cb(Twist(linear=Vector3(x=0.8), angular=Vector3(z=1.0)))
        out = node._cmd_pub.msg
        assert out.linear.x == pytest.approx(0.8 * k)
        # Emergency zone still lets the cart turn away at full rate
        assert out.angular.z == pytest.approx(1.0 if k == 0.0 else k)
        if k == 0.0:                                  # ... and back away
            node._cmd_cb(Twist(linear=Vector3(x=-0.3)))
            assert node._cmd_pub.msg.linear.x == pytest.approx(-0.3)
    finally:
        node.destroy_node()


def test_safety_uses_closest_sensor_and_stops_on_stale_lidar():
    node = ObstacleStopNode()
    try:
        now = time.monotonic()
        node._readings = {'lidar': (3.0, now), 'us_left': (0.3, now)}
        assert node._closest_obstacle() == pytest.approx(0.3)
        node._readings = {'lidar': (3.0, now - 1.0)}
        assert node._closest_obstacle() == 0.0
    finally:
        node.destroy_node()


def test_safety_rechecks_a_command_sent_once():
    # A key press is sent once and DiffDrive keeps driving with it: the
    # safety layer has to cut it when something comes close later
    node = ObstacleStopNode()
    try:
        node._cmd_pub = Capture()
        now = time.monotonic()
        node._readings = {'lidar': (3.0, now)}
        node._cmd_cb(Twist(linear=Vector3(x=0.3)))
        assert node._cmd_pub.msg.linear.x == pytest.approx(0.3)
        node._readings = {'lidar': (0.3, time.monotonic())}
        node._recheck()
        assert node._cmd_pub.msg.linear.x == 0.0
        # No new command for longer than CMD_TIMEOUT_SEC: stop
        node._readings = {'lidar': (3.0, time.monotonic())}
        node._recheck(now=time.monotonic() + 2.0)
        assert node._cmd_pub.msg.linear.x == 0.0
    finally:
        node.destroy_node()


def test_object_cut_short_by_a_nearer_one_is_not_person_sized():
    # A shelf seen only between the cart's own anchor masts looks short
    seg = {d: 0.5 for d in range(60, 80)}             # ~0.17 m of shelf
    node = FollowMeBreadcrumbNode()
    try:
        for hits, small in ((seg, True), ({**seg, 80: 0.25}, False)):
            node._scan = scan(hits)
            _, ranges, hx, hy, valid = node._hit_points((5.0, 0.0))
            mask = node._small_objects(ranges, hx, hy, valid)
            assert bool(mask[valid & (ranges > 0.4)].all()) is small
    finally:
        node.destroy_node()


def test_pedestrian_keeps_clear_of_the_cart_body_but_may_walk_away():
    from smart_cart_behaviour.random_person_node import RandomPersonNode
    node = RandomPersonNode()
    try:
        node._others = {'smart_cart': (0.0, 0.0)}
        node._cart_yaw = 0.0
        node._x, node._y = 0.80, 0.0                  # 0.45 m from the front edge
        assert node._dynamic_blocks(math.pi)          # walking into the cart
        assert not node._dynamic_blocks(0.0)          # walking away is fine
        node._x, node._y = 0.0, 0.90                  # 0.65 m beside it
        assert not node._dynamic_blocks(-math.pi / 2)
        node._cart_yaw = math.pi / 2                  # cart turned: now its end
        assert node._dynamic_blocks(-math.pi / 2)     # is 0.55 m away
        # Too close and facing the cart: turn just far enough to face away
        node._cart_yaw = 0.0
        node._x, node._y, node._yaw = 0.80, 0.0, math.pi - 0.3
        node._start_turn()
        assert node._turn_remaining == pytest.approx(math.pi - 0.3)
        assert node._turn_sign == -1.0
    finally:
        node.destroy_node()


def test_avoid_turn_stops_after_90_degrees():
    node = FollowMeBreadcrumbNode()
    try:
        node._cmd_pub = Capture()
        node._mode = 'FOLLOW'
        user = np.array([3.0, 0.0])                   # in the cart frame
        node._uwb_distances = np.array([np.linalg.norm(user - a) for a in ANCHORS])
        node._uwb_last_t = time.monotonic()
        node._kf_cycles = 100
        node._scan = scan({d: 0.5 / math.cos(math.radians(d)) for d in range(-60, 61)})
        # Turning left since the cart faced 0 rad; it now faces 100° and the
        # wall is still right in front
        node._cart = (0.0, 0.0, math.radians(100))
        node._avoiding, node._avoid_dir = True, 1.0
        node._avoid_yaw0, node._avoid_start_t = 0.0, time.monotonic() - 2.0
        node._control_loop()
        assert not node._avoiding
        assert node._next_avoid == -1.0               # next turn goes the other way
        assert node._cmd_pub.msg.angular.z == 0.0     # waits instead of turning on
        assert node._cmd_pub.msg.linear.x == 0.0
    finally:
        node.destroy_node()


def test_slow_zone_does_not_spin_on_the_spot():
    def setup(user):
        node = FollowMeBreadcrumbNode()
        node._cmd_pub = Capture()
        node._mode = 'FOLLOW'
        node._uwb_distances = np.array([np.linalg.norm(np.array(user) - a) for a in ANCHORS])
        node._uwb_last_t = time.monotonic()
        node._kf_cycles = 100
        node._kf.x = np.array(user, dtype=float).reshape(2, 1)
        node._kf.P = np.eye(2) * 1e-6
        node._cart = (0.0, 0.0, 0.0)
        # Wall 0.62 m ahead of the LiDAR: slow zone, almost no forward speed left
        node._scan = scan({d: 0.62 / math.cos(math.radians(d)) for d in range(-60, 61)})
        return node

    # Straight into it or bending left: the cart keeps creeping forward (so it
    # reaches the stop zone and waits there) instead of spinning on the spot
    for user, turn_left in (((3.0, 0.0), False), ((2.0, 1.5), True)):
        node = setup(user)
        try:
            node._control_loop()
            assert node._cmd_pub.msg.linear.x == pytest.approx(0.1)
            if turn_left:
                assert node._cmd_pub.msg.angular.z > 0.5
        finally:
            node.destroy_node()


def test_mode_services_refuse_follow_without_uwb():
    from std_srvs.srv import Trigger
    from smart_cart_navigation.navigation_node import NavigationNode
    node = NavigationNode()
    try:
        now = node.get_clock().now().nanoseconds / 1e9
        node._last_target_sec = now - 5.0             # tag not heard for 5 s
        res = node._set_mode_srv('FOLLOW', Trigger.Response())
        assert not res.success and node._mode == 'IDLE'
        node._last_target_sec = now                   # tag heard just now
        res = node._set_mode_srv('FOLLOW', Trigger.Response())
        assert res.success and node._mode == 'FOLLOW'
        res = node._set_mode_srv('STOP', Trigger.Response())
        assert res.success and res.message == 'mode=STOP'
    finally:
        node.destroy_node()
