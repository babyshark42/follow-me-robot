"""
Unit tests for summon mode (Bug2-style) and the EKF input covariances
(no simulator needed).

colcon test --base-paths packages --packages-select smart_cart_behaviour \
    --pytest-args -k summon
"""

import math

import numpy as np
import pytest
import rclpy
from smart_cart_behaviour.summon_node import (body_gap, choose_side, corridor_distance,
                                              distance_to_line,
                                              SummonNode, wall_follow_command)
from smart_cart_navigation.navigation_node import NavigationNode
from smart_cart_navigation.sensor_covariance_node import wheel_twist_covariance


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def shelf(x0, x1, y, step=0.05):
    """Points along a straight shelf face from x0 to x1 at y (base_link)."""
    xs = np.arange(x0, x1 + 1e-9, step)
    return xs, np.full_like(xs, y)


def test_body_gap_is_zero_inside_and_measured_from_the_sides():
    assert body_gap(np.array([0.0]), np.array([0.0]))[0] == 0.0
    assert body_gap(np.array([0.0]), np.array([0.65]))[0] == pytest.approx(0.40)
    assert body_gap(np.array([0.85]), np.array([0.0]))[0] == pytest.approx(0.50)


def test_corridor_sees_only_what_the_cart_would_sweep():
    x, y = np.array([1.2, 1.0]), np.array([0.0, 0.6])
    # Straight ahead: the point at y = 0.6 is beside the corridor
    assert corridor_distance(x, y, 0.0, 3.0) == pytest.approx(1.2 - 0.35)
    # Towards the left (90 deg) nothing is in the way
    assert corridor_distance(x, y, math.pi / 2, 3.0) == math.inf
    # Beyond the length it is not seen
    assert corridor_distance(x, y, 0.0, 0.5) == math.inf


def test_wall_follow_keeps_going_along_a_shelf_at_the_wanted_gap():
    x, y = shelf(-1.0, 1.5, 0.65)            # shelf on the left, gap 0.40
    v, w, i = wall_follow_command(x, y, 1.0, 0.40, 1.5, 0.35, math.inf, 0.45)
    assert v == pytest.approx(0.35, abs=0.02)
    assert abs(w) < 0.05
    assert i is not None


def test_wall_follow_closes_in_when_too_far_and_backs_off_when_too_close():
    x, y = shelf(-1.0, 1.5, 1.0)             # left, gap 0.75 > 0.40
    _, w_far, _ = wall_follow_command(x, y, 1.0, 0.40, 1.5, 0.35, math.inf, 0.45)
    x, y = shelf(-1.0, 1.5, 0.40)            # left, gap 0.15 < 0.40
    _, w_near, _ = wall_follow_command(x, y, 1.0, 0.40, 1.5, 0.35, math.inf, 0.45)
    assert w_far > 0.0                       # towards the shelf (left)
    assert w_near < 0.0                      # away from it
    # Mirror image with the shelf on the right
    x, y = shelf(-1.0, 1.5, -1.0)
    _, w_far_r, _ = wall_follow_command(x, y, -1.0, 0.40, 1.5, 0.35, math.inf, 0.45)
    assert w_far_r < 0.0


def test_wall_follow_turns_round_the_end_of_a_shelf():
    # Shelf on the left that ended just behind the cart: nearest point is
    # behind-left, so the cart curves left round the end
    x, y = shelf(-1.5, -0.45, 0.65)
    v, w, _ = wall_follow_command(x, y, 1.0, 0.40, 1.5, 0.35, math.inf, 0.45)
    assert w > 0.3


def test_wall_follow_turns_on_the_spot_away_from_the_wall_in_a_corner():
    x, y = shelf(-1.0, 1.5, 0.65)
    v, w, _ = wall_follow_command(x, y, 1.0, 0.40, 1.5, 0.35, 0.3, 0.45)
    assert v == 0.0 and w < 0.0


def test_wall_follow_sticks_to_the_tracked_obstacle():
    # Shelf A behind-left (being followed) and shelf B ahead-left across a gap
    ax, ay = shelf(-1.5, -0.45, 0.65)
    bx, by = shelf(1.0, 3.0, 0.65)
    x, y = np.concatenate((ax, bx)), np.concatenate((ay, by))
    track = np.concatenate((np.ones_like(ax, bool), np.zeros_like(bx, bool)))
    _, w_tracked, i = wall_follow_command(x, y, 1.0, 0.40, 1.5, 0.35, math.inf, 0.45,
                                          track=track)
    assert i < len(ax) and w_tracked > 0.3


def test_wall_follow_arcs_towards_a_lost_wall():
    v, w, i = wall_follow_command(np.array([]), np.array([]), -1.0, 0.40, 1.5, 0.35,
                                  math.inf, 0.45)
    assert i is None and v > 0.0 and w < 0.0


def test_distance_to_line():
    assert distance_to_line((1.0, 1.0), (0.0, 0.0), (2.0, 0.0)) == pytest.approx(1.0)
    assert distance_to_line((5.0, -2.0), (0.0, 0.0), (2.0, 0.0)) == pytest.approx(2.0)


def test_summon_node_drives_only_in_summon_mode():
    node = SummonNode()
    try:
        assert node.ACTIVE_MODE == 'SUMMON'
        node._mode = 'FOLLOW'
        sent = []
        node._cmd_pub.publish = sent.append
        node._control_loop()
        assert sent == []
    finally:
        node.destroy_node()


def test_summon_is_refused_without_uwb():
    node = NavigationNode()
    try:
        from smart_cart_interfaces.srv import SetMode
        node._last_target_sec = -1e9
        res = node._set_mode_srv(SetMode.Request(mode='summon'), SetMode.Response())
        assert not res.success and res.current_mode == 'IDLE'
        node._last_target_sec = node.get_clock().now().nanoseconds / 1e9
        res = node._set_mode_srv(SetMode.Request(mode='summon'), SetMode.Response())
        assert res.success and res.current_mode == 'SUMMON'
    finally:
        node.destroy_node()


def test_wheel_odometry_is_trusted_less_for_yaw_rate_while_turning():
    straight = wheel_twist_covariance(0.0)
    turning = wheel_twist_covariance(1.0)
    assert turning[35] > straight[35]
    assert straight[0] == pytest.approx(0.05 ** 2)
    assert straight[7] < straight[0]         # no sideways motion


def test_goes_round_the_end_of_the_shelf_nearer_the_user():
    # Shelf across the way from y = -2.0 to y = 0.6: its left end is nearer,
    # so with the user straight ahead the cart turns left (shelf on its right)
    ys = np.arange(-2.0, 0.6, 0.05)
    x, y = np.full_like(ys, 1.2), ys
    assert choose_side(x, y, 0.0) == -1.0
    assert choose_side(x, -y, 0.0) == 1.0     # mirror image: turn right


def test_wall_follow_moves_the_cart_away_from_a_shelf_on_the_other_side():
    lx, ly = shelf(-1.0, 1.5, 0.65)           # followed, on the left
    _, w_alone, _ = wall_follow_command(lx, ly, 1.0, 0.40, 1.5, 0.35, math.inf, 0.45)

    def with_other(x0, x1):
        rx, ry = shelf(x0, x1, -0.35)         # 0.10 m off the right side
        return wall_follow_command(np.concatenate((lx, rx)), np.concatenate((ly, ry)),
                                   1.0, 0.40, 1.5, 0.35, math.inf, 0.45)
    # Beside the front: nose towards the followed shelf (left), slower
    v, w, _ = with_other(0.5, 1.0)
    assert w > w_alone + 0.2 and v < 0.35
    # Beside the rear: the cart pivots on its front axle, so turning right
    # swings the rear left, away from it
    _, w, _ = with_other(-0.6, -0.2)
    assert w < w_alone - 0.2
