"""Unit tests for the LQR steering (no ROS needed)."""

import numpy as np
import pytest

from smart_cart_behaviour.lqr_steering import lqr_gain, LqrSteering


def test_gain_matches_the_value_in_the_readme():
    k = lqr_gain(0.6, 0.05, 4.0, 1.0, 1.0)[0]
    assert k == pytest.approx([1.91, 1.82], abs=0.01)


def test_carrot_p_is_close_to_lqr_at_walking_speed():
    # w = 1.5 * alpha with the carrot 0.8 m ahead = -K_P [e_lat, e_head]
    k_p = np.array([1.5 / 0.8, 1.5])
    k = lqr_gain(0.6, 0.05, 4.0, 1.0, 1.0)[0]
    assert np.all(np.abs(k - k_p) / k < 0.2)


def test_errors_and_turn_direction():
    lqr = LqrSteering()
    # Trail 0.3 m to the left, parallel: cart is right of it -> turn left
    e_lat, e_head, _ = lqr.errors([(1.0, 0.3), (2.0, 0.3), (3.0, 0.3)])
    assert e_lat == pytest.approx(-0.3) and e_head == pytest.approx(0.0)
    assert lqr.command([(1.0, 0.3), (2.0, 0.3), (3.0, 0.3)], 0.6) > 0.0
    # On the trail but facing 0.2 rad left of it -> turn right
    trail = [(1.0, -0.2), (2.0, -0.4)]
    e_lat, e_head, _ = lqr.errors([(0.0, 0.0)] + trail)
    assert e_head == pytest.approx(0.197, abs=0.01)
    assert lqr.command([(0.0, 0.0)] + trail, 0.6) < 0.0
