#!/usr/bin/env python3
"""
Follow-me with LQR steering along the breadcrumb trail (follower:=lqr).

Same node as follow_me_breadcrumb_node (trail, Kalman filter, speed caps,
caution zone, wait-then-turn avoidance, side clearance, safety layer after
it); only the turn rate of the trail tracking (_trail_command) changes:
instead of w = kp_heading * (angle to one carrot point), LqrSteering
(lqr_steering.py) uses the sideways and heading error to the closest point
of the trail, a gain K(v) from the discrete Riccati equation, and the
trail's own turn rate v * kappa as feedforward.

Speed is the P follower's (all its caps). The linear model needs small
heading errors, so when the trail is more than lqr_max_heading off the nose
(the 90 degree turn round a shelf end, the user walking back) the cart
turns with the P command first, as follow_me_mpc_node does.

Extra parameters (config/follower.yaml): lqr_q_lat, lqr_q_head, lqr_r,
lqr_max_heading.
"""

import math

import rclpy

from smart_cart_behaviour.follow_me_breadcrumb_node import FollowMeBreadcrumbNode, point_along
from smart_cart_behaviour.lqr_steering import LqrSteering

LQR_TUNING = {
    'lqr_q_lat':       4.0,    # weight of the sideways offset [1/m^2]
    # weight of the heading error [1/rad^2]: 0.25 was the only value that
    # passed the tight route offline every time (1.0 stalled at the shelf end)
    'lqr_q_head':      0.25,
    'lqr_r':           1.0,    # weight of the turn rate [s^2/rad^2]
    'lqr_max_heading': 0.5,    # rad, trail further off the nose -> P turn
}


class FollowMeLqrNode(FollowMeBreadcrumbNode):
    """Breadcrumb follower whose steering is a gain-scheduled LQR."""

    def __init__(self):
        super().__init__('follow_me_lqr_node')
        p = {name: self.declare_parameter(name, default).value
             for name, default in LQR_TUNING.items()}
        self._lqr = LqrSteering(dt=0.05, q_lat=p['lqr_q_lat'],
                                q_head=p['lqr_q_head'], r=p['lqr_r'])
        self._max_heading = p['lqr_max_heading']
        k = self._lqr.gain(0.6)
        self.get_logger().info(
            f'[LQR] K at 0.6 m/s = [{k[0]:.2f} rad/s per m, {k[1]:.2f} 1/s]')

    def _trail_command(self, path, person_cart, distance, caution, hits):
        linear, p_angular = super()._trail_command(path, person_cart, distance, caution, hits)
        tx, ty = self._to_cart(*point_along(path, self.lookahead))
        heading = math.atan2(ty, tx)
        if abs(heading) > self._max_heading:
            self.get_logger().info(
                f'[LQR] trail {math.degrees(heading):.0f}° off the nose — P turn',
                throttle_duration_sec=0.5)
            return linear, p_angular
        trail = [self._to_cart(*q) for q in path[1:]]      # crumbs ..., user
        angular = self._lqr.command(trail, linear)
        d = self._lqr.last
        self.get_logger().info(
            f'[LQR] e_lat={d["e_lat"]:+.2f}m e_head={math.degrees(d["e_head"]):+.0f}° '
            f'κ={d["kappa"]:+.2f} → w={angular:+.2f} (P: {p_angular:+.2f})',
            throttle_duration_sec=0.5)
        return linear, angular


def main(args=None):
    rclpy.init(args=args)
    node = FollowMeLqrNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
