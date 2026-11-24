#!/usr/bin/env python3
"""
Follow-me with model predictive control along the breadcrumb trail
(follower:=mpc).

Same node as follow_me_breadcrumb_node (trail, Kalman filter, caution zone,
wait-then-turn avoidance, side clearance, safety layer after it); only the
trail tracking (_trail_command) is replaced: instead of steering at one
carrot point with a P gain, MpcTracker (mpc_tracker.py) plans v and w for
the next 2 s along the trail as a QP with

  - the speed caps of the P follower applied at every step of the plan
    (distance to the user, trail curvature, braking distance, caution),
    so the cart slows before a bend it can already see,
  - the wheel limits: |w| <= max_angular_vel, acceleration limits,
  - a soft corridor: the cart body must keep side_keep from shelf hits
    beside each planned position (people are left to the slow/stop rules).

The model is linearised for small heading errors (sin e ~ e). When the
trail turns sharply away (carrot more than mpc_max_heading off the nose,
e.g. the 90 degree turn round a shelf end, or the user walking back past
the cart) the cart re-orients with the P command and MPC takes over again
once it faces the trail. Without this gate the linear model, pushed by the
shelf corridor, turned the cart the wrong way at the shelf end in Gazebo.

If OSQP fails (twice: warm, then cold) the P command is used for that cycle.

Extra parameters (see config/follower.yaml): mpc_dt, mpc_horizon, w_lat,
w_head, w_v, w_w, w_dv, w_dw, w_slack, mpc_max_heading.
"""

import math

import numpy as np
import rclpy
from smart_cart_behaviour.follow_me_breadcrumb_node import (CART_HALF_Y_M, FollowMeBreadcrumbNode,
                                                            path_length, point_along)
from smart_cart_behaviour.mpc_tracker import MpcTracker

MPC_TUNING = {
    'mpc_dt':      0.1,     # s per plan step
    'mpc_horizon': 20,      # steps (2 s, ~1.6 m at full speed)
    'w_lat':       6.0,     # sideways offset from the trail [1/m^2]
    'w_head':      1.0,     # heading error [1/rad^2]
    'w_v':         2.0,     # speed below the cap
    'w_w':         0.5,     # turn rate away from the trail's own turn rate
    'w_dv':        0.5,     # change of speed between steps
    # change of turn rate between steps; tuned offline (mpc_offline.py) so
    # the steering is as smooth as the P follower's (lower = jerkier)
    'w_dw':        20.0,
    'w_slack':     2000.0,  # corridor violation
    'mpc_max_heading': 0.5,  # rad, carrot further off the nose -> P turn
}
OBSTACLE_RANGE_M = 3.0      # shelf hits further than this are not in the plan
ACCEL_LIMIT      = 1.0      # m/s^2, DiffDrive max_linear_acceleration
ALPHA_LIMIT      = 2.0      # rad/s^2, DiffDrive max_angular_acceleration


class FollowMeMpcNode(FollowMeBreadcrumbNode):
    """Breadcrumb follower whose trail tracking is an MPC."""

    def __init__(self):
        super().__init__('follow_me_mpc_node')
        p = {name: self.declare_parameter(name, default).value
             for name, default in MPC_TUNING.items()}
        self._tracker = MpcTracker(
            dt=p['mpc_dt'], horizon=int(p['mpc_horizon']),
            v_max=self.max_linear_vel, w_max=self.max_angular_vel,
            accel=ACCEL_LIMIT, alpha=ALPHA_LIMIT,
            half_width=CART_HALF_Y_M, keep=self.side_keep,
            w_lat=p['w_lat'], w_head=p['w_head'], w_v=p['w_v'], w_w=p['w_w'],
            w_dv=p['w_dv'], w_dw=p['w_dw'], w_slack=p['w_slack'])
        self._max_heading = p['mpc_max_heading']
        self._fallbacks = 0
        self._p_turns = 0

    def _speed_cap(self, path_len, distance, caution):
        """Cap at arc length s along the trail - the P follower's caps,
        evaluated where the cart will be instead of where it is."""
        def cap(s, kappa):
            err = path_len - s - self.follow_dist
            if err <= self.dead_zone:
                return 0.0
            v = min(self.max_linear_vel, self.kp_linear * err)
            if abs(kappa) > 1e-3:
                v = min(v, self.curve_rate / abs(kappa))
            v = min(v, math.sqrt(2.0 * self.stop_decel *
                                 max(0.0, distance - s - self.stop_at)))
            if caution:
                v = min(v, self.caution_speed)
            return v
        return cap

    def _shelf_points(self, hits):
        """Return static, larger-than-a-person hits near the cart (cart frame)."""
        if hits is None:
            return None
        _, ranges, hx, hy, valid = hits
        near = valid & (np.hypot(hx, hy) < OBSTACLE_RANGE_M)
        people = (self._small_objects(ranges, hx, hy, valid, self._scan_wraps()) |
                  self._moved(hx, hy, near))
        shelves = near & ~people
        return np.column_stack((hx[shelves], hy[shelves]))

    def _trail_command(self, path, person_cart, distance, caution, hits):
        p_cmd = super()._trail_command(path, person_cart, distance, caution, hits)
        tx, ty = self._to_cart(*point_along(path, self.lookahead))
        heading = math.atan2(ty, tx)
        if abs(heading) > self._max_heading:
            self._p_turns += 1
            self._tracker._prev_z = None          # plan no longer valid
            self.get_logger().info(
                f'[MPC] trail {math.degrees(heading):.0f}° off the nose — P turn',
                throttle_duration_sec=0.5)
            return p_cmd
        points = [(0.0, 0.0)] + [self._to_cart(*q) for q in path[1:]]
        out = self._tracker.solve(
            points, self._speed_cap(path_length(path), distance, caution),
            self._shelf_points(hits), self._last_cmd)
        info = self._tracker.last_info
        if out is None:
            self._fallbacks += 1
            self.get_logger().warn(
                f'[MPC] OSQP {info.get("status")} — P command this cycle '
                f'({self._fallbacks} so far)', throttle_duration_sec=1.0)
            return p_cmd
        self.get_logger().info(
            f'[MPC] v={out[0]:.2f} w={out[1]:.2f} (P: {p_cmd[0]:.2f}, {p_cmd[1]:.2f})  '
            f'solve {info["solve_ms"]:.1f} ms  slack {float(np.max(info["slack"])):.2f}',
            throttle_duration_sec=0.5)
        return out


def main(args=None):
    rclpy.init(args=args)
    node = FollowMeMpcNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
