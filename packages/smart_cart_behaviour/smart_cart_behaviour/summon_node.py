#!/usr/bin/env python3
"""
Summon mode (experimental): "come to me". The user presses a button
(/nav/set_mode SUMMON) and the cart drives to the user's UWB position until
it is `arrive_dist` away, then asks navigation_node for IDLE.

No map and no breadcrumb trail: the only knowledge is the user's position
relative to the cart (UWB, Kalman-filtered in odom, as in follow mode) and
the LiDAR scan. Shelves in the way are handled with a Bug2-style behaviour:

  GO     turn to the user and drive straight at them. A static object
         (shelf) in the corridor ahead within `wall_trigger` -> WALL. A
         person (person-sized or moving object) ahead -> stop and wait, as in
         follow mode; still there after `person_wait` s -> treat it as an
         obstacle (WALL).
  WALL   follow the obstacle's boundary at `wall_gap` with it on one side
         (side = the one that turns the cart towards the user). Remember the
         hit point H and the user's distance from it. Leave back to GO when
         closer to the user than at H (by `leave_margin`) and either
           - on the m-line (the line from where GO started to the user), as
             in Bug2, with the way to the user free, or
           - the way to the user is free for `leave_free_m` (or up to the
             user), which lets the cart leave as soon as it has rounded a
             shelf end instead of driving round the whole shelf.
         Back at H after `loop_m` of boundary: try the other side once, then
         give up (unreachable).
  DONE   within `arrive_dist` -> stop, request IDLE.
  FAILED gave up (loop twice or `max_time`) -> stop, request IDLE.

Shared with follow mode (FollowMeBreadcrumbNode): UWB trilateration and the
Kalman filter in odom, odom -> base_link from TF (stops if older than
0.5 s), LiDAR hits without the cart's own body and the user, person vs
shelf classification (size < 0.7 m or moved > 0.15 m in 1 s), the caution
speed for people ahead and stopping for people beside the cart. The safety
layer (obstacle_stop_node) stays in between as in every mode.

Known limits: odom drift over a long detour (localization:=ekf helps),
UWB through shelves (NLOS) bends the goal, and maze-like aisles can make
the boundary walk long or loop (Bug algorithms are complete only for a
static goal and a perfect position).

Topics
------
  Sub: /uwb/distances, /nav/current_mode, /scan, TF odom -> base_link
  Pub: /cmd_vel_raw          Twist
  Pub: /summon/state         String  GO | WALL_LEFT | WALL_RIGHT | WAIT |
                                     DONE | FAILED (+ reason), on change
  Client: /nav/set_mode      IDLE on arrival or failure
"""

import math

import numpy as np
import rclpy
from smart_cart_behaviour.follow_me_breadcrumb_node import (
    FollowMeBreadcrumbNode, KALMAN_WARMUP, MODE_TIMEOUT_SEC)
from smart_cart_interfaces.srv import SetMode
from std_msgs.msg import String

SUMMON_TUNING = {
    'arrive_dist':    1.0,    # m, stop this far from the user
    'summon_speed':   0.6,    # m/s, top speed in GO
    'wall_speed':     0.35,   # m/s, along a shelf
    'wall_trigger':   0.7,    # m, shelf this close ahead (bumper) -> WALL
    'wall_gap':       0.40,   # m, wanted gap between cart side and shelf
    'wall_see':       1.5,    # m, boundary points considered (gap)
    'front_turn':     0.45,   # m, in WALL: this close ahead -> turn on the spot
    'leave_margin':   0.3,    # m, leave only this much closer than at H
    'leave_free_m':   2.0,    # m, free way to the user needed to leave early
    'mline_tol':      0.3,    # m, "on the m-line"
    'loop_m':         3.0,    # m of boundary before back-at-H counts as a loop
    'person_wait':    4.0,    # s waiting for a person ahead before going round
                              # (a shelf end seen head-on is person-sized too)
    'max_time':       180.0,  # s, give up
    'min_wall_sec':   1.5,    # s in WALL before leaving is checked
}

STATIC_FIXED_M = 0.3       # hits this close to a "person" that never moved are static
CLEAR_RESET_SEC = 1.0      # way ahead clear this long -> the wait for a person restarts
LEAVE_HALF_M = 0.45        # free corridor to the user needed to leave a shelf
                           # (cart half width + 20 cm: it turns as it leaves)
WALL_TRACK_M = 0.5         # boundary point this close to the last one = same obstacle
OTHER_KEEP_M = 0.25        # WALL: least gap to things on the far side
PIVOT_X = 0.25             # driven (front) axle in base_link: the cart turns about it
CART_HALF_L = 0.35
CART_HALF_W = 0.25
CORRIDOR_HALF = 0.35       # corridor the cart sweeps (+10 cm)
TURN_IN_PLACE_RAD = math.radians(60)   # GO: turn on the spot above this


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def body_gap(x, y):
    """Gap between points (base_link) and the cart rectangle (0 inside)."""
    dx = np.maximum(np.abs(x) - CART_HALF_L, 0.0)
    dy = np.maximum(np.abs(y) - CART_HALF_W, 0.0)
    return np.hypot(dx, dy)


def corridor_distance(x, y, heading, length, half=CORRIDOR_HALF):
    """Distance along `heading` (base_link, from the cart's centre) to the
    first point in a corridor of half width `half`, ignoring points inside
    the cart; inf if none within `length` of the front of the cart."""
    if len(x) == 0:
        return math.inf
    c, s = math.cos(heading), math.sin(heading)
    along = c * x + s * y
    side = -s * x + c * y
    m = (np.abs(side) < half) & (along > CART_HALF_L) & (along < CART_HALF_L + length)
    m &= body_gap(x, y) > 0.0
    return float(np.min(along[m]) - CART_HALF_L) if np.any(m) else math.inf


def wall_follow_command(x, y, side, gap_want, see, speed, front, front_turn,
                        k_gap=1.5, k_heading=1.5, w_max=1.0, track=None):
    """(linear, angular, index of the boundary point used or None) to follow
    the boundary of the static points x, y (base_link) with it on `side`
    (+1 left, -1 right) at `gap_want`.

    Heading = tangent of the nearest boundary point (perpendicular to the
    direction to it) plus a correction towards / away from it for the gap
    error, so the cart also turns round a shelf end (the nearest point swings
    round the corner) without a separate corner state. `track` (mask) keeps
    the choice on the obstacle being followed: without it, the next shelf
    across a gap becomes the nearest point and the cart drives on past the
    end of the first instead of turning round it.
    """
    gaps = body_gap(x, y)
    m = (gaps < see) & (side * y > -0.2)
    if track is not None and np.any(m & track):
        m &= track
    if not np.any(m):                             # lost it: arc towards it
        return 0.6 * speed, side * 0.8 * w_max, None
    # Nearest point to the cart's centre: along a straight shelf that is the
    # foot of the perpendicular (every point beside the cart's flat side has
    # the same gap to its rectangle, so the gap cannot pick one)
    i = np.flatnonzero(m)[np.argmin(np.hypot(x[m], y[m]))]
    if front < front_turn:                        # inside corner: turn away
        return 0.0, -side * w_max, i
    phi = math.atan2(y[i], x[i])
    tangent = phi - side * math.pi / 2
    heading = wrap(tangent + side * k_gap * (gaps[i] - gap_want))
    heading = max(-math.pi / 2, min(math.pi / 2, heading))
    angular = k_heading * heading
    linear = speed * max(0.0, math.cos(heading))
    # Something on the other side closer than OTHER_KEEP_M (the next shelf
    # across a 1.5 m gap while turning round a shelf end): turn so that the
    # part of the cart beside it moves away, and slow down. The cart pivots
    # on its front axle (x = PIVOT_X): beside the front, turn the nose
    # towards the followed boundary; beside the rear, turn the other way,
    # which swings the rear away (turning the nose away would swing it in)
    other = (gaps < OTHER_KEEP_M) & (side * y < -0.2)
    if np.any(other):
        j = np.flatnonzero(other)[np.argmin(gaps[other])]
        push = (OTHER_KEEP_M - float(gaps[j])) / OTHER_KEEP_M
        rear = x[j] < PIVOT_X - 0.1
        angular += (-side if rear else side) * w_max * push
        linear *= 1.0 - 0.5 * push
    angular = max(-w_max, min(w_max, angular))
    return linear, angular, i


def choose_side(x, y, heading, step=math.radians(5), look=1.5):
    """Which way round the obstacle ahead: +1 = keep it on the left (turn
    right), -1 = keep it on the right (turn left). Takes the side whose first
    free direction (corridor free for `look` m) is closer to the direction
    of the user, `heading` (base_link), as TangentBug does, so the cart goes
    round the end of a shelf that is nearer the user instead of a fixed or
    random side."""
    for k in range(1, int(math.pi / step) + 1):
        left = corridor_distance(x, y, heading + k * step, look) == math.inf
        right = corridor_distance(x, y, heading - k * step, look) == math.inf
        if left != right:
            return -1.0 if left else 1.0
        if left:
            break
    return 1.0 if heading < 0.0 else -1.0


def distance_to_line(p, a, b):
    """Distance from point p to the infinite line through a and b."""
    (px, py), (ax, ay), (bx, by) = p, a, b
    lx, ly = bx - ax, by - ay
    n = math.hypot(lx, ly)
    if n < 1e-6:
        return math.hypot(px - ax, py - ay)
    return abs(lx * (py - ay) - ly * (px - ax)) / n


class SummonNode(FollowMeBreadcrumbNode):
    """Drive to the user (UWB) with Bug2-style shelf avoidance."""

    ACTIVE_MODE = 'SUMMON'

    def __init__(self):
        super().__init__('summon_node')
        for name, default in SUMMON_TUNING.items():
            setattr(self, name, self.declare_parameter(name, default).value)
        self._state_pub = self.create_publisher(String, '/summon/state', 10)
        self._mode_client = self.create_client(SetMode, '/nav/set_mode')
        self._reset_summon()

    def _reset_follow_state(self):
        super()._reset_follow_state()
        self._reset_summon()

    def _reset_summon(self):
        self._state = 'GO'
        self._state_note = ''
        self._start_t = self._now()
        self._mline_a = None           # where GO started (odom)
        self._hit = None               # hit point H (odom)
        self._hit_dist = math.inf      # user distance from H
        self._wall_side = 1.0
        self._wall_len = 0.0
        self._wall_t = 0.0
        self._wall_pt = None           # boundary point followed (odom)
        self._sides_tried = 0
        self._last_xy = None
        self._wait_since = None
        self._clear_since = None
        self._fixed = np.empty((0, 2))  # "people" that never moved (odom)
        self._still_xy = (np.empty(0), np.empty(0))
        self._published_state = None
        self._idle_requested = False

    # ── Helpers ───────────────────────────────────────────────────────────

    def _set_state(self, state, note=''):
        self._state, self._state_note = state, note
        label = f'{state} {note}'.strip()
        if label != self._published_state:
            self._published_state = label
            self._state_pub.publish(String(data=label))
            self.get_logger().info(f'[SUMMON] {label}')

    def _request_idle(self):
        if self._idle_requested or not self._mode_client.service_is_ready():
            return
        self._idle_requested = True
        self._mode_client.call_async(SetMode.Request(mode='IDLE'))

    def _classify(self, hits, now):
        """(x, y of static points, x, y of people) in base_link."""
        _, ranges, hx, hy, valid = hits
        moved = self._moved(hx, hy, valid, now)
        people = valid & (self._small_objects(ranges, hx, hy, valid, self._scan_wraps()) |
                          moved)
        if np.any(people) and len(self._fixed):
            # Person-sized things that stood still for person_wait (a box,
            # a display) are obstacles from then on
            pts = self._points_to_odom(hx[people], hy[people])
            near = np.min(np.linalg.norm(pts[:, None, :] - self._fixed[None, :, :],
                                         axis=2), axis=1) < STATIC_FIXED_M
            people[np.flatnonzero(people)[near]] = False
        static = valid & ~people
        still = people & ~moved           # person-sized but not moving (yet)
        self._still_xy = (hx[still], hy[still])
        return hx[static], hy[static], hx[people], hy[people]

    def _goal_free(self, sx, sy, goal_cart, dist):
        """Way to the user free of static points for leave_free_m (or up to
        the user)."""
        length = min(self.leave_free_m, max(0.0, dist - self.arrive_dist))
        heading = math.atan2(goal_cart[1], goal_cart[0])
        return corridor_distance(sx, sy, heading, length, LEAVE_HALF_M) == math.inf

    def _person_block(self, px, py, front_static, front_people, now):
        """'wait' while a person stands in the corridor ahead (stopped, as in
        follow mode), 'fixed' once one has stood there for person_wait s (its
        hits are static from then on), None when the way is clear of people.
        The wait only restarts after the way has been clear for
        CLEAR_RESET_SEC, so a flickering detection does not reset it."""
        if front_people < self.obstacle_stop_dist and front_people < front_static:
            self._clear_since = None
            if self._wait_since is None:
                self._wait_since = now
            if now - self._wait_since < self.person_wait:
                self.get_logger().info(f'[SUMMON] person {front_people:.2f} m ahead — waiting',
                                       throttle_duration_sec=1.0)
                self._stop()
                return 'wait'
            self._wait_since = None
            ahead = (px > 0.0) & (body_gap(px, py) < self.obstacle_stop_dist + 0.3)
            self._fixed = np.vstack((self._fixed, self._points_to_odom(px[ahead], py[ahead])))
            return 'fixed'
        if self._wait_since is not None:
            if self._clear_since is None:
                self._clear_since = now
            if now - self._clear_since > CLEAR_RESET_SEC:
                self._wait_since = self._clear_since = None
        return None

    def _enter_wall(self, goal_odom, heading, sx, sy, why):
        side = choose_side(sx, sy, heading)
        if self._sides_tried == 1:
            side = -self._wall_side         # second try: the other way round
        self._wall_side = side
        self._hit = self._cart[:2]
        self._hit_dist = math.dist(self._hit, goal_odom)
        self._wall_len = 0.0
        # Start on the obstacle that was hit (nearest point in the corridor
        # ahead), not whatever else is nearest on the chosen side: entering
        # at a shelf corner, the cart's side can face another shelf or a box
        # across the aisle, and following that one loops round the wrong
        # obstacle
        ahead = (sx > 0.0) & (np.abs(sy) < CORRIDOR_HALF + 0.2)
        if np.any(ahead):
            i = np.flatnonzero(ahead)[np.argmin(np.hypot(sx[ahead], sy[ahead]))]
            self._wall_pt = tuple(self._to_odom(sx[i], sy[i]))
        else:
            self._wall_pt = None
        self._wall_t = self._now()
        self._sides_tried += 1
        self._set_state('WALL_LEFT' if side > 0 else 'WALL_RIGHT', why)

    # ── Control loop ──────────────────────────────────────────────────────

    def _control_loop(self):
        if self._mode != self.ACTIVE_MODE:
            return
        now = self._now()
        if now - self._mode_t > MODE_TIMEOUT_SEC:
            self.get_logger().error('[MODE] no /nav/current_mode — stopping, IDLE')
            self._mode = 'IDLE'
            self._stop()
            return
        if self._state in ('DONE', 'FAILED'):
            self._stop()
            self._request_idle()
            return

        uwb_fresh = (self._uwb_distances is not None and
                     now - self._uwb_last_t < self.uwb_timeout)
        if (not uwb_fresh or not self._update_cart() or
                self._person_odom is None or self._kf_cycles < KALMAN_WARMUP or
                self._scan is None):
            self.get_logger().warn(
                f'[SUMMON] holding: uwb_fresh={uwb_fresh} '
                f'filter={self._kf_cycles}/{KALMAN_WARMUP} scan={self._scan is not None}',
                throttle_duration_sec=2.0)
            self._stop()
            return

        goal_odom = self._person_odom
        goal_cart = self._to_cart(*goal_odom)
        dist = math.hypot(*goal_cart)
        heading = math.atan2(goal_cart[1], goal_cart[0])
        cart_xy = self._cart[:2]
        if self._last_xy is not None and self._state.startswith('WALL'):
            self._wall_len += math.dist(cart_xy, self._last_xy)
        self._last_xy = cart_xy
        if self._mline_a is None:
            self._mline_a = cart_xy

        if dist <= self.arrive_dist:
            self._set_state('DONE', f'{dist:.2f} m from the user')
            self._stop()
            self._request_idle()
            return
        if now - self._start_t > self.max_time:
            self._set_state('FAILED', f'not there after {self.max_time:.0f} s')
            self._stop()
            return

        hits = self._hit_points(goal_cart)
        sx, sy, px, py = self._classify(hits, now)
        front_static = corridor_distance(sx, sy, 0.0, 3.0)
        front_people = corridor_distance(px, py, 0.0, 3.0)

        if self._state.startswith('WALL'):
            linear, angular = self._wall(goal_odom, goal_cart, dist, sx, sy, px, py,
                                         front_static, front_people, now)
        else:
            linear, angular = self._go(goal_odom, goal_cart, dist, heading, sx, sy, px, py,
                                       front_static, front_people, hits, now)
        if linear is None:
            return
        cmd = self._publish(max(0.0, min(self.max_linear_vel, linear)),
                            max(-self.max_angular_vel, min(self.max_angular_vel, angular)))
        self.get_logger().info(
            f'[SUMMON] {self._state} d={dist:.2f}m h={math.degrees(heading):.0f}° '
            f'front={front_static:.2f}/{front_people:.2f}m '
            f'vx={cmd.linear.x:.2f} wz={cmd.angular.z:.2f}', throttle_duration_sec=0.5)

    def _go(self, goal_odom, goal_cart, dist, heading, sx, sy, px, py, front_static,
            front_people, hits, now):
        block = self._person_block(px, py, front_static, front_people, now)
        if block == 'wait':
            self._set_state('WAIT', 'person ahead')
            return None, None
        if block == 'fixed':
            # Not moving away (or a box / a shelf end seen head-on): go round
            self._enter_wall(goal_odom, heading, np.concatenate((sx, px)),
                             np.concatenate((sy, py)), 'person-sized object did not move')
            return 0.0, 0.0
        if self._state != 'GO':
            self._set_state('GO')

        if front_static < self.wall_trigger and abs(heading) < TURN_IN_PLACE_RAD:
            self._enter_wall(goal_odom, heading, sx, sy, f'shelf {front_static:.2f} m ahead')
            return 0.0, 0.0

        if abs(heading) > TURN_IN_PLACE_RAD:
            return 0.0, self.kp_heading * heading
        linear = min(self.summon_speed, self.kp_linear * (dist - self.arrive_dist) + 0.1)
        linear *= max(0.0, math.cos(heading))
        linear = min(linear, math.sqrt(
            2.0 * self.stop_decel * max(0.0, dist - self.arrive_dist)))
        front = min(front_static, front_people)
        if front < self.obstacle_slow_dist:
            linear = min(linear, max(self.crawl_speed, linear * front / self.obstacle_slow_dist))
        if self._caution(goal_cart, now, hits):
            linear = min(linear, self.caution_speed)
        angular = self.kp_heading * heading
        # People beside the cart: slow / stop (as in follow mode)
        _, people = self._side_gaps(goal_cart, now, hits)
        if min(people) < self.side_keep:
            return 0.0, 0.0
        if min(people) < 0.30:
            linear = min(linear, self.caution_speed)
        return linear, angular

    def _wall(self, goal_odom, goal_cart, dist, sx, sy, px, py, front_static,
              front_people, now):
        side = self._wall_side
        # A person in the way along the shelf: wait for them; something
        # person-sized that never moves becomes part of the boundary
        if self._person_block(px, py, front_static, front_people, now) == 'wait':
            return None, None

        if now - self._wall_t > self.min_wall_sec:
            closer = dist < self._hit_dist - self.leave_margin
            free = self._goal_free(sx, sy, goal_cart, dist)
            on_mline = distance_to_line(self._cart[:2], self._mline_a,
                                        goal_odom) < self.mline_tol
            heading = math.atan2(goal_cart[1], goal_cart[0])
            # The user must be on the open side, not behind the shelf
            open_side = side * heading <= math.radians(100)
            if closer and free and open_side:
                self._mline_a = self._cart[:2]
                self._sides_tried = 0
                self._set_state('GO', 'm-line' if on_mline else 'way to the user is free')
                return 0.0, 0.0
            if (self._wall_len > self.loop_m and
                    math.dist(self._cart[:2], self._hit) < 0.5):
                if self._sides_tried >= 2:
                    self._set_state('FAILED', 'went round the obstacle on both sides')
                    self._stop()
                    return None, None
                self._enter_wall(goal_odom, heading, sx, sy, 'back at the hit point')
                return 0.0, 0.0

        # Along the boundary anything person-sized that stands still close
        # beside the cart (a small box, someone at the shelf) is kept at the
        # wall gap too, not driven into: the safety layer only looks ahead
        stx, sty = self._still_xy
        close = body_gap(stx, sty) < self.wall_gap + 0.2
        sx, sy = np.concatenate((sx, stx[close])), np.concatenate((sy, sty[close]))
        front_static = min(front_static, corridor_distance(stx[close], sty[close], 0.0, 3.0))
        track = None
        if self._wall_pt is not None and len(sx):
            pts = self._points_to_odom(sx, sy)
            track = np.hypot(pts[:, 0] - self._wall_pt[0],
                             pts[:, 1] - self._wall_pt[1]) < WALL_TRACK_M
        linear, angular, i = wall_follow_command(
            sx, sy, side, self.wall_gap, self.wall_see, self.wall_speed, front_static,
            self.front_turn, w_max=self.max_angular_vel, track=track)
        self._wall_pt = None if i is None else tuple(self._to_odom(sx[i], sy[i]))
        return linear, angular


def main(args=None):
    rclpy.init(args=args)
    node = SummonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
