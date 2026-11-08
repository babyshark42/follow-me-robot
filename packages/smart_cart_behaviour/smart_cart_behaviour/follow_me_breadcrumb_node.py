#!/usr/bin/env python3
"""
Experimental alternative to follow_me_node: follow the person's trail
(breadcrumbs) instead of driving straight at them.

The straight-line follower cuts corners: when the person walks around the
end of a shelf, the line from cart to person goes through the shelf. Here
the person's filtered position is stored in the odom frame every
CRUMB_SPACING_M, and the cart steers to a point LOOKAHEAD_M ahead along
that trail (carrot following), so it takes the same way round the shelf.

Differences to follow_me_node
-----------------------------
  - Kalman filter runs in the odom frame, where the person is close to
    stationary, so it no longer lags when the cart turns.
  - LiDAR points on the cart's own body and around the followed person are
    ignored before the obstacle checks.
  - "Front" is the corridor the cart would sweep (cart width + 10 cm), not
    a ±40° cone, so a shelf corner beside a narrow gap does not block it.
  - Avoidance turns towards the trail and stops turning as soon as the
    corridor is clear.
  - Anything in the corridor ahead, or a person-sized or moving object in a
    wide zone around it (shelves beside a narrow aisle do not count), caps
    the speed
    at CAUTION_SPEED, and a
    blocked corridor first makes the cart wait BLOCK_WAIT_SEC before it
    turns away (people crossing are seen early and are not swept by the
    cart's corners).
  - Speed is limited by the curvature of the trail ahead, and the cart
    turns away from a shelf closer than SIDE_KEEP_M beside its front half
    (a person there only slows it down or stops it),
    so it does not swing wide in a tight corner and clip the shelf end.

Topics
------
  Sub: /uwb/distances     Float32MultiArray [d0,d1,d2,d3]
  Sub: /odom              Odometry   cart pose (odom frame)
  Sub: /nav/current_mode  String
  Sub: /scan              LaserScan
  Pub: /cmd_vel_raw       Twist
  Pub: /follow/breadcrumbs  Marker  trail for RViz (frame odom)

Run instead of follow_me_node (not wired into the launch file yet), see
scripts/experiments/compare_followers.py.
"""

import math
import time
from collections import deque

import numpy as np

import rclpy
import rclpy.clock
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Float32MultiArray
from visualization_msgs.msg import Marker
from smart_cart_navigation.uwb_filter_node import ANCHORS, Kalman2D, KalmanCV

# ── Following tuning (same targets as follow_me_node) ─────────────────────
FOLLOW_DIST_M        = 1.0
CLOSE_ENOUGH_ENTER_M = 1.2
CLOSE_ENOUGH_EXIT_M  = 1.6
DEAD_ZONE_M          = 0.15
MAX_LINEAR_VEL  = 0.8
MAX_ANGULAR_VEL = 1.2
KP_LINEAR       = 0.6
KP_HEADING      = 1.5     # heading P-gain towards the lookahead point
STOP_DECEL      = 0.5     # m/s²: v ≤ √(2·a·(direct − stop)) so the cart can
STOP_AT_M       = 1.1     # always brake to STOP_AT_M from the straight-line
                          # distance (the trail can be longer than it after a
                          # bend and asks for full speed right behind the
                          # person; DiffDrive brakes at 1.0 m/s², half is gentle)
UWB_TIMEOUT_SEC = 1.0
KALMAN_WARMUP   = 20      # cycles the cart holds still while the filter settles
PERSON_Q        = 0.005   # Kalman Q in odom: a walking person moves ~0.03 m
                          # per cycle there (follow_me_node needs 0.05 in the
                          # cart frame because the person swings when it turns)
PERSON_ACCEL_STD = 1.0    # person_filter:=cv - how fast the walking speed may change

# ── Breadcrumb trail ──────────────────────────────────────────────────────
CRUMB_SPACING_M = 0.40    # drop a crumb each time the person moves this far
                          # (above the filtered UWB noise, ~0.3 m p95 at 3 m)
CRUMB_REACHED_M = 0.35    # crumb counts as passed when the cart is this close
MAX_CRUMBS      = 200     # ~50 m of trail
RECENT_CRUMBS   = 5       # last ~2 m of trail checked before adding a crumb
SKIP_SEARCH     = 20      # crumbs ahead searched for the closest one
BEHIND_DROP_M   = 1.0     # a crumb the cart is past (along the trail) and
                          # this close counts as passed
LOOKAHEAD_M     = 0.8     # carrot distance along the trail
CURVE_RATE      = 0.8     # rad/s: speed limited so v·κ stays below this
                          # (leaves 0.4 of MAX_ANGULAR_VEL to correct errors)

# ── LiDAR obstacle avoidance (same zones as follow_me_node) ───────────────
FRONT_HALF_DEG     = 40
SIDE_HALF_DEG      = 80
OBSTACLE_SLOW_DIST = 1.00
OBSTACLE_STOP_DIST = 0.60
AVOID_ANG_GAIN     = 1.8
AVOID_MIN_SEC      = 0.3     # turn at least this long once triggered
AVOID_MAX_TURN_RAD = math.pi / 2   # never turn further than this in one go:
                                   # the rear swings out when turning on the
                                   # spot, and a cart facing backwards has lost
                                   # the trail; wait again, then try the other way
BLOCK_WAIT_SEC     = 2.0     # blocked: stand still this long before turning
                             # (a person walking past clears by then; turning
                             # on the spot swings the cart's corners into them)
CAUTION_AHEAD_M    = 1.5     # anything up to this far ahead of the bumper ...
CAUTION_HALF_Y_M   = 0.8     # ... and this far either side caps the speed
CAUTION_SPEED      = 0.3     # m/s: stops within ~5 cm, for people stepping in
STATIC_AGE_SEC     = 1.0     # outside the corridor only hits that moved since
STATIC_MATCH_M     = 0.15    # a scan this old count (a shelf beside a narrow
                             # aisle would hold the cart at 0.3 m/s all along
                             # it; a person walking at 0.4 m/s moves 0.4 m)
CLUSTER_GAP_M      = 0.2     # neighbouring hits closer than this are one object
OCCLUDER_M         = 0.15    # a neighbour beam this much nearer hides an object's end
PERSON_SIZE_M      = 0.7     # objects smaller than this count as people even
                             # when standing still (someone waiting to cross)
TRAIL_SIDE_RAD     = 0.1     # carrot this far off-axis decides the turn side
CRAWL_SPEED        = 0.1     # m/s: least forward speed in the slow zone; with
                             # less, the blend only spins the cart on the spot
                             # (the stop zone and the 90° turn limit never kick in)

# ── LiDAR point filters ───────────────────────────────────────────────────
LIDAR_X_M          = 0.25          # lidar_joint origin in base_link
SELF_HALF_X_M      = 0.40          # cart 0.70 x 0.50 m + 5 cm margin
SELF_HALF_Y_M      = 0.30
PERSON_MASK_M      = 0.45          # person radius 0.22 m + UWB error
CORRIDOR_HALF_Y_M  = 0.35          # cart half width 0.25 m + 10 cm

# ── Side clearance (front half of the cart) ───────────────────────────────
CART_HALF_Y_M      = 0.29          # body 0.25 m, wheels reach 0.29 m
SIDE_X_RANGE_M     = (0.0, 0.70)   # base_link x: front half + 0.35 m ahead.
                                   # The cart pivots on the front axle, so
                                   # turning away only clears the front half
SIDE_KEEP_M        = 0.12          # keep at least this gap beside the cart
SIDE_PUSH_RATE     = 0.8           # rad/s turn-away at zero gap
SIDE_PERSON_SLOW_M = 0.30          # a person (small or moving) this close beside
                                   # the cart: v ≤ CAUTION_SPEED, closer than
                                   # SIDE_KEEP_M: stop. No turning away - the
                                   # cart cannot move sideways, turning only
                                   # swings its nose towards someone else


def trilaterate(d):
    """Least-squares position of the tag in the cart frame, or None."""
    x0, y0 = ANCHORS[0]
    A = [[2.0 * (xi - x0), 2.0 * (yi - y0)] for xi, yi in ANCHORS[1:]]
    b = [d[0]**2 - di**2 - x0**2 + xi**2 - y0**2 + yi**2
         for (xi, yi), di in zip(ANCHORS[1:], d[1:])]
    sol = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)[0]
    return sol if np.all(np.isfinite(sol)) else None


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def point_along(path, dist):
    """Point at arc length `dist` along a polyline (list of (x, y))."""
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        seg = math.hypot(bx - ax, by - ay)
        if seg >= dist and seg > 0.0:
            t = dist / seg
            return ax + t * (bx - ax), ay + t * (by - ay)
        dist -= seg
    return path[-1]


def path_length(path):
    return sum(math.hypot(bx - ax, by - ay)
               for (ax, ay), (bx, by) in zip(path, path[1:]))


class FollowMeBreadcrumbNode(Node):

    def __init__(self):
        super().__init__('follow_me_breadcrumb_node')

        self._mode          = 'IDLE'
        self._uwb_distances = None
        self._uwb_last_t    = 0.0
        self._cart          = None          # (x, y, yaw) in odom
        self._scan          = None
        self._scan_history  = deque()       # (t, hits in odom), last ~1 s
        # rw = random walk (Kalman2D), cv = constant velocity (KalmanCV)
        self._filter_kind   = self.declare_parameter('person_filter', 'rw').value
        self._kf            = self._new_filter()
        self._kf_cycles     = 0
        self._crumbs        = deque(maxlen=MAX_CRUMBS)
        self._is_close      = False
        self._avoiding      = False
        self._avoid_start_t = 0.0
        self._avoid_dir     = 1.0
        self._avoid_yaw0    = 0.0           # odom yaw when the turn started
        self._next_avoid    = None          # side forced for the next turn
        self._blocked_since = None

        self.create_subscription(String, '/nav/current_mode', self._mode_cb, 10)
        self.create_subscription(Float32MultiArray, '/uwb/distances', self._uwb_cb, 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)

        self._cmd_pub    = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self._marker_pub = self.create_publisher(Marker, '/follow/breadcrumbs', 10)

        self.create_timer(
            0.05, self._control_loop,
            clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

        self.get_logger().info('Follow-Me (breadcrumb trail) started.')

    def _new_filter(self):
        if self._filter_kind == 'cv':
            return KalmanCV(dt=0.05, accel_std=PERSON_ACCEL_STD)
        kf = Kalman2D()
        kf.Q = np.eye(2) * PERSON_Q
        return kf

    # ── Callbacks ─────────────────────────────────────────────────────────

    def _mode_cb(self, msg: String):
        new_mode = msg.data.strip().upper()
        if new_mode == self._mode:
            return
        self.get_logger().info(f'[MODE] {self._mode} → {new_mode}')
        self._mode = new_mode
        if new_mode != 'FOLLOW':
            self._cmd_pub.publish(Twist())
        else:
            self._kf        = self._new_filter()
            self._kf_cycles = 0
            self._crumbs.clear()
            self._is_close  = False
            self._avoiding  = False

    def _uwb_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            self._uwb_distances = np.array(msg.data[:4], dtype=float)
            self._uwb_last_t    = time.monotonic()

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose
        self._cart = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _scan_cb(self, msg: LaserScan):
        self._scan = msg
        self._remember_scan(time.monotonic())

    def _remember_scan(self, now):
        """Keep the hits in odom every 0.25 s to tell moving things from
        shelves."""
        if self._cart is None or (self._scan_history and
                                  now - self._scan_history[-1][0] < 0.25):
            return
        _, _, hx, hy, valid = self._hit_points((math.inf, math.inf))
        self._scan_history.append((now, self._points_to_odom(hx[valid], hy[valid])))
        while (len(self._scan_history) > 1 and
               now - self._scan_history[1][0] >= STATIC_AGE_SEC):
            self._scan_history.popleft()

    # ── Frames ────────────────────────────────────────────────────────────

    def _to_odom(self, px, py):
        cx, cy, cyaw = self._cart
        c, s = math.cos(cyaw), math.sin(cyaw)
        return cx + c * px - s * py, cy + s * px + c * py

    def _to_cart(self, ox, oy):
        cx, cy, cyaw = self._cart
        c, s = math.cos(cyaw), math.sin(cyaw)
        dx, dy = ox - cx, oy - cy
        return c * dx + s * dy, -s * dx + c * dy

    # ── LiDAR ─────────────────────────────────────────────────────────────

    def _hit_points(self, person_cart):
        """(angles, ranges, hx, hy, valid): scan hits in base_link, with the
        cart's own body and the followed person marked invalid."""
        scan   = self._scan
        ranges = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        valid  = (np.isfinite(ranges) &
                  (ranges >= scan.range_min) & (ranges <= scan.range_max))
        finite = np.where(np.isfinite(ranges), ranges, 0.0)   # inf*cos(90°) = nan
        hx = LIDAR_X_M + finite * np.cos(angles)
        hy = finite * np.sin(angles)
        valid &= ~((np.abs(hx) < SELF_HALF_X_M) & (np.abs(hy) < SELF_HALF_Y_M))
        valid &= np.hypot(hx - person_cart[0], hy - person_cart[1]) > PERSON_MASK_M
        return angles, ranges, hx, hy, valid

    def _side_gaps(self, person_cart, now=None):
        """((left, right) gap to shelves beside the front half, (left, right)
        gap to people beside the whole cart). People = person-sized or moving
        objects; a person beside the rear half matters while the cart drives
        past them, a shelf there does not (turning cannot help)."""
        if self._scan is None:
            return (math.inf, math.inf), (math.inf, math.inf)
        _, ranges, hx, hy, valid = self._hit_points(person_cart)
        beside = valid & (hx >= SIDE_X_RANGE_M[0]) & (hx <= SIDE_X_RANGE_M[1])
        along  = valid & (hx >= -SELF_HALF_X_M) & (hx <= SIDE_X_RANGE_M[1])
        people = along & (self._small_objects(ranges, hx, hy, valid) |
                          self._moved(hx, hy, along, now))

        def gap(m):
            return float(np.min(np.abs(hy[m])) - CART_HALF_Y_M) if np.any(m) else math.inf

        shelves = beside & ~people
        return ((gap(shelves & (hy > 0.0)), gap(shelves & (hy < 0.0))),
                (gap(people & (hy > 0.0)), gap(people & (hy < 0.0))))

    def _moved(self, hx, hy, mask, now=None):
        """Hits in `mask` more than STATIC_MATCH_M from every hit of the scan
        STATIC_AGE_SEC ago (all of them while there is no such scan yet)."""
        moved = np.zeros_like(mask)
        if not np.any(mask):
            return moved
        now = time.monotonic() if now is None else now
        if (not self._scan_history or
                now - self._scan_history[0][0] < STATIC_AGE_SEC or
                len(self._scan_history[0][1]) == 0):
            moved[mask] = True
            return moved
        old  = self._scan_history[0][1]
        pts  = self._points_to_odom(hx[mask], hy[mask])
        gaps = np.min(np.linalg.norm(pts[:, None, :] - old[None, :, :], axis=2), axis=1)
        moved[np.flatnonzero(mask)] = gaps > STATIC_MATCH_M
        return moved

    def _points_to_odom(self, hx, hy):
        cx, cy, cyaw = self._cart
        c, s = math.cos(cyaw), math.sin(cyaw)
        return np.column_stack((cx + c * hx - s * hy, cy + s * hx + c * hy))

    @staticmethod
    def _small_objects(ranges, hx, hy, valid):
        """Mask of hits that belong to an object smaller than PERSON_SIZE_M
        (hits split into objects by gaps between neighbouring beams). An
        object cut short by something nearer at either end (the cart's own
        anchor masts and basket hide most of a shelf beside it) has an
        unknown size and does not count."""
        small = np.zeros_like(valid)
        idx = np.flatnonzero(valid)
        if len(idx) == 0:
            return small
        pts    = np.column_stack((hx[idx], hy[idx]))
        breaks = ((np.diff(idx) > 2) |
                  (np.linalg.norm(np.diff(pts, axis=0), axis=1) > CLUSTER_GAP_M))
        labels = np.concatenate(([0], np.cumsum(breaks)))
        n = len(ranges)
        for k in range(labels[-1] + 1):
            members = idx[labels == k]
            span = (pts[labels == k].max(axis=0) - pts[labels == k].min(axis=0))
            if math.hypot(*span) >= PERSON_SIZE_M:
                continue
            occluded = False
            for end, step in ((members[0], -1), (members[-1], 1)):
                for j in (end + step, end + 2 * step):
                    r = ranges[j % n]
                    if np.isfinite(r) and r < ranges[end] - OCCLUDER_M:
                        occluded = True
            if not occluded:
                small[members] = True
        return small

    def _caution(self, person_cart, now=None):
        """Why the speed is capped ('corridor', 'person-sized', 'moving'), or
        None: something in the corridor ahead of the bumper, or a person-sized
        or moving object in the wide zone around it."""
        if self._scan is None:
            return None
        _, ranges, hx, hy, valid = self._hit_points(person_cart)
        front = SELF_HALF_X_M - 0.05                  # bumper, base_link x
        zone  = (valid & (hx > front) & (hx < front + CAUTION_AHEAD_M) &
                 (np.abs(hy) < CAUTION_HALF_Y_M))
        if np.any(zone & (np.abs(hy) < CORRIDOR_HALF_Y_M)):
            return 'corridor'
        if not np.any(zone):
            return None
        small = zone & self._small_objects(ranges, hx, hy, valid)
        if np.any(small):
            i = int(np.flatnonzero(small)[np.argmin(np.hypot(hx[small], hy[small]))])
            return (f'person-sized at ({hx[i]:.2f},{hy[i]:.2f}), user at '
                    f'({person_cart[0]:.2f},{person_cart[1]:.2f})')
        return 'moving' if np.any(self._moved(hx, hy, zone, now)) else None

    def _obstacle_sectors(self, person_cart):
        """(min_front, min_left, min_right) without self hits and the person."""
        if self._scan is None:
            return math.inf, math.inf, math.inf
        angles, ranges, hx, hy, valid = self._hit_points(person_cart)

        def sector(lo, hi):
            m = valid & (angles >= math.radians(lo)) & (angles <= math.radians(hi))
            return float(np.min(ranges[m])) if np.any(m) else math.inf

        # Front = corridor the cart sweeps when driving straight, not a cone:
        # a cone also catches shelf corners beside the cart in a narrow gap
        # and then never reports clear
        ahead = valid & (hx > SELF_HALF_X_M) & (np.abs(hy) < CORRIDOR_HALF_Y_M)
        front = float(np.min(hx[ahead]) - LIDAR_X_M) if np.any(ahead) else math.inf

        f, s = FRONT_HALF_DEG, SIDE_HALF_DEG
        return front, sector(f, s), sector(-s, -f)

    # ── Trail ─────────────────────────────────────────────────────────────

    def _update_trail(self, person_odom):
        # New crumb only once the person is CRUMB_SPACING_M from the last few:
        # a standing person's estimate jitters by ~0.3 m and would otherwise
        # pile up a zigzag that makes the trail metres longer than it is
        recent = list(self._crumbs)[-RECENT_CRUMBS:]
        if all(math.dist(c, person_odom) >= CRUMB_SPACING_M for c in recent):
            self._crumbs.append(person_odom)

        # Skip to the closest of the next few crumbs (cart may have cut a
        # little), then drop every crumb the cart has reached
        cart_xy = self._cart[:2]
        ahead   = list(self._crumbs)[:SKIP_SEARCH]
        if ahead:
            closest = min(range(len(ahead)), key=lambda i: math.dist(ahead[i], cart_xy))
            for _ in range(closest):
                self._crumbs.popleft()
        while self._crumbs and math.dist(self._crumbs[0], cart_xy) < CRUMB_REACHED_M:
            self._crumbs.popleft()

        # A crumb the cart drove past slightly off-line (> CRUMB_REACHED_M)
        # would put the carrot behind it and make it circle back. "Past" is
        # measured along the trail (c0 -> c1), not from the cart's heading,
        # which swings around while it turns on the spot
        while len(self._crumbs) >= 2:
            (x0, y0), (x1, y1) = self._crumbs[0], self._crumbs[1]
            along = (cart_xy[0] - x0) * (x1 - x0) + (cart_xy[1] - y0) * (y1 - y0)
            if along <= 0.0 or math.dist(self._crumbs[0], cart_xy) > BEHIND_DROP_M:
                break
            self._crumbs.popleft()

    def _publish_trail(self, path):
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp    = self.get_clock().now().to_msg()
        m.ns, m.id        = 'breadcrumbs', 0
        m.type, m.action  = Marker.LINE_STRIP, Marker.ADD
        m.scale.x         = 0.04
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.6, 0.0, 1.0
        m.pose.orientation.w = 1.0
        m.points = [Point(x=x, y=y, z=0.05) for x, y in path]
        self._marker_pub.publish(m)

    # ── Control loop ──────────────────────────────────────────────────────

    def _control_loop(self):
        if self._mode != 'FOLLOW':
            return

        uwb_fresh = (self._uwb_distances is not None and
                     time.monotonic() - self._uwb_last_t < UWB_TIMEOUT_SEC)
        if not uwb_fresh or self._cart is None:
            self._cmd_pub.publish(Twist())
            return

        raw = trilaterate(self._uwb_distances)
        if raw is None:
            self._cmd_pub.publish(Twist())
            return

        # Filter in odom: the person barely moves there between cycles
        person_odom = tuple(self._kf.update(self._to_odom(*raw)))
        self._kf_cycles += 1
        if self._kf_cycles < KALMAN_WARMUP:
            self._cmd_pub.publish(Twist())
            return

        self._update_trail(person_odom)
        path = [self._cart[:2], *self._crumbs, person_odom]
        self._publish_trail(path)

        person_cart = self._to_cart(*person_odom)
        distance    = math.hypot(*person_cart)

        # ── Hold still near the person (same hysteresis as follow_me_node)
        if self._is_close:
            self._is_close = distance <= CLOSE_ENOUGH_EXIT_M
        elif distance < CLOSE_ENOUGH_ENTER_M:
            self._is_close = True
            self._avoiding = False
        if self._is_close:
            self._cmd_pub.publish(Twist())
            return

        # ── Carrot on the trail; speed from the distance along the trail
        tx, ty  = self._to_cart(*point_along(path, LOOKAHEAD_M))
        heading = math.atan2(ty, tx)
        error   = path_length(path) - FOLLOW_DIST_M

        trail_linear  = min(MAX_LINEAR_VEL, KP_LINEAR * error) if error > DEAD_ZONE_M else 0.0
        trail_linear *= max(0.0, math.cos(heading))
        trail_angular = KP_HEADING * heading

        # Slow down before bends: pure-pursuit curvature κ = 2·sin(α)/d to
        # the carrot and to a point twice as far, v ≤ CURVE_RATE / κ
        kappa = 0.0
        for ahead in (LOOKAHEAD_M, 2.0 * LOOKAHEAD_M):
            px, py = self._to_cart(*point_along(path, ahead))
            d = math.hypot(px, py)
            if d > 0.1:
                kappa = max(kappa, 2.0 * abs(py) / (d * d))   # 2·sin(α)/d
        if kappa > 1e-3:
            trail_linear = min(trail_linear, CURVE_RATE / kappa)
        trail_linear = min(trail_linear, math.sqrt(
            2.0 * STOP_DECEL * max(0.0, distance - STOP_AT_M)))
        caution = self._caution(person_cart)
        if caution:
            trail_linear = min(trail_linear, CAUTION_SPEED)
            self.get_logger().info(f'[CAUTION] {caution} ahead — {CAUTION_SPEED} m/s',
                                   throttle_duration_sec=0.5)

        # ── LiDAR obstacle avoidance
        # Same zones as follow_me_node, but turn towards the trail (the person
        # walked there, so it is known to be free) and leave the turn as soon
        # as the corridor is clear (checking only once a second, as follow_me_node
        # used to, misses narrow openings while spinning at 1.2 rad/s)
        min_front, min_left, min_right = self._obstacle_sectors(person_cart)
        if abs(heading) > TRAIL_SIDE_RAD:
            side = 1.0 if heading > 0.0 else -1.0
        else:
            side = 1.0 if min_left >= min_right else -1.0

        if (self._avoiding and min_front >= OBSTACLE_SLOW_DIST and
                time.monotonic() - self._avoid_start_t >= AVOID_MIN_SEC):
            self._avoiding = False
            self.get_logger().info('[AVOID] Path clear — back on the trail.')

        if self._avoiding:
            turned = self._cart[2] - self._avoid_yaw0
            if abs(math.atan2(math.sin(turned), math.cos(turned))) > AVOID_MAX_TURN_RAD:
                self._avoiding      = False
                self._blocked_since = time.monotonic()
                self._next_avoid    = -self._avoid_dir
                self.get_logger().warn('[AVOID] Turned 90° and still blocked — waiting')

        waiting = False
        if self._avoiding:
            linear, angular = 0.0, self._avoid_dir * MAX_ANGULAR_VEL
        elif min_front < OBSTACLE_STOP_DIST:
            now = time.monotonic()
            if self._blocked_since is None:
                self._blocked_since = now
                self.get_logger().warn(
                    f'[BLOCKED] Obstacle at {min_front:.2f}m — waiting')
            if now - self._blocked_since < BLOCK_WAIT_SEC:
                waiting = True
                linear, angular = 0.0, 0.0
            else:
                self._blocked_since = None
                self._avoiding      = True
                self._avoid_start_t = now
                self._avoid_dir     = self._next_avoid or side
                self._avoid_yaw0    = self._cart[2]
                self._next_avoid    = None
                self.get_logger().warn(
                    f'[AVOID] Obstacle at {min_front:.2f}m — turning '
                    f'{"LEFT" if self._avoid_dir > 0 else "RIGHT"}')
                linear, angular = 0.0, self._avoid_dir * MAX_ANGULAR_VEL
        elif min_front < OBSTACLE_SLOW_DIST:
            proximity = 1.0 - (min_front - OBSTACLE_STOP_DIST) / (
                OBSTACLE_SLOW_DIST - OBSTACLE_STOP_DIST)
            linear    = trail_linear * (1.0 - proximity)
            if trail_linear > CRAWL_SPEED:
                linear = max(linear, CRAWL_SPEED)
            angular   = (1.0 - proximity) * trail_angular + proximity * side * AVOID_ANG_GAIN
            self.get_logger().warn(
                f'[LIDAR] Slow zone  front={min_front:.2f}m  '
                f'L={min_left:.2f}m  R={min_right:.2f}m',
                throttle_duration_sec=0.3)
        else:
            linear, angular = trail_linear, trail_angular
        if min_front >= OBSTACLE_STOP_DIST:
            self._blocked_since = None
        if min_front >= OBSTACLE_SLOW_DIST:
            self._next_avoid = None

        # Keep a gap beside the front half (not while turning or waiting):
        # steer away from shelves, but only slow down or stop for people
        if not self._avoiding and not waiting:
            (gap_left, gap_right), people = self._side_gaps(person_cart)
            person_gap = min(people)
            if person_gap < SIDE_KEEP_M:
                linear, angular = 0.0, 0.0
                self.get_logger().warn(
                    f'[SIDE] person {person_gap:.2f}m beside — stopping',
                    throttle_duration_sec=0.5)
            elif person_gap < SIDE_PERSON_SLOW_M:
                linear = min(linear, CAUTION_SPEED)
                self.get_logger().warn(
                    f'[SIDE] person {person_gap:.2f}m beside — slowing',
                    throttle_duration_sec=0.5)
            for gap, away in ((gap_left, -1.0), (gap_right, 1.0)):
                if gap < SIDE_KEEP_M:
                    push     = (SIDE_KEEP_M - max(gap, 0.0)) / SIDE_KEEP_M
                    angular += away * SIDE_PUSH_RATE * push
                    linear  *= 1.0 - 0.5 * push
                    self.get_logger().warn(
                        f'[SIDE] {"left" if away < 0 else "right"} gap {gap:.2f}m '
                        f'— easing away', throttle_duration_sec=0.5)

        cmd           = Twist()
        cmd.linear.x  = max(0.0, min(MAX_LINEAR_VEL, linear))
        cmd.angular.z = max(-MAX_ANGULAR_VEL, min(MAX_ANGULAR_VEL, angular))
        self._cmd_pub.publish(cmd)

        self.get_logger().info(
            f'[TRAIL] crumbs={len(self._crumbs)}  path={error + FOLLOW_DIST_M:.2f}m  '
            f'direct={distance:.2f}m  heading={math.degrees(heading):.0f}°  '
            f'vx={cmd.linear.x:.2f}  wz={cmd.angular.z:.2f}',
            throttle_duration_sec=0.5)


def main(args=None):
    rclpy.init(args=args)
    node = FollowMeBreadcrumbNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
