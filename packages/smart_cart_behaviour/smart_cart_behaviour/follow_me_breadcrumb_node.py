#!/usr/bin/env python3
"""
Follow-me controller (default, follower:=breadcrumb): follow the user's
trail (breadcrumbs) instead of driving straight at them.

The straight-line follower (follow_me_node) cuts corners: when the person
walks around the end of a shelf, the line from cart to person goes through
the shelf. Here the person's filtered position is stored in the odom frame
every CRUMB_SPACING_M, and the cart steers to a point `lookahead` ahead
along that trail (carrot following), so it takes the same way round the
shelf. follow_me_mpc_node replaces only the trail tracking (_trail_command)
with an MPC; everything else is shared.

Differences to follow_me_node
-----------------------------
  - Kalman filter runs in the odom frame, where the person is close to
    stationary, so it no longer lags when the cart turns. It is updated once
    per UWB measurement (in the callback, with the cart pose at that time).
  - LiDAR points on the cart's own body and around the followed person are
    ignored before the obstacle checks.
  - "Front" is the corridor the cart would sweep (cart width + 10 cm), not
    a ±40° cone, so a shelf corner beside a narrow gap does not block it.
  - Avoidance turns towards the trail and stops turning as soon as the
    corridor is clear.
  - Anything in the corridor ahead, or a person-sized or moving object in a
    wide zone around it (shelves beside a narrow aisle do not count), caps
    the speed at `caution_speed`, and a blocked corridor first makes the
    cart wait `block_wait` s before it turns away (people crossing are seen
    early and are not swept by the cart's corners).
  - Speed is limited by the curvature of the trail ahead, and the cart
    turns away from a shelf closer than `side_keep` beside its front half
    (a person there only slows it down or stops it), so it does not swing
    wide in a tight corner and clip the shelf end.

Time is the node clock (sim time under Gazebo), so waits and timeouts do
not depend on the real-time factor. If /nav/current_mode stops arriving
(navigation_node died) the cart stops after MODE_TIMEOUT_SEC.

Topics / TF
-----------
  Sub: /uwb/distances     smart_cart_interfaces/UwbRanges
  Sub: /nav/current_mode  String (2 Hz heartbeat)
  Sub: /scan              LaserScan
  TF:  odom -> base_link  cart pose;  base_link -> lidar_link  LiDAR offset
  Pub: /cmd_vel_raw       Twist
  Pub: /follow/breadcrumbs  Marker  trail for RViz (frame odom)

Parameters: see TUNING below and config/follower.yaml.
"""

from collections import deque
import math

from geometry_msgs.msg import Point, Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from smart_cart_interfaces.msg import UwbRanges
from smart_cart_navigation.person_filter import ANCHORS, Kalman2D, KalmanCV
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

# ── Tuning: ROS parameters (name: default) ────────────────────────────────
TUNING = {
    # Following (same targets as follow_me_node)
    'follow_dist':        1.0,    # m, wanted distance along the trail
    'close_enter':        1.2,    # m, hold still below this straight-line distance
    'close_exit':         1.6,    # m, ... until the user is this far again
    'dead_zone':          0.15,   # m, no forward speed for smaller errors
    'max_linear_vel':     0.8,    # m/s
    'max_angular_vel':    1.2,    # rad/s
    'kp_linear':          0.6,    # 1/s, speed per metre of trail error
    'kp_heading':         1.5,    # 1/s, turn rate per rad to the lookahead point
    # v ≤ √(2·a·(direct − stop)) so the cart can always brake to `stop_at`
    # from the straight-line distance (the trail can be longer than it after
    # a bend and asks for full speed right behind the person; DiffDrive
    # brakes at 1.0 m/s², half is gentle)
    'stop_decel':         0.5,    # m/s²
    'stop_at':            1.1,    # m
    'uwb_timeout':        1.0,    # s without UWB -> stop
    'lookahead':          0.8,    # m, carrot distance along the trail
    # speed limited so v·κ stays below this (leaves 0.4 of max_angular_vel
    # to correct errors)
    'curve_rate':         0.8,    # rad/s
    # LiDAR obstacle zones (same as follow_me_node)
    'obstacle_slow_dist': 1.0,    # m
    'obstacle_stop_dist': 0.6,    # m
    # blocked: stand still this long before turning (a person walking past
    # clears by then; turning on the spot swings the cart's corners into them)
    'block_wait':         2.0,    # s
    'caution_speed':      0.3,    # m/s: stops within ~5 cm, for people stepping in
    'side_keep':          0.12,   # m, keep at least this gap beside the cart
    # least forward speed in the slow zone; with less, the blend only spins
    # the cart on the spot (the stop zone and the 90° turn limit never kick in)
    'crawl_speed':        0.1,    # m/s
}

MODE_TIMEOUT_SEC = 1.5    # no /nav/current_mode (2 Hz) for this long -> IDLE
CART_TF_TIMEOUT  = 0.5    # odom -> base_link older than this -> stop
KALMAN_WARMUP    = 20     # measurements the cart holds still while the filter settles
PERSON_Q         = 0.005  # Kalman Q in odom: a walking person moves ~0.03 m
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

# ── LiDAR obstacle avoidance ──────────────────────────────────────────────
FRONT_HALF_DEG     = 40
SIDE_HALF_DEG      = 80
AVOID_ANG_GAIN     = 1.8
AVOID_MIN_SEC      = 0.3     # turn at least this long once triggered
AVOID_MAX_TURN_RAD = math.pi / 2   # never turn further than this in one go:
                                   # the rear swings out when turning on the
                                   # spot, and a cart facing backwards has lost
                                   # the trail; wait again, then try the other way
CAUTION_AHEAD_M    = 1.5     # anything up to this far ahead of the bumper ...
CAUTION_HALF_Y_M   = 0.8     # ... and this far either side caps the speed
STATIC_AGE_SEC     = 1.0     # outside the corridor only hits that moved since
STATIC_MATCH_M     = 0.15    # a scan this old count (a shelf beside a narrow
                             # aisle would hold the cart at 0.3 m/s all along
                             # it; a person walking at 0.4 m/s moves 0.4 m)
CLUSTER_GAP_M      = 0.2     # neighbouring hits closer than this are one object
OCCLUDER_M         = 0.15    # a neighbour beam this much nearer hides an object's end
PERSON_SIZE_M      = 0.7     # objects smaller than this count as people even
                             # when standing still (someone waiting to cross)
TRAIL_SIDE_RAD     = 0.1     # carrot this far off-axis decides the turn side

# ── LiDAR point filters ───────────────────────────────────────────────────
LIDAR_X_M          = 0.25          # lidar_joint x in base_link (until TF has it);
                                   # also the reference x that r_f is measured
                                   # from, whatever the sensor layout, so the
                                   # obstacle distances mean the same with the
                                   # LiDAR in the bumper (x = 0.40)
SELF_HALF_X_M      = 0.40          # cart 0.70 x 0.50 m + 5 cm margin
SELF_HALF_Y_M      = 0.30
PERSON_MASK_M      = 0.45          # person radius 0.22 m + UWB error
CORRIDOR_HALF_Y_M  = 0.35          # cart half width 0.25 m + 10 cm

# ── Side clearance (front half of the cart) ───────────────────────────────
CART_HALF_Y_M      = 0.29          # body 0.25 m, wheels reach 0.29 m
SIDE_X_RANGE_M     = (0.0, 0.70)   # base_link x: front half + 0.35 m ahead.
                                   # The cart pivots on the front axle, so
                                   # turning away only clears the front half
SIDE_PUSH_RATE     = 0.8           # rad/s turn-away at zero gap
SIDE_PERSON_SLOW_M = 0.30          # a person (small or moving) this close beside
                                   # the cart: v ≤ caution_speed, closer than
                                   # side_keep: stop. No turning away - the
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
    """Yaw of a quaternion (x, y, z, w attributes)."""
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
    """Length of a polyline (list of (x, y))."""
    return sum(math.hypot(bx - ax, by - ay)
               for (ax, ay), (bx, by) in zip(path, path[1:]))


class FollowMeBreadcrumbNode(Node):
    """Carrot following along the user's trail, with LiDAR avoidance."""

    ACTIVE_MODE = 'FOLLOW'      # navigation mode in which this node drives

    def __init__(self, node_name='follow_me_breadcrumb_node'):
        super().__init__(node_name)

        for name, default in TUNING.items():
            setattr(self, name, self.declare_parameter(name, default).value)
        # rw = random walk (Kalman2D), cv = constant velocity (KalmanCV)
        self._filter_kind   = self.declare_parameter('person_filter', 'rw').value

        self._mode          = 'IDLE'
        self._mode_t        = self._now()
        self._uwb_distances = None
        self._uwb_last_t    = -math.inf
        self._uwb_stamp     = None
        self._person_odom   = None          # filtered user position in odom
        self._cart          = None          # (x, y, yaw) in odom
        self._lidar_x       = LIDAR_X_M
        self._scan          = None
        self._last_cmd      = (0.0, 0.0)
        self._reset_follow_state()

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_subscription(String, '/nav/current_mode', self._mode_cb, 10)
        self.create_subscription(UwbRanges, '/uwb/distances', self._uwb_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)

        self._cmd_pub    = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self._marker_pub = self.create_publisher(Marker, '/follow/breadcrumbs', 10)

        self.create_timer(0.05, self._control_loop)
        self._lidar_timer = self.create_timer(1.0, self._lookup_lidar_offset)

        self.get_logger().info(f'Follow-Me ({self.get_name()}) started.')

    def _reset_follow_state(self):
        """Everything that must not carry over into a new FOLLOW session."""
        self._kf            = self._new_filter()
        self._kf_cycles     = 0
        self._person_odom   = None
        self._crumbs        = deque(maxlen=MAX_CRUMBS)
        self._scan_history  = deque()       # (t, hits in odom), last ~1 s
        self._is_close      = False
        self._avoiding      = False
        self._avoid_start_t = 0.0
        self._avoid_dir     = 1.0
        self._avoid_yaw0    = 0.0           # odom yaw when the turn started
        self._next_avoid    = None          # side forced for the next turn
        self._blocked_since = None

    def _new_filter(self):
        if self._filter_kind == 'cv':
            return KalmanCV(dt=0.05, accel_std=PERSON_ACCEL_STD)
        kf = Kalman2D()
        kf.Q = np.eye(2) * PERSON_Q
        return kf

    def _now(self):
        """Node clock in seconds (sim time under Gazebo)."""
        return self.get_clock().now().nanoseconds * 1e-9

    # ── Commands ──────────────────────────────────────────────────────────

    def _publish(self, linear, angular):
        cmd           = Twist()
        cmd.linear.x  = float(linear)
        cmd.angular.z = float(angular)
        self._cmd_pub.publish(cmd)
        self._last_cmd = (cmd.linear.x, cmd.angular.z)
        return cmd

    def _stop(self):
        return self._publish(0.0, 0.0)

    # ── Callbacks ─────────────────────────────────────────────────────────

    def _mode_cb(self, msg: String):
        self._mode_t = self._now()
        new_mode = msg.data.strip().upper()
        if new_mode == self._mode:
            return
        self.get_logger().info(f'[MODE] {self._mode} → {new_mode}')
        self._mode = new_mode
        if new_mode != self.ACTIVE_MODE:
            self._stop()
        else:
            self._reset_follow_state()

    def _uwb_cb(self, msg: UwbRanges):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if stamp == self._uwb_stamp:
            return                          # same measurement again
        dt = None if self._uwb_stamp is None else stamp - self._uwb_stamp
        self._uwb_stamp     = stamp
        self._uwb_distances = np.array(msg.ranges, dtype=float)
        self._uwb_last_t    = self._now()
        self._filter_uwb(self._uwb_distances, dt)

    def _filter_uwb(self, d, dt=None):
        """One Kalman update per measurement, in odom with the cart pose of now."""
        if self._mode != self.ACTIVE_MODE or not self._update_cart():
            return
        raw = trilaterate(d)
        if raw is None:
            return
        if dt is not None:
            dt = min(max(dt, 0.01), 0.5)
        self._person_odom = tuple(self._kf.update(self._to_odom(*raw), dt))
        self._kf_cycles += 1

    def _scan_cb(self, msg: LaserScan):
        self._scan = msg
        if self._update_cart():
            self._remember_scan(self._now())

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

    # ── Frames (TF2) ──────────────────────────────────────────────────────

    def _update_cart(self):
        """Cart pose in odom from TF; False if missing or stale."""
        try:
            t = self._tf_buffer.lookup_transform('odom', 'base_link', Time())
        except TransformException:
            return False
        stamp = Time.from_msg(t.header.stamp).nanoseconds * 1e-9
        if self._now() - stamp > CART_TF_TIMEOUT:
            self.get_logger().warn('[TF] odom -> base_link is stale',
                                   throttle_duration_sec=2.0)
            return False
        tr = t.transform
        self._cart = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        return True

    def _lookup_lidar_offset(self):
        """base_link -> lidar_link x, once (static)."""
        try:
            t = self._tf_buffer.lookup_transform('base_link', 'lidar_link', Time())
        except TransformException:
            return
        self._lidar_x = t.transform.translation.x
        self._lidar_timer.cancel()
        self.get_logger().info(f'[TF] LiDAR at x = {self._lidar_x:.2f} m in base_link')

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
        hx = self._lidar_x + finite * np.cos(angles)
        hy = finite * np.sin(angles)
        valid &= ~((np.abs(hx) < SELF_HALF_X_M) & (np.abs(hy) < SELF_HALF_Y_M))
        valid &= np.hypot(hx - person_cart[0], hy - person_cart[1]) > PERSON_MASK_M
        return angles, ranges, hx, hy, valid

    def _people_mask(self, hits, now=None):
        """Hits beside the whole cart that belong to people (person-sized or
        moving objects)."""
        _, ranges, hx, hy, valid = hits
        along = valid & (hx >= -SELF_HALF_X_M) & (hx <= SIDE_X_RANGE_M[1])
        return along & (self._small_objects(ranges, hx, hy, valid, self._scan_wraps()) |
                        self._moved(hx, hy, along, now))

    def _side_gaps(self, person_cart, now=None, hits=None):
        """((left, right) gap to shelves beside the front half, (left, right)
        gap to people beside the whole cart). People = person-sized or moving
        objects; a person beside the rear half matters while the cart drives
        past them, a shelf there does not (turning cannot help)."""
        if self._scan is None:
            return (math.inf, math.inf), (math.inf, math.inf)
        hits = hits or self._hit_points(person_cart)
        _, _, hx, hy, valid = hits
        beside = valid & (hx >= SIDE_X_RANGE_M[0]) & (hx <= SIDE_X_RANGE_M[1])
        people = self._people_mask(hits, now)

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
        now = self._now() if now is None else now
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

    def _scan_wraps(self):
        """Return True if the scan is a full circle (last beam is next to the first)."""
        scan = self._scan
        return (scan is not None and
                abs(len(scan.ranges) * scan.angle_increment - 2 * math.pi) <
                2 * scan.angle_increment)

    @staticmethod
    def _small_objects(ranges, hx, hy, valid, wrap=True):
        """Mask of hits that belong to an object smaller than PERSON_SIZE_M
        (hits split into objects by gaps between neighbouring beams). An
        object cut short by something nearer at either end (the cart's own
        anchor masts and basket hide most of a shelf beside it) has an
        unknown size and does not count. wrap=False for a scan that is not a
        full circle (sensor_layout:=bumper, 270 deg)."""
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
                    if not wrap and not 0 <= j < n:
                        continue
                    r = ranges[j % n]
                    if np.isfinite(r) and r < ranges[end] - OCCLUDER_M:
                        occluded = True
            if not occluded:
                small[members] = True
        return small

    def _caution(self, person_cart, now=None, hits=None):
        """Why the speed is capped ('corridor', 'person-sized', 'moving'), or
        None: something in the corridor ahead of the bumper, or a person-sized
        or moving object in the wide zone around it."""
        if self._scan is None:
            return None
        _, ranges, hx, hy, valid = hits or self._hit_points(person_cart)
        front = SELF_HALF_X_M - 0.05                  # bumper, base_link x
        zone  = (valid & (hx > front) & (hx < front + CAUTION_AHEAD_M) &
                 (np.abs(hy) < CAUTION_HALF_Y_M))
        if np.any(zone & (np.abs(hy) < CORRIDOR_HALF_Y_M)):
            return 'corridor'
        if not np.any(zone):
            return None
        small = zone & self._small_objects(ranges, hx, hy, valid, self._scan_wraps())
        if np.any(small):
            i = int(np.flatnonzero(small)[np.argmin(np.hypot(hx[small], hy[small]))])
            return (f'person-sized at ({hx[i]:.2f},{hy[i]:.2f}), user at '
                    f'({person_cart[0]:.2f},{person_cart[1]:.2f})')
        return 'moving' if np.any(self._moved(hx, hy, zone, now)) else None

    def _obstacle_sectors(self, person_cart, hits=None):
        """(min_front, min_left, min_right) without self hits and the person."""
        if self._scan is None:
            return math.inf, math.inf, math.inf
        angles, ranges, hx, hy, valid = hits or self._hit_points(person_cart)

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

    def _trail_command(self, path, person_cart, distance, caution, hits):
        """(linear, angular) to track the trail (before obstacle handling).

        Carrot on the trail; speed from the distance along the trail, capped
        by the curvature ahead, the braking distance and the caution zone.
        """
        tx, ty  = self._to_cart(*point_along(path, self.lookahead))
        heading = math.atan2(ty, tx)
        error   = path_length(path) - self.follow_dist

        trail_linear = (min(self.max_linear_vel, self.kp_linear * error)
                        if error > self.dead_zone else 0.0)
        trail_linear *= max(0.0, math.cos(heading))
        trail_angular = self.kp_heading * heading

        # Slow down before bends: pure-pursuit curvature κ = 2·sin(α)/d to
        # the carrot and to a point twice as far, v ≤ curve_rate / κ
        kappa = 0.0
        for ahead in (self.lookahead, 2.0 * self.lookahead):
            px, py = self._to_cart(*point_along(path, ahead))
            d = math.hypot(px, py)
            if d > 0.1:
                kappa = max(kappa, 2.0 * abs(py) / (d * d))   # 2·sin(α)/d
        if kappa > 1e-3:
            trail_linear = min(trail_linear, self.curve_rate / kappa)
        trail_linear = min(trail_linear, math.sqrt(
            2.0 * self.stop_decel * max(0.0, distance - self.stop_at)))
        if caution:
            trail_linear = min(trail_linear, self.caution_speed)
        return trail_linear, trail_angular

    # ── Control loop ──────────────────────────────────────────────────────

    def _control_loop(self):
        if self._mode != self.ACTIVE_MODE:
            return
        now = self._now()

        if now - self._mode_t > MODE_TIMEOUT_SEC:
            self.get_logger().error(
                f'[MODE] no /nav/current_mode for {now - self._mode_t:.1f}s '
                f'(navigation_node down?) — stopping, IDLE')
            self._mode = 'IDLE'
            self._stop()
            return

        uwb_fresh = (self._uwb_distances is not None and
                     now - self._uwb_last_t < self.uwb_timeout)
        if (not uwb_fresh or not self._update_cart() or
                self._person_odom is None or self._kf_cycles < KALMAN_WARMUP):
            self._stop()
            return

        person_odom = self._person_odom
        self._update_trail(person_odom)
        path = [self._cart[:2], *self._crumbs, person_odom]
        self._publish_trail(path)

        person_cart = self._to_cart(*person_odom)
        distance    = math.hypot(*person_cart)

        # ── Hold still near the person
        if self._is_close:
            self._is_close = distance <= self.close_exit
        elif distance < self.close_enter:
            self._is_close = True
            self._avoiding = False
        if self._is_close:
            self._stop()
            return

        hits = self._hit_points(person_cart) if self._scan is not None else None
        caution = self._caution(person_cart, now, hits)
        if caution:
            self.get_logger().info(
                f'[CAUTION] {caution} ahead — {self.caution_speed} m/s',
                throttle_duration_sec=0.5)
        trail_linear, trail_angular = self._trail_command(
            path, person_cart, distance, caution, hits)
        tx, ty  = self._to_cart(*point_along(path, self.lookahead))
        heading = math.atan2(ty, tx)

        # ── LiDAR obstacle avoidance
        # Turn towards the trail (the person walked there, so it is known to
        # be free) and leave the turn as soon as the corridor is clear
        # (checking only once a second, as follow_me_node used to, misses
        # narrow openings while spinning at 1.2 rad/s)
        min_front, min_left, min_right = self._obstacle_sectors(person_cart, hits)
        if abs(heading) > TRAIL_SIDE_RAD:
            side = 1.0 if heading > 0.0 else -1.0
        else:
            side = 1.0 if min_left >= min_right else -1.0

        if (self._avoiding and min_front >= self.obstacle_slow_dist and
                now - self._avoid_start_t >= AVOID_MIN_SEC):
            self._avoiding = False
            self.get_logger().info('[AVOID] Path clear — back on the trail.')

        if self._avoiding:
            turned = self._cart[2] - self._avoid_yaw0
            if abs(math.atan2(math.sin(turned), math.cos(turned))) > AVOID_MAX_TURN_RAD:
                self._avoiding      = False
                self._blocked_since = now
                self._next_avoid    = -self._avoid_dir
                self.get_logger().warn('[AVOID] Turned 90° and still blocked — waiting')

        waiting = False
        if self._avoiding:
            linear, angular = 0.0, self._avoid_dir * self.max_angular_vel
        elif min_front < self.obstacle_stop_dist:
            if self._blocked_since is None:
                self._blocked_since = now
                self.get_logger().warn(
                    f'[BLOCKED] Obstacle at {min_front:.2f}m — waiting')
            if now - self._blocked_since < self.block_wait:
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
                linear, angular = 0.0, self._avoid_dir * self.max_angular_vel
        elif min_front < self.obstacle_slow_dist:
            proximity = 1.0 - (min_front - self.obstacle_stop_dist) / (
                self.obstacle_slow_dist - self.obstacle_stop_dist)
            linear    = trail_linear * (1.0 - proximity)
            if trail_linear > self.crawl_speed:
                linear = max(linear, self.crawl_speed)
            angular   = (1.0 - proximity) * trail_angular + proximity * side * AVOID_ANG_GAIN
            self.get_logger().warn(
                f'[LIDAR] Slow zone  front={min_front:.2f}m  '
                f'L={min_left:.2f}m  R={min_right:.2f}m',
                throttle_duration_sec=0.3)
        else:
            linear, angular = trail_linear, trail_angular
        if min_front >= self.obstacle_stop_dist:
            self._blocked_since = None
        if min_front >= self.obstacle_slow_dist:
            self._next_avoid = None

        # Keep a gap beside the front half (not while turning or waiting):
        # steer away from shelves, but only slow down or stop for people
        if not self._avoiding and not waiting:
            (gap_left, gap_right), people = self._side_gaps(person_cart, now, hits)
            person_gap = min(people)
            if person_gap < self.side_keep:
                linear, angular = 0.0, 0.0
                self.get_logger().warn(
                    f'[SIDE] person {person_gap:.2f}m beside — stopping',
                    throttle_duration_sec=0.5)
            elif person_gap < SIDE_PERSON_SLOW_M:
                linear = min(linear, self.caution_speed)
                self.get_logger().warn(
                    f'[SIDE] person {person_gap:.2f}m beside — slowing',
                    throttle_duration_sec=0.5)
            for gap, away in ((gap_left, -1.0), (gap_right, 1.0)):
                if gap < self.side_keep:
                    push     = (self.side_keep - max(gap, 0.0)) / self.side_keep
                    angular += away * SIDE_PUSH_RATE * push
                    linear  *= 1.0 - 0.5 * push
                    self.get_logger().warn(
                        f'[SIDE] {"left" if away < 0 else "right"} gap {gap:.2f}m '
                        f'— easing away', throttle_duration_sec=0.5)

        cmd = self._publish(
            max(0.0, min(self.max_linear_vel, linear)),
            max(-self.max_angular_vel, min(self.max_angular_vel, angular)))

        self.get_logger().info(
            f'[TRAIL] crumbs={len(self._crumbs)}  path={path_length(path):.2f}m  '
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
