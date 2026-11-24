#!/usr/bin/env python3
"""
Original follow-me controller (follower:=direct): drive straight at the
user. Kept for comparison with follow_me_breadcrumb_node (the default).

Uses:
  /uwb/distances  → trilateration → distance & angle to person
  /scan           → LiDAR → obstacle avoidance steering

Time is the node clock (sim time under Gazebo). If /nav/current_mode stops
arriving for MODE_TIMEOUT_SEC (navigation_node died) the cart stops.

Topics
------
  Sub: /uwb/distances     smart_cart_interfaces/UwbRanges
  Sub: /nav/current_mode  String (2 Hz heartbeat)
  Sub: /scan              LaserScan
  Pub: /cmd_vel_raw       Twist

Obstacle avoidance strategy
---------------------------
  Front sector  ±40°   : danger zone — triggers avoidance
  Side sectors  40-80° : clearance check — pick the more open side
  Proximity blend       : at OBSTACLE_SLOW_DIST avoidance starts fading in;
                          at OBSTACLE_STOP_DIST  forward motion halted entirely
                          (prevents wheel-slip / odometry corruption in RViz)
  Once obstacle clears  : full UWB following resumes automatically
"""

import math

from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from smart_cart_interfaces.msg import UwbRanges
from smart_cart_navigation.person_filter import ANCHORS, Kalman2D
from std_msgs.msg import String

# ── UWB following tuning ───────────────────────────────────────────────────
FOLLOW_DIST_M        = 1.0
CLOSE_ENOUGH_ENTER_M = 1.2   # enter dead zone below this distance
CLOSE_ENOUGH_EXIT_M  = 1.6   # only resume following once person moves beyond this
DEAD_ZONE_M          = 0.15
MAX_LINEAR_VEL  = 0.8
MAX_ANGULAR_VEL = 1.2
KP_LINEAR       = 0.6
KP_ANGULAR      = 0.6
ANGLE_DEADBAND  = 0.25    # wider band stops oscillation when person is straight ahead
UWB_TIMEOUT_SEC = 1.0
KALMAN_WARMUP   = 20      # more cycles before angular commands are issued
MODE_TIMEOUT_SEC = 1.5    # no /nav/current_mode (2 Hz) for this long -> IDLE

# ── LiDAR obstacle avoidance tuning ───────────────────────────────────────
FRONT_HALF_DEG     = 40    # ±degrees that count as "straight ahead"
SIDE_HALF_DEG      = 80    # outer edge of side clearance check
OBSTACLE_SLOW_DIST = 1.00  # m — cart starts slowing
OBSTACLE_STOP_DIST = 0.60  # m — triggers stop-and-turn avoidance
AVOID_ANG_GAIN     = 1.8   # angular scale used in slow zone blend
AVOID_MIN_SEC      = 0.3   # turn at least this long, then leave as soon as clear

# ── LiDAR self-filter: the scan also hits the cart's own frame/anchor posts
LIDAR_X_M     = 0.25       # lidar_joint origin in base_link
SELF_HALF_X_M = 0.40       # cart 0.70 x 0.50 m + 5 cm margin
SELF_HALF_Y_M = 0.30
PERSON_MASK_M = 0.45       # ignore hits this close to the followed person
                           # (radius 0.22 m + UWB error) — not an obstacle


class FollowMeNode(Node):

    def __init__(self):
        super().__init__('follow_me_node')

        self._mode          = 'IDLE'
        self._mode_t        = self._now()
        self._uwb_distances = None
        self._uwb_last_t    = -math.inf
        self._uwb_stamp     = None
        self._uwb_new       = False   # a measurement the filter has not seen
        self._uwb_was_alive = False
        self._kf            = Kalman2D()
        self._kf_cycles     = 0
        self._scan          = None   # latest LaserScan
        self._person_xy     = None   # followed person (cart frame), masked in scan

        # ── Obstacle avoidance state machine ──────────────────────────────
        self._avoiding      = False
        self._avoid_start_t = 0.0
        self._avoid_dir     = 1.0   # +1 = turn left, -1 = turn right

        # Dead-zone hysteresis — prevents flicker at the boundary
        self._is_close      = False

        self.create_subscription(
            String,            '/nav/current_mode', self._mode_cb, 10)
        self.create_subscription(
            UwbRanges,         '/uwb/distances',    self._uwb_cb,  10)
        self.create_subscription(
            LaserScan,         '/scan',             self._scan_cb, 10)

        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)

        self.create_timer(0.05, self._control_loop)

        self.get_logger().info('Follow-Me (UWB + LiDAR avoidance) started.')

    def _now(self):
        """Node clock in seconds (sim time under Gazebo)."""
        return self.get_clock().now().nanoseconds * 1e-9

    # ── Callbacks ─────────────────────────────────────────────────────────

    def _mode_cb(self, msg: String):
        self._mode_t = self._now()
        new_mode = msg.data.strip().upper()
        if new_mode != self._mode:
            self.get_logger().info(f'[MODE] {self._mode} → {new_mode}')
            self._mode = new_mode
            if self._mode != 'FOLLOW':
                self._cmd_pub.publish(Twist())
            else:
                self._kf            = Kalman2D()
                self._kf_cycles     = 0
                self._avoiding      = False
                self._avoid_start_t = 0.0
                self._is_close      = False
                self.get_logger().info('[UWB] Kalman reset for new FOLLOW session.')

    def _uwb_cb(self, msg: UwbRanges):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp == self._uwb_stamp:
            return                          # same measurement again
        self._uwb_stamp     = stamp
        self._uwb_distances = np.array(msg.ranges, dtype=float)
        self._uwb_last_t    = self._now()
        self._uwb_new       = True

    def _scan_cb(self, msg: LaserScan):
        self._scan = msg

    # ── LiDAR helpers ─────────────────────────────────────────────────────

    def _sector_min(self, angle_min_deg: float, angle_max_deg: float) -> float:
        """Minimum valid range within [angle_min_deg, angle_max_deg]."""
        if self._scan is None:
            return float('inf')

        scan   = self._scan
        ranges = np.asarray(scan.ranges, dtype=float)
        n      = len(ranges)
        if n == 0:
            return float('inf')

        angles = np.linspace(scan.angle_min, scan.angle_max, n)
        a_min  = math.radians(angle_min_deg)
        a_max  = math.radians(angle_max_deg)

        # Hit points in base_link; drop those inside the cart footprint
        # (otherwise both side sectors read ~0.20 m all the time) and on
        # the followed person
        finite = np.where(np.isfinite(ranges), ranges, 0.0)   # inf*cos(90°) = nan
        hx = LIDAR_X_M + finite * np.cos(angles)
        hy = finite * np.sin(angles)
        ignored = (np.abs(hx) < SELF_HALF_X_M) & (np.abs(hy) < SELF_HALF_Y_M)
        if self._person_xy is not None:
            ignored |= np.hypot(hx - self._person_xy[0],
                                hy - self._person_xy[1]) < PERSON_MASK_M

        mask = (
            (angles >= a_min) & (angles <= a_max) &
            np.isfinite(ranges) &
            (ranges >= scan.range_min) & (ranges <= scan.range_max) &
            ~ignored
        )

        return float(np.min(ranges[mask])) if np.any(mask) else float('inf')

    def _obstacle_sectors(self):
        """Return (min_front, min_left, min_right) in metres."""
        f = FRONT_HALF_DEG
        s = SIDE_HALF_DEG
        return (
            self._sector_min(-f,  f),   # front
            self._sector_min( f,  s),   # left side
            self._sector_min(-s, -f),   # right side
        )

    # ── UWB helpers ───────────────────────────────────────────────────────

    def _trilaterate_raw(self, d: np.ndarray):
        """Least-squares trilateration. Returns (px, py) or (None, None)."""
        try:
            x0, y0 = ANCHORS[0]
            d0      = d[0]
            A, b    = [], []
            for i in range(1, 4):
                xi, yi = ANCHORS[i]
                di      = d[i]
                A.append([2.0 * (xi - x0), 2.0 * (yi - y0)])
                b.append(d0**2 - di**2 - x0**2 + xi**2 - y0**2 + yi**2)

            sol = np.linalg.lstsq(
                np.array(A, dtype=float),
                np.array(b, dtype=float),
                rcond=None)[0]

            px, py = float(sol[0]), float(sol[1])
            if not (np.isfinite(px) and np.isfinite(py)):
                return None, None
            return px, py

        except Exception as e:
            self.get_logger().warn(
                f'[UWB] Trilateration failed: {e}',
                throttle_duration_sec=2.0)
            return None, None

    # ── Control loop ──────────────────────────────────────────────────────

    def _control_loop(self):
        if self._mode != 'FOLLOW':
            return
        now = self._now()
        if now - self._mode_t > MODE_TIMEOUT_SEC:
            self.get_logger().error(
                f'[MODE] no /nav/current_mode for {now - self._mode_t:.1f}s '
                f'(navigation_node down?) — stopping, IDLE')
            self._mode = 'IDLE'
            self._cmd_pub.publish(Twist())
            return

        uwb_fresh = (
            self._uwb_distances is not None and
            (now - self._uwb_last_t) < UWB_TIMEOUT_SEC
        )

        if uwb_fresh and not self._uwb_was_alive:
            self.get_logger().info('[UWB] Signal acquired.')
            self._uwb_was_alive = True
        elif not uwb_fresh and self._uwb_was_alive:
            self.get_logger().warn('[UWB] Signal lost - stopping.')
            self._uwb_was_alive = False

        if not uwb_fresh:
            self._cmd_pub.publish(Twist())
            return

        # ── Trilaterate & smooth ───────────────────────────────────────────
        px_raw, py_raw = self._trilaterate_raw(self._uwb_distances)
        if px_raw is None:
            self._cmd_pub.publish(Twist())
            return

        # Filter each measurement once (the tag and this loop both run at
        # 20 Hz on separate timers, so a cycle can see the same one twice)
        if self._uwb_new:
            self._kf.update([px_raw, py_raw])
            self._kf_cycles += 1
            self._uwb_new = False
        smoothed = self._kf.x.flatten()

        if self._kf_cycles < KALMAN_WARMUP:
            px, py = px_raw, py_raw
            # During warmup only move forward — no angular to prevent spinning
            self.get_logger().info(
                f'[UWB] Warming up Kalman ({self._kf_cycles}/{KALMAN_WARMUP}) '
                f'raw=({px_raw:.2f},{py_raw:.2f})',
                throttle_duration_sec=0.5)
        else:
            px, py = float(smoothed[0]), float(smoothed[1])

        # ── UWB velocity commands ──────────────────────────────────────────
        distance = math.sqrt(px**2 + py**2)
        angle    = math.atan2(py, px)

        # ── Dead-zone with hysteresis ──────────────────────────────────────
        # Enter dead zone when close; only exit once person moves further away.
        # This prevents the cart jittering at the boundary due to UWB noise.
        if self._is_close:
            if distance > CLOSE_ENOUGH_EXIT_M:
                self._is_close = False
                self.get_logger().info(
                    f'[UWB] Person moved away ({distance:.2f}m) — resuming follow.')
        else:
            if distance < CLOSE_ENOUGH_ENTER_M:
                self._is_close = True
                self._avoiding = False   # cancel any pending avoidance
                self.get_logger().info(
                    f'[UWB] Close enough ({distance:.2f}m) — holding still.')

        if self._is_close:
            # Fully inside dead zone — skip LiDAR avoidance too (person IS the obstacle)
            self._cmd_pub.publish(Twist())
            return

        error = distance - FOLLOW_DIST_M

        if error > DEAD_ZONE_M:
            uwb_linear = min(MAX_LINEAR_VEL, KP_LINEAR * error)
        else:
            uwb_linear = 0.0

        # Only drive forward as much as the person is actually in front:
        # full speed straight ahead, zero at 90° or behind (turn in place)
        uwb_linear *= max(0.0, math.cos(angle))

        # Suppress angular during Kalman warmup — avoids spin on first signal
        if self._kf_cycles < KALMAN_WARMUP or abs(angle) < ANGLE_DEADBAND:
            uwb_angular = 0.0
        else:
            uwb_angular = max(-MAX_ANGULAR_VEL,
                              min(MAX_ANGULAR_VEL, KP_ANGULAR * angle))

        # ── LiDAR obstacle avoidance state machine ────────────────────────
        self._person_xy = (px, py)
        min_front, min_left, min_right = self._obstacle_sectors()

        if self._avoiding:
            # Check every cycle: checking once a second while turning at
            # 1.2 rad/s (~69°/s) skips past narrow openings
            elapsed = now - self._avoid_start_t
            if elapsed >= AVOID_MIN_SEC and min_front >= OBSTACLE_SLOW_DIST:
                self._avoiding = False
                self.get_logger().info('[AVOID] Path clear — resuming follow.')
            else:
                self.get_logger().warn(
                    f'[AVOID] Still blocked at {min_front:.2f}m — continuing turn.',
                    throttle_duration_sec=0.5)

            if self._avoiding:
                # Hold position and turn until clear
                final_linear  = 0.0
                final_angular = self._avoid_dir * MAX_ANGULAR_VEL
            else:
                final_linear  = uwb_linear
                final_angular = uwb_angular

        elif min_front < OBSTACLE_STOP_DIST:
            # Enter stop-and-turn avoidance
            self._avoiding      = True
            self._avoid_start_t = now
            self._avoid_dir     = +1.0 if min_left >= min_right else -1.0
            self.get_logger().warn(
                f'[AVOID] Obstacle at {min_front:.2f}m — stopping and turning '
                f'{"LEFT" if self._avoid_dir > 0 else "RIGHT"}')
            final_linear  = 0.0
            final_angular = self._avoid_dir * MAX_ANGULAR_VEL

        elif min_front < OBSTACLE_SLOW_DIST:
            # Slow zone — reduce speed and gently steer away
            proximity = 1.0 - max(0.0, min(1.0, (min_front - OBSTACLE_STOP_DIST) /
                                           (OBSTACLE_SLOW_DIST - OBSTACLE_STOP_DIST)))
            steer_sign    = +1.0 if min_left >= min_right else -1.0
            final_linear  = uwb_linear * (1.0 - proximity)
            final_angular = ((1.0 - proximity) * uwb_angular +
                             proximity * steer_sign * AVOID_ANG_GAIN)
            self.get_logger().warn(
                f'[LIDAR] Slow zone  front={min_front:.2f}m  '
                f'L={min_left:.2f}m  R={min_right:.2f}m  prox={proximity:.2f}',
                throttle_duration_sec=0.3)
        else:
            final_linear  = uwb_linear
            final_angular = uwb_angular

        # ── Clamp & publish ────────────────────────────────────────────────
        cmd           = Twist()
        cmd.linear.x  = max(0.0, min(MAX_LINEAR_VEL,  final_linear))
        cmd.angular.z = max(-MAX_ANGULAR_VEL, min(MAX_ANGULAR_VEL, final_angular))
        self._cmd_pub.publish(cmd)

        anchor_names = ['A0_FL', 'A1_FR', 'A2_RL', 'A3_RR']
        anchor_str   = '  '.join(
            f'{n}:{v:.2f}' for n, v in zip(anchor_names, self._uwb_distances))
        self.get_logger().info(
            f'[UWB] raw=({px_raw:.2f},{py_raw:.2f})  '
            f'smooth=({px:.2f},{py:.2f})  '
            f'dist={distance:.2f}m  '
            f'angle={math.degrees(angle):.1f}°  '
            f'vx={cmd.linear.x:.2f}  wz={cmd.angular.z:.2f}\n'
            f'      [{anchor_str}]',
            throttle_duration_sec=0.5
        )


def main(args=None):
    rclpy.init(args=args)
    node = FollowMeNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
