#!/usr/bin/env python3
"""
navigation_node.py  -  Smart Cart Navigation State Machine

IMPORTANT: Uses self.get_clock().now() throughout - NOT time.time().
This is required for use_sim_time=True compatibility. Mixing wall
clock with sim time causes the watchdog to fire immediately on startup
and silently breaks the node.

Modes
-----
  IDLE    Cart stationary. Waiting for remote button 2.
  FOLLOW  Follow-Me active - follow_me_node drives the cart.
  STOP    Remote button 1. Cart locked until button 2 pressed.
  MANUAL  cart_teleop_node drives the cart (via /cmd_vel_raw → safety).
  SUMMON  summon_node drives the cart to the user (UWB position relative
          to the cart, no map; Bug2 round shelves) and asks for IDLE on
          arrival. Experimental.

Remote buttons (teleop_person_node) call the mode service
----------------------------------------------------------
  1 → /nav/set_mode STOP
  2 → /nav/set_mode FOLLOW
  3 → /nav/set_mode IDLE
  cart_teleop_node → MANUAL at start, IDLE on exit

Service /nav/set_mode (smart_cart_interfaces/SetMode)
-----------------------------------------------------
  request: mode (IDLE | FOLLOW | STOP | MANUAL | SUMMON, any case)
  reply:   success, message, current_mode
  An unknown mode is refused, and FOLLOW / SUMMON are refused while the
  UWB tag is not heard (nothing to follow or drive to).
    ros2 service call /nav/set_mode smart_cart_interfaces/srv/SetMode "{mode: FOLLOW}"
  A service tells the caller at once whether the mode changed; with the
  old /nav/mode_cmd topic a press sent before discovery was lost silently.

Topics
------
  Sub: /uwb/distances     smart_cart_interfaces/UwbRanges - tag heard = target visible
  Sub: /odom              Odometry   - track cart distance
  Pub: /nav/current_mode  String     - current mode (2 Hz + on every change);
                                       the followers also use it as a heartbeat
  Pub: /nav/status        smart_cart_interfaces/NavStatus (2 Hz)
  Pub: /cmd_vel_raw       Twist      - zero velocity in STOP/IDLE

Parameters
----------
  mode            start mode (idle)
  target_timeout  s without UWB in FOLLOW before falling back to IDLE (5.0)

"""

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
import rclpy.clock
from rclpy.node import Node
from smart_cart_interfaces.msg import NavStatus, UwbRanges
from smart_cart_interfaces.srv import SetMode
from std_msgs.msg import String


MODE_IDLE   = 'IDLE'
MODE_FOLLOW = 'FOLLOW'
MODE_STOP   = 'STOP'
MODE_MANUAL = 'MANUAL'
MODE_SUMMON = 'SUMMON'
VALID_MODES = {MODE_IDLE, MODE_FOLLOW, MODE_STOP, MODE_MANUAL, MODE_SUMMON}
NEEDS_UWB   = {MODE_FOLLOW, MODE_SUMMON}

UWB_VISIBLE_SEC = 1.0   # tag counts as visible if heard within this time


class NavigationNode(Node):

    def __init__(self):
        super().__init__('navigation_node')

        # ── Parameters ───────────────────────────────────────────────────
        self.declare_parameter('mode',            'idle')
        self.declare_parameter('target_timeout',  5.0)

        raw_mode       = self.get_parameter('mode').value.upper()
        self._mode     = raw_mode if raw_mode in VALID_MODES else MODE_IDLE
        self._timeout  = self.get_parameter('target_timeout').value

        # ── State  (use ROS clock - compatible with use_sim_time) ────────
        self._target_visible  = False
        self._last_target_sec = self.get_clock().now().nanoseconds / 1e9
        self._cart_x          = 0.0
        self._cart_y          = 0.0
        self._total_dist      = 0.0
        self._prev_x          = None
        self._prev_y          = None

        # ── Subscriptions ────────────────────────────────────────────────
        self.create_subscription(Odometry,  '/odom',         self._odom_cb,     10)
        self.create_subscription(UwbRanges, '/uwb/distances', self._uwb_nav_cb, 10)

        # ── Publishers ───────────────────────────────────────────────────
        self._mode_pub   = self.create_publisher(String, '/nav/current_mode', 10)
        self._status_pub = self.create_publisher(NavStatus, '/nav/status',    10)
        self._cmd_pub    = self.create_publisher(Twist,  '/cmd_vel_raw',      10)

        # ── Service: one for every mode ──────────────────────────────────
        self.create_service(SetMode, '/nav/set_mode', self._set_mode_srv)

        # Immediately publish zero so cart cannot drift on startup
        self._cmd_pub.publish(Twist())

        # ── Timers ───────────────────────────────────────────────────────
        self.create_timer(
            0.5, self._status_timer_cb,
            clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
        self.create_timer(
            1.0, self._watchdog_cb,
            clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

        self.get_logger().info(
            f'Navigation Node ready | mode={self._mode} | '
            f'Press remote button [2] to start following'
        )
    # ════════════════════════════════════════════════════════════════════
    # UWB CALLBACK  -  target is visible while the UWB tag is heard
    # ════════════════════════════════════════════════════════════════════
    # LiDAR is not used here: any shelf in front would look like a person
    # and keep the watchdog alive forever.

    def _uwb_nav_cb(self, msg):
        """Keep watchdog alive as long as UWB tag is visible."""
        self._last_target_sec = self.get_clock().now().nanoseconds / 1e9

    # ════════════════════════════════════════════════════════════════════
    # ODOMETRY CALLBACK  -  track distance travelled
    # ════════════════════════════════════════════════════════════════════
    def _odom_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self._cart_x = x
        self._cart_y = y
        if self._prev_x is not None:
            dx = x - self._prev_x
            dy = y - self._prev_y
            self._total_dist += math.sqrt(dx * dx + dy * dy)
        self._prev_x = x
        self._prev_y = y

    # ════════════════════════════════════════════════════════════════════
    # MODE SERVICES  -  remote buttons and cart_teleop_node
    # ════════════════════════════════════════════════════════════════════
    def _set_mode_srv(self, request, response):
        requested = request.mode.strip().upper()
        now_sec = self.get_clock().now().nanoseconds / 1e9
        response.success = False
        if requested not in VALID_MODES:
            response.message = (f'mode={self._mode}: unknown mode {request.mode!r} '
                                f'(IDLE, FOLLOW, STOP, MANUAL, SUMMON)')
            self.get_logger().warn(f'[REMOTE] unknown mode {request.mode!r}')
        elif (requested in NEEDS_UWB and
                now_sec - self._last_target_sec >= UWB_VISIBLE_SEC):
            response.message = f'mode={self._mode}: UWB tag not heard, cannot {requested}'
            self.get_logger().warn(f'[REMOTE] {requested} refused - UWB tag not heard')
        else:
            old = self._mode
            self._set_mode(requested)
            self.get_logger().info(f'[REMOTE] {old} → {self._mode}')
            response.success = True
            response.message = f'mode={self._mode}'
        response.current_mode = self._mode
        return response

    # ════════════════════════════════════════════════════════════════════
    # STATUS TIMER  -  publish mode + status, hold zero in STOP/IDLE
    # ════════════════════════════════════════════════════════════════════
    def _status_timer_cb(self):
        self._publish_mode()

        now_sec = self.get_clock().now().nanoseconds / 1e9
        self._target_visible = (now_sec - self._last_target_sec) < UWB_VISIBLE_SEC

        status = NavStatus()
        status.mode               = self._mode
        status.target_visible     = self._target_visible
        status.cart_x             = float(self._cart_x)
        status.cart_y             = float(self._cart_y)
        status.distance_travelled = float(self._total_dist)
        self._status_pub.publish(status)

        # Keep publishing zero in STOP/IDLE so cart cannot drift
        if self._mode in (MODE_STOP, MODE_IDLE):
            self._cmd_pub.publish(Twist())

    # ════════════════════════════════════════════════════════════════════
    # WATCHDOG  -  if target lost for timeout → go IDLE
    # ════════════════════════════════════════════════════════════════════
    def _watchdog_cb(self):
        if self._mode not in NEEDS_UWB:
            return

        now_sec = self.get_clock().now().nanoseconds / 1e9
        elapsed = now_sec - self._last_target_sec

        if elapsed > self._timeout:
            self.get_logger().warn(
                f'[WATCHDOG] Target lost for {elapsed:.1f}s → IDLE'
            )
            self._set_mode(MODE_IDLE)

    # ════════════════════════════════════════════════════════════════════
    # HELPERS
    # ════════════════════════════════════════════════════════════════════
    def _publish_mode(self):
        mode_msg      = String()
        mode_msg.data = self._mode
        self._mode_pub.publish(mode_msg)

    def _set_mode(self, new_mode: str):
        if new_mode == self._mode:
            return
        self._mode = new_mode
        # Publish right away - waiting for the 2 Hz timer would let
        # follow_me_node keep driving for up to 0.5 s after STOP
        self._publish_mode()
        if new_mode in (MODE_STOP, MODE_IDLE):
            self._cmd_pub.publish(Twist())
            self.get_logger().info(f'Cart stopped (mode={new_mode})')


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
