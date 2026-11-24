#!/usr/bin/env python3
"""
Obstacle Stop Node - Smart Cart
3-zone speed profile from CW1 Table 12:
  < 0.40 m  →  Emergency stop  (no forward speed; turning and backing away allowed)
  < 0.80 m  →  Slow zone       (50% speed)
  < 1.50 m  →  Caution zone    (80% speed)
  >= 1.50 m →  Normal          (100% speed)

Each sensor keeps its own latest reading; the speed zone is decided from
the closest *fresh* reading across all sensors, so one sensor seeing a
clear path can never cancel a stop triggered by another.
If the LiDAR goes silent for longer than SENSOR_TIMEOUT_SEC the cart is
held completely - no forward, backward or turning motion (fail-safe: with no
LiDAR nothing is known about the surroundings). Ultrasonic sensors are
optional - stale ones are ignored. Time is the node clock (sim time under
Gazebo).

The last command is re-checked every CHECK_PERIOD_SEC, not only when a new
one arrives: DiffDrive keeps driving with the last /cmd_vel, so a command
sent once (a key press) would otherwise never be cut when something comes
close. A command older than CMD_TIMEOUT_SEC is dropped and the cart stops.

Subscribes to : /cmd_vel_raw        Twist
                /scan               LaserScan
                /ultrasonic/left    LaserScan
                /ultrasonic/right   LaserScan
Publishes to  : /cmd_vel            Twist (gz DiffDrive, default)
                or /diff_drive_controller/cmd_vel  TwistStamped
                   (parameter stamped_output:=true, ros2_control)
"""

import math

from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


EMERGENCY_STOP_M   = 0.40
SLOW_ZONE_M        = 0.80
CAUTION_ZONE_M     = 1.50
FRONT_ARC_DEG      = 45.0
SENSOR_TIMEOUT_SEC = 0.5
CHECK_PERIOD_SEC   = 0.05
CMD_TIMEOUT_SEC    = 1.0     # navigation_node repeats its 0 at 2 Hz


class ObstacleStopNode(Node):

    def __init__(self):
        super().__init__('obstacle_stop_node')
        self.get_logger().info('Obstacle Stop Node started')

        # sensor name -> (closest valid range [m], node time of reading)
        self._readings = {}

        self.create_subscription(LaserScan, 'scan',
                                 self._lidar_cb, 10)
        self.create_subscription(LaserScan, 'ultrasonic/left',
                                 lambda m: self._us_cb('us_left', m), 10)
        self.create_subscription(LaserScan, 'ultrasonic/right',
                                 lambda m: self._us_cb('us_right', m), 10)
        self.create_subscription(Twist, 'cmd_vel_raw',
                                 self._cmd_cb, 10)

        # ros2_control's diff_drive_controller (Jazzy) takes TwistStamped
        self._stamped = self.declare_parameter('stamped_output', False).value
        if self._stamped:
            self._cmd_pub = self.create_publisher(
                TwistStamped, 'diff_drive_controller/cmd_vel', 10)
        else:
            self._cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self._last_cmd   = None      # (Twist, node time received)
        self.create_timer(CHECK_PERIOD_SEC, self._recheck)

    def _now(self):
        """Node clock in seconds (sim time under Gazebo)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _send(self, out: Twist):
        if self._stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist = out
            self._cmd_pub.publish(msg)
        else:
            self._cmd_pub.publish(out)

    def _lidar_cb(self, msg: LaserScan):
        arc_rad   = math.radians(FRONT_ARC_DEG)
        angle_inc = msg.angle_increment
        valid     = []

        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * angle_inc
            if abs(angle) > arc_rad:
                continue
            if math.isnan(r) or math.isinf(r):
                continue
            if r < 0.12:   # below lidar range_min — noise floor
                continue
            valid.append(r)

        # No valid return in the arc = path clear
        self._readings['lidar'] = (min(valid) if valid else math.inf,
                                   self._now())

    def _us_cb(self, name: str, msg: LaserScan):
        valid = [r for r in msg.ranges
                 if not math.isnan(r) and not math.isinf(r) and r > 0.10]
        self._readings[name] = (min(valid) if valid else math.inf,
                                self._now())

    def _closest_obstacle(self):
        """Closest fresh reading across sensors; None if LiDAR is stale."""
        now = self._now()
        lidar = self._readings.get('lidar')
        if lidar is None or now - lidar[1] > SENSOR_TIMEOUT_SEC:
            self.get_logger().warn(
                'LiDAR data missing/stale - holding cart',
                throttle_duration_sec=2.0)
            return None
        return min(dist for dist, t in self._readings.values()
                   if now - t <= SENSOR_TIMEOUT_SEC)

    def _cmd_cb(self, msg: Twist):
        self._last_cmd = (msg, self._now())
        self._apply(msg)

    def _recheck(self, now=None):
        if self._last_cmd is None:
            return
        msg, t = self._last_cmd
        now = self._now() if now is None else now
        self._apply(msg if now - t <= CMD_TIMEOUT_SEC else Twist())

    def _apply(self, msg: Twist):
        dist = self._closest_obstacle()
        out  = Twist()

        if dist is None:            # no LiDAR: hold completely
            self._send(out)
            return

        if dist < EMERGENCY_STOP_M:
            self.get_logger().warn(
                f'EMERGENCY STOP - obstacle at {dist:.2f}m',
                throttle_duration_sec=1.0)
            # Block forward motion but let the cart turn or back away (the
            # sensors only look forward)
            out.linear.x  = min(msg.linear.x, 0.0)
            out.angular.z = msg.angular.z
            self._send(out)
            return

        if dist < SLOW_ZONE_M:
            f = 0.5
        elif dist < CAUTION_ZONE_M:
            f = 0.8
        else:
            f = 1.0

        out.linear.x  = msg.linear.x  * f
        out.linear.y  = msg.linear.y  * f
        out.angular.z = msg.angular.z * f
        self._send(out)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleStopNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
