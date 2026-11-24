#!/usr/bin/env python3
"""
uwb_simulator_node.py  -  UWB Trilateration Simulator
Publishes RViz markers: line cart→person + distance text label.

Person position relative to the cart comes from Gazebo ground truth
(/smart_cart/ground_truth + /person/ground_truth, both in the world frame)
when it is available, so
wheel slip / collisions do not corrupt the simulated UWB ranges. Without
it, it falls back to cart + person wheel odometry, which assumes the
person spawned PERSON_SPAWN_X/Y metres from the cart.

Publishing Float32 seconds on /uwb/sim_dropout silences the tag for that
long (signal blocked by shelves or people) to test the follow node.

NLOS (non line of sight): with parameter nlos_bias_m > 0, a range whose
straight line from anchor to tag passes through a shelf box of the world
gets that much longer (plus nlos_noise_m of extra noise) - the signal goes
round or through the shelf, which is what real UWB does. Needs ground truth.
Default 0 (off).

Publishes /uwb/distances as smart_cart_interfaces/UwbRanges at 20 Hz of the
node clock (sim time under Gazebo), stamped with the measurement time.
"""

import math
import os
import random

from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from smart_cart_interfaces.msg import UwbRanges
from smart_cart_navigation.person_filter import ANCHORS
from smart_cart_navigation.world_boxes import load_boxes, segment_hits_box
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker, MarkerArray

UWB_NOISE_STDDEV   = 0.08
UWB_NOISE_BIAS     = 0.02
UWB_UPDATE_HZ      = 20.0
UWB_MAX_RANGE_M    = 10.0   # beyond this the tag is not heard at all
# Odom fallback only: person spawn minus cart spawn in start_all.launch.py
PERSON_SPAWN_X     = 2.0
PERSON_SPAWN_Y     = 0.0


def _yaw(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class UWBSimulatorNode(Node):

    def __init__(self):
        super().__init__('uwb_simulator_node')

        self._cart_x   = 0.0
        self._cart_y   = 0.0
        self._cart_yaw = 0.0

        self._person_world_x       = PERSON_SPAWN_X
        self._person_world_y       = PERSON_SPAWN_Y
        self._person_ready         = False
        self._person_odom_origin_x = None
        self._person_odom_origin_y = None

        # Gazebo ground-truth world poses (x, y, yaw) — override odom when set
        self._use_ground_truth = False
        self._gt_cart          = None
        self._gt_person        = None

        self.create_subscription(Odometry,  '/odom',            self._cart_odom_cb,   10)
        self.create_subscription(Odometry,  '/person/odom',     self._person_odom_cb, 10)
        # Ground-truth world poses from Gazebo (OdometryPublisher plugin)
        self.create_subscription(Odometry, '/smart_cart/ground_truth',
                                 lambda m: self._gt_cb('cart', m), 10)
        self.create_subscription(Odometry, '/person/ground_truth',
                                 lambda m: self._gt_cb('person', m), 10)

        self._dropout_until = -1.0
        self._nlos_bias  = self.declare_parameter('nlos_bias_m', 0.0).value
        self._nlos_noise = self.declare_parameter('nlos_noise_m', 0.10).value
        world = self.declare_parameter('world_file', '').value
        self._boxes = []
        if self._nlos_bias > 0.0:
            if not world:
                from ament_index_python.packages import get_package_share_directory
                world = os.path.join(get_package_share_directory('smart_cart_gazebo'),
                                     'worlds', 'supermarket.sdf')
            self._boxes = load_boxes(world)
            self.get_logger().info(
                f'[UWB] NLOS on: +{self._nlos_bias:.2f} m behind {len(self._boxes)} shelves')
        self.create_subscription(Float32, '/uwb/sim_dropout', self._dropout_cb, 10)

        self._distances_pub = self.create_publisher(UwbRanges,         '/uwb/distances', 10)
        self._distance_pub  = self.create_publisher(Float32,           '/uwb/distance',  10)
        self._angle_pub     = self.create_publisher(Float32,           '/uwb/angle',     10)

        # RViz marker publisher
        self._marker_pub = self.create_publisher(MarkerArray, '/uwb/markers', 10)

        self.create_timer(1.0 / UWB_UPDATE_HZ, self._publish_uwb)

        self.get_logger().info('UWB Simulator started - publishing RViz markers on /uwb/markers')

    def _cart_odom_cb(self, msg: Odometry):
        self._cart_x = msg.pose.pose.position.x
        self._cart_y = msg.pose.pose.position.y
        self._cart_yaw = _yaw(msg.pose.pose.orientation)

    def _gt_cb(self, which: str, msg: Odometry):
        """Ground-truth Gazebo world pose — accurate even after collisions."""
        pose = (msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                _yaw(msg.pose.pose.orientation))
        if which == 'cart':
            self._gt_cart = pose
        else:
            self._gt_person = pose

        if (self._gt_cart is not None and self._gt_person is not None
                and not self._use_ground_truth):
            self._use_ground_truth = True
            self._person_ready     = True
            self.get_logger().info(
                '[UWB] Gazebo ground-truth pose active — '
                'cart and person positions are collision-proof.')

    def _person_odom_cb(self, msg: Odometry):
        if self._use_ground_truth:
            return   # Gazebo ground truth is available — odom not needed

        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        if self._person_odom_origin_x is None:
            self._person_odom_origin_x = PERSON_SPAWN_X - ox
            self._person_odom_origin_y = PERSON_SPAWN_Y - oy
            self.get_logger().info(
                f'Person odom calibrated: offset=('
                f'{self._person_odom_origin_x:.3f},'
                f'{self._person_odom_origin_y:.3f})')
        self._person_world_x = ox + self._person_odom_origin_x
        self._person_world_y = oy + self._person_odom_origin_y
        self._person_ready   = True

    def _person_in_cart_frame(self):
        """Person (px, py) in the cart frame, from ground truth or odom."""
        if self._use_ground_truth:
            cx, cy, cyaw = self._gt_cart
            hx, hy, _    = self._gt_person
        else:
            cx, cy, cyaw = self._cart_x, self._cart_y, self._cart_yaw
            hx, hy       = self._person_world_x, self._person_world_y

        dx_world = hx - cx
        dy_world = hy - cy
        cos_y = math.cos(-cyaw)
        sin_y = math.sin(-cyaw)
        return (cos_y * dx_world - sin_y * dy_world,
                sin_y * dx_world + cos_y * dy_world)

    def _dropout_cb(self, msg: Float32):
        self._dropout_until = self._now() + msg.data
        self.get_logger().warn(f'[UWB] Simulated dropout for {msg.data:.1f}s')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _blocked(self, anchor):
        """Check whether the line from this anchor (cart frame) to the tag crosses a shelf."""
        if not self._boxes or not self._use_ground_truth:
            return False
        cx, cy, cyaw = self._gt_cart
        c, s = math.cos(cyaw), math.sin(cyaw)
        a = (cx + c * anchor[0] - s * anchor[1], cy + s * anchor[0] + c * anchor[1])
        tag = self._gt_person[:2]
        return any(segment_hits_box(a, tag, b) for b in self._boxes)

    def _publish_uwb(self):
        if not self._person_ready or self._now() < self._dropout_until:
            return

        px, py = self._person_in_cart_frame()

        # Markers live in the cart's odom frame: place the person there
        # from the relative position so both sources draw consistently
        cos_o = math.cos(self._cart_yaw)
        sin_o = math.sin(self._cart_yaw)
        self._person_world_x = self._cart_x + cos_o * px - sin_o * py
        self._person_world_y = self._cart_y + sin_o * px + cos_o * py

        person_cart  = np.array([px, py])
        centre_dist  = float(np.linalg.norm(person_cart))

        if centre_dist > UWB_MAX_RANGE_M:
            self.get_logger().warn(
                f'[UWB] Tag out of range ({centre_dist:.1f}m) - no data',
                throttle_duration_sec=2.0)
            return

        # ── Noisy anchor distances ─────────────────────────────────────────
        noisy_distances = []
        for anchor in ANCHORS:
            true_dist = float(np.linalg.norm(person_cart - anchor))
            noisy     = true_dist + UWB_NOISE_BIAS + random.gauss(0, UWB_NOISE_STDDEV)
            if self._nlos_bias > 0.0 and self._blocked(anchor):
                noisy += self._nlos_bias + abs(random.gauss(0, self._nlos_noise))
            noisy_distances.append(max(0.0, noisy))

        ranges              = UwbRanges()
        ranges.header.stamp = self.get_clock().now().to_msg()
        ranges.header.frame_id = 'base_link'
        ranges.ranges       = [float(d) for d in noisy_distances]
        self._distances_pub.publish(ranges)

        noisy_centre  = max(0.0, centre_dist + random.gauss(0, UWB_NOISE_STDDEV * 0.5))
        dist_msg      = Float32()
        dist_msg.data = noisy_centre
        self._distance_pub.publish(dist_msg)

        noisy_angle   = math.atan2(py, px) + random.gauss(0, 0.02)
        angle_msg     = Float32()
        angle_msg.data = float(noisy_angle)
        self._angle_pub.publish(angle_msg)

        # ── RViz markers ───────────────────────────────────────────────────
        self._publish_markers(centre_dist)

        self.get_logger().info(
            f'UWB[{"gt" if self._use_ground_truth else "odom"}]: '
            f'odom_person=({self._person_world_x:.2f},{self._person_world_y:.2f}) '
            f'cart=({self._cart_x:.2f},{self._cart_y:.2f}) '
            f'cart_frame=({px:.2f},{py:.2f}) '
            f'dist={centre_dist:.2f}m '
            f'yaw={math.degrees(self._cart_yaw):.1f}°',
            throttle_duration_sec=1.0
        )

    def _publish_markers(self, dist: float):
        markers = MarkerArray()
        now     = self.get_clock().now().to_msg()

        # ── Marker 1: LINE from cart to person ────────────────────────────
        line                 = Marker()
        line.header.frame_id = 'odom'
        line.header.stamp    = now
        line.ns              = 'uwb'
        line.id              = 0
        line.type            = Marker.LINE_STRIP
        line.action          = Marker.ADD
        line.scale.x         = 0.03   # line width metres

        # Green line
        line.color.r = 0.0
        line.color.g = 1.0
        line.color.b = 0.0
        line.color.a = 1.0

        # Cart position (z=0.3 so visible above ground)
        cart_pt   = Point()
        cart_pt.x = self._cart_x
        cart_pt.y = self._cart_y
        cart_pt.z = 0.3

        # Person position in world frame
        person_pt   = Point()
        person_pt.x = self._person_world_x
        person_pt.y = self._person_world_y
        person_pt.z = 0.3

        line.points = [cart_pt, person_pt]
        markers.markers.append(line)

        # ── Marker 2: TEXT showing distance at midpoint ────────────────────
        text                 = Marker()
        text.header.frame_id = 'odom'
        text.header.stamp    = now
        text.ns              = 'uwb'
        text.id              = 1
        text.type            = Marker.TEXT_VIEW_FACING
        text.action          = Marker.ADD

        # Midpoint between cart and person
        text.pose.position.x = (self._cart_x + self._person_world_x) / 2.0
        text.pose.position.y = (self._cart_y + self._person_world_y) / 2.0
        text.pose.position.z = 0.8   # float above the line

        text.pose.orientation.w = 1.0
        text.scale.z            = 0.25   # text height metres
        text.color.r            = 1.0
        text.color.g            = 1.0
        text.color.b            = 0.0
        text.color.a            = 1.0
        text.text               = f'{dist:.2f} m'
        markers.markers.append(text)

        # ── Marker 3: SPHERE at person position ───────────────────────────
        sphere                 = Marker()
        sphere.header.frame_id = 'odom'
        sphere.header.stamp    = now
        sphere.ns              = 'uwb'
        sphere.id              = 2
        sphere.type            = Marker.SPHERE
        sphere.action          = Marker.ADD
        sphere.pose.position.x = self._person_world_x
        sphere.pose.position.y = self._person_world_y
        sphere.pose.position.z = 0.3
        sphere.pose.orientation.w = 1.0
        sphere.scale.x         = 0.2
        sphere.scale.y         = 0.2
        sphere.scale.z         = 0.2
        sphere.color.r         = 0.0
        sphere.color.g         = 0.5
        sphere.color.b         = 1.0
        sphere.color.a         = 0.8
        markers.markers.append(sphere)

        # ── Marker 4: CYLINDER at person position (visible person shape) ──────
        person_shape                 = Marker()
        person_shape.header.frame_id = 'odom'
        person_shape.header.stamp    = now
        person_shape.ns              = 'uwb'
        person_shape.id              = 3
        person_shape.type            = Marker.CYLINDER
        person_shape.action          = Marker.ADD
        person_shape.pose.position.x = self._person_world_x
        person_shape.pose.position.y = self._person_world_y
        person_shape.pose.position.z = 0.9   # half height
        person_shape.pose.orientation.w = 1.0
        person_shape.scale.x         = 0.4   # diameter
        person_shape.scale.y         = 0.4
        person_shape.scale.z         = 1.8   # height (person ~1.8m)
        person_shape.color.r         = 1.0
        person_shape.color.g         = 0.5
        person_shape.color.b         = 0.0
        person_shape.color.a         = 0.8
        markers.markers.append(person_shape)

        self._marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = UWBSimulatorNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
