#!/usr/bin/env python3
"""
random_person_node.py
=====================
Parameterised autonomous random-walking pedestrian.
One binary, launched three times with different person_ns values.

Avoidance:
  Static walls/shelves  — directed AABB check (3-ray cone in FORWARD, 1-ray in escape)
  Dynamic entities       — clearance to the cart's footprint (it is 0.70 m long)
                           or to a person's centre, only when walking towards
                           them, so someone too close walks away instead of
                           turning on the spot next to the cart

All poses (own, cart, user, other pedestrians) come from Gazebo ground truth
(/<name>/ground_truth, world frame).
"""

import math
import random

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


# ── Supermarket static obstacle AABBs (world frame) ──────────────────────────
# Format: (x_min, x_max, y_min, y_max)
# World: X∈[-7,14]  Y∈[-5,5]
OBSTACLES = [
    # Boundary walls
    (-7.000, 14.000,  4.900,  5.100),   # left_wall  (y=+5.0)
    (-7.000, 14.000, -5.100, -4.900),   # right_wall (y=-5.0)
    (13.900, 14.100, -5.100,  5.100),   # back_wall  (x=14.0)
    (-7.100, -6.900,  2.000,  5.000),   # front_wall_left
    (-7.100, -6.900, -5.000, -2.000),   # front_wall_right
    (-7.500, -6.500, -2.000,  2.000),   # virtual entrance stop (gap)
    # Main aisle shelves
    ( 1.500,  5.500,  1.275,  1.725),   # shelf_A_left
    ( 1.500,  5.500, -1.725, -1.275),   # shelf_A_right
    ( 7.000, 11.000,  1.275,  1.725),   # shelf_B_left
    ( 7.000, 11.000, -1.725, -1.275),   # shelf_B_right
    # Perimeter wall shelves (y=±4.5, x∈[-3,11])
    (-3.000, 11.000,  4.300,  4.700),   # perim_shelf_left
    (-3.000, 11.000, -4.700, -4.300),   # perim_shelf_right
    # Checkout counters
    (-4.250, -2.750,  2.850,  3.550),   # checkout_left
    (-4.250, -2.750, -3.550, -2.850),   # checkout_right
    # Produce display tables
    (-6.500, -4.500,  2.900,  4.100),   # produce_table_left
    (-6.500, -4.500, -4.100, -2.900),   # produce_table_right
    # Refrigerated coolers (near back wall)
    (12.100, 12.900,  1.250,  4.750),   # cooler_left
    (12.100, 12.900, -4.750, -1.250),   # cooler_right
    # Mid-aisle obstacle box (preserved)
    ( 1.850,  2.150,  0.450,  0.750),   # obstacle_box
]

ALL_RANDOM_PEOPLE = ('random_person', 'random_person_2', 'random_person_3')
FAR_AWAY = (1e6, 1e6)     # entity not heard from yet

# ── Tuning ────────────────────────────────────────────────────────────────────
FORWARD_SPEED    = 0.35      # m/s — slow enough to react in time
TURN_SPEED       = 0.80      # rad/s
SAFETY_DIST      = 0.80      # m — static obstacle (wall/shelf) clearance
DYNAMIC_DIST     = 0.85      # m — clearance to another person's centre
CART_CLEAR_M     = 0.60      # m — clearance to the cart's footprint (edge)
CART_HALF_X_M    = 0.35      # cart body 0.70 x 0.50 m around base_link
CART_HALF_Y_M    = 0.25
CONE_OFFSETS     = [0.0, math.radians(15), math.radians(-15)]
MIN_TURN_RAD     = math.pi * 2 / 3   # 120°
MAX_TURN_RAD     = math.pi           # 180°
MIN_WALK_TIME    = 2.0
MAX_WALK_TIME    = 6.0


class RandomPersonNode(Node):

    _STATE_FORWARD = 'forward'
    _STATE_TURN    = 'turn'

    def __init__(self):
        super().__init__('random_person_node')

        self.declare_parameter('person_ns', 'random_person')
        ns = self.get_parameter('person_ns').get_parameter_value().string_value
        self._my_ns = ns

        self._cmd_pub = self.create_publisher(Twist, f'/{ns}/cmd_vel', 10)
        self.create_subscription(Odometry, f'/{ns}/ground_truth', self._odom_cb, 10)

        # Everyone else to keep clear of: cart, user, other pedestrians
        self._others = {}
        for other in ('smart_cart', 'person', *ALL_RANDOM_PEOPLE):
            if other == ns:
                continue
            self._others[other] = FAR_AWAY
            self.create_subscription(
                Odometry, f'/{other}/ground_truth',
                lambda msg, n=other: self._other_cb(msg, n), 10)

        # Own pose; control waits until the first ground-truth message
        self._x = self._y = self._yaw = None
        self._cart_yaw = 0.0

        # State machine
        self._state          = self._STATE_FORWARD
        self._turn_remaining = 0.0
        self._turn_sign      = 1.0
        self._walk_timer     = self._random_walk_time()

        self.create_timer(0.1, self._control_cb)
        self.get_logger().info(f'[{ns}] started')

    # ── Ground-truth callbacks (world frame) ─────────────────────────────────

    def _odom_cb(self, msg: Odometry):
        self._x = msg.pose.pose.position.x
        self._y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self._yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

    def _other_cb(self, msg: Odometry, name: str):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self._others[name] = (p.x, p.y)
        if name == 'smart_cart':
            self._cart_yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

    # ── Geometry helpers ─────────────────────────────────────────────────────

    def _nearest_static_dist(self, px, py, hdx, hdy):
        min_dist = float('inf')
        for (x0, x1, y0, y1) in OBSTACLES:
            nx = max(x0, min(px, x1))
            ny = max(y0, min(py, y1))
            tx, ty = nx - px, ny - py
            d = math.hypot(tx, ty)
            if d == 0.0:
                return 0.0          # inside obstacle — always blocked
            if tx * hdx + ty * hdy > 0.0 and d < min_dist:
                min_dist = d
        return min_dist

    def _cart_nearest(self):
        """(distance, point) from us to the nearest point of the cart body."""
        cx, cy = self._others['smart_cart']
        c, s = math.cos(self._cart_yaw), math.sin(self._cart_yaw)
        lx = c * (self._x - cx) + s * (self._y - cy)        # us in the cart frame
        ly = -s * (self._x - cx) + c * (self._y - cy)
        nx = max(-CART_HALF_X_M, min(lx, CART_HALF_X_M))
        ny = max(-CART_HALF_Y_M, min(ly, CART_HALF_Y_M))
        wx, wy = cx + c * nx - s * ny, cy + s * nx + c * ny
        return math.hypot(lx - nx, ly - ny), (wx, wy)

    def _dynamic_blocks(self, yaw):
        """Someone is too close and the heading `yaw` goes towards them."""
        hx, hy = math.cos(yaw), math.sin(yaw)
        for name, (ex, ey) in self._others.items():
            if name == 'smart_cart':
                d, (ex, ey) = self._cart_nearest()
                limit = CART_CLEAR_M
            else:
                d, limit = math.hypot(ex - self._x, ey - self._y), DYNAMIC_DIST
            if d < limit and (ex - self._x) * hx + (ey - self._y) * hy > 0.0:
                return True
        return False

    def _path_clear(self, yaw, strict=True):
        """
        strict=True  (walking): 3-ray cone against static obstacles
        strict=False (escape after turn): single center ray only
        Both use same pure-distance dynamic check.
        """
        offsets = CONE_OFFSETS if strict else [0.0]
        for off in offsets:
            dx, dy = math.cos(yaw + off), math.sin(yaw + off)
            if self._nearest_static_dist(self._x, self._y, dx, dy) < SAFETY_DIST:
                return False
        return not self._dynamic_blocks(yaw)

    # ── State helpers ────────────────────────────────────────────────────────

    def _start_turn(self, force_angle=0.0):
        d, (wx, wy) = self._cart_nearest()
        if d < CART_CLEAR_M:
            # Too close to the cart: face straight away from it, no wider turn
            away = math.atan2(self._y - wy, self._x - wx) - self._yaw
            away = math.atan2(math.sin(away), math.cos(away))
            self._turn_remaining = abs(away)
            self._turn_sign      = 1.0 if away >= 0.0 else -1.0
            self._state          = self._STATE_TURN
            self._walk_timer     = self._random_walk_time()
            return
        angle = force_angle if force_angle > 0.0 else random.uniform(MIN_TURN_RAD, MAX_TURN_RAD)
        # Prefer the direction that leads to a clearer heading
        left_clear  = self._path_clear(self._yaw + angle, strict=False)
        right_clear = self._path_clear(self._yaw - angle, strict=False)
        if left_clear and not right_clear:
            sign = 1.0
        elif right_clear and not left_clear:
            sign = -1.0
        else:
            sign = random.choice([-1.0, 1.0])
        self._turn_remaining = angle
        self._turn_sign      = sign
        self._state          = self._STATE_TURN
        self._walk_timer     = self._random_walk_time()

    def _random_walk_time(self):
        return random.uniform(MIN_WALK_TIME, MAX_WALK_TIME)

    # ── Control loop ─────────────────────────────────────────────────────────

    def _control_cb(self):
        dt  = 0.1
        cmd = Twist()
        if self._x is None:
            return

        if self._state == self._STATE_FORWARD:
            if not self._path_clear(self._yaw, strict=True):
                self._start_turn(force_angle=random.uniform(MIN_TURN_RAD, MAX_TURN_RAD))
            else:
                self._walk_timer -= dt
                if self._walk_timer <= 0.0:
                    self._start_turn()
                else:
                    cmd.linear.x = FORWARD_SPEED

        elif self._state == self._STATE_TURN:
            step = TURN_SPEED * dt
            if self._turn_remaining <= step:
                self._turn_remaining = 0.0
                if self._path_clear(self._yaw, strict=False):
                    self._state      = self._STATE_FORWARD
                    self._walk_timer = self._random_walk_time()
                else:
                    # Still blocked — keep turning 30° at a time
                    self._turn_remaining = math.radians(30)
                    cmd.angular.z = self._turn_sign * TURN_SPEED
            else:
                self._turn_remaining -= step
                cmd.angular.z = self._turn_sign * TURN_SPEED

        self._cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = RandomPersonNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
