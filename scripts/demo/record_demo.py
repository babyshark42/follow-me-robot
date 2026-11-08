#!/usr/bin/env python3
"""
Record the follow-me demo video from a top-down camera.

1. terminal 1:  ros2 launch smart_cart_behaviour start_all.launch.py gui:=false
2. terminal 2 (after READY):  python3 scripts/demo/record_demo.py
   -> docs/media/demo.mp4 (real time) and docs/media/demo.webp (4x speed)

The script spawns demo_camera.sdf, bridges its image, walks the person
along fixed waypoints (P-control on /person/ground_truth), presses the
remote buttons at fixed points and draws an overlay on every frame.
"""

import math
import os
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String
from PIL import Image as PILImage, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
OUT_MP4 = os.path.join(ROOT, 'docs', 'media', 'demo.mp4')
OUT_WEBP = os.path.join(ROOT, 'docs', 'media', 'demo.webp')

CAM_X, CAM_Y, CAM_Z = 2.5, 0.0, 13.0
HFOV = 1.6
W, H, FPS = 1280, 720, 15

# (x, y, mode button pressed when this waypoint is STARTED, caption)
WAYPOINTS = [
    (-4.6, 0.0, None,     'IDLE: cart waits even though the person walks away'),
    (-0.3, 0.0, 'FOLLOW', 'Key 2 -> FOLLOW: cart follows at ~1 m (UWB + Kalman)'),
    (-0.3, 3.0, None,     'Person turns left: cart turns to keep the person ahead'),
    (5.0,  3.0, None,     'Following along the aisle between shelves'),
    (8.5,  3.0, 'STOP',   'Key 1 -> STOP: cart stops at once, person keeps walking'),
    (8.5,  3.0, 'FOLLOW', 'Key 2 -> FOLLOW again: cart catches up and holds ~1.2 m'),
]
PERSON_SPEED = 0.6
HOLD_LAST_SEC = 8.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def world_to_px(x, y, z=0.3):
    span_x = 2 * (CAM_Z - z) * math.tan(HFOV / 2)
    span_y = span_x * H / W
    return (W / 2 + (x - CAM_X) / span_x * W, H / 2 - (y - CAM_Y) / span_y * H)


class Recorder(Node):

    def __init__(self):
        super().__init__('demo_recorder')
        self.mode_pub = self.create_publisher(String, '/nav/mode_cmd', 10)
        self.person_pub = self.create_publisher(Twist, '/person/cmd_vel', 10)
        self.cart = self.person = None
        self.mode = '?'
        self.cmd = Twist()
        self.frames = 0
        self.caption = ''
        self.t0 = None
        self.create_subscription(Odometry, '/smart_cart/ground_truth',
                                 lambda m: setattr(self, 'cart', m.pose.pose), 10)
        self.create_subscription(Odometry, '/person/ground_truth',
                                 lambda m: setattr(self, 'person', m.pose.pose), 10)
        self.create_subscription(String, '/nav/current_mode',
                                 lambda m: setattr(self, 'mode', m.data), 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', m), 10)
        self.create_subscription(Image, '/demo_cam', self.image_cb, 10)
        self.font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 22)
        self.small = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf', 18)
        self.ffmpeg = subprocess.Popen(
            ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
             '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264',
             '-pix_fmt', 'yuv420p', '-crf', '23', OUT_MP4], stdin=subprocess.PIPE)

    def dist(self):
        p, c = self.person.position, self.cart.position
        return math.hypot(p.x - c.x, p.y - c.y)

    def image_cb(self, msg):
        if self.cart is None or self.person is None:
            return
        if self.t0 is None:
            self.t0 = time.monotonic()
        img = PILImage.frombytes('RGB', (msg.width, msg.height), bytes(msg.data))
        d = ImageDraw.Draw(img, 'RGBA')
        for pose, label, col in ((self.cart, 'CART', (230, 80, 30)),
                                 (self.person, 'PERSON', (30, 110, 230))):
            px, py = world_to_px(pose.position.x, pose.position.y)
            d.ellipse([px - 16, py - 16, px + 16, py + 16], outline=col + (255,), width=3)
            d.text((px + 18, py - 28), label, fill=col + (255,), font=self.small)
        d.rectangle([0, 0, W, 44], fill=(0, 0, 0, 170))
        d.text((14, 9), self.caption, fill='white', font=self.font)
        d.rectangle([0, H - 40, W, H], fill=(0, 0, 0, 170))
        sim_t = self.frames / FPS
        d.text((14, H - 31),
               f't={sim_t:5.1f}s   mode={self.mode:<6}   distance={self.dist():4.2f} m   '
               f'cart v={self.cmd.linear.x:4.2f} m/s  w={self.cmd.angular.z:+4.2f} rad/s',
               fill='white', font=self.small)
        self.ffmpeg.stdin.write(img.tobytes())
        self.frames += 1

    def walk_to(self, x, y):
        """One control step towards (x, y); True when arrived."""
        p = self.person
        dx, dy = x - p.position.x, y - p.position.y
        t = Twist()
        if math.hypot(dx, dy) < 0.15:
            self.person_pub.publish(t)
            return True
        err = math.atan2(dy, dx) - yaw_of(p.orientation)
        err = math.atan2(math.sin(err), math.cos(err))
        t.angular.z = max(-1.5, min(1.5, 2.5 * err))
        t.linear.x = PERSON_SPEED if abs(err) < 0.3 else 0.0
        self.person_pub.publish(t)
        return False


def main():
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-name', 'demo_camera',
                    '-file', os.path.join(HERE, 'demo_camera.sdf'),
                    '-x', str(CAM_X), '-y', str(CAM_Y), '-z', str(CAM_Z),
                    '-P', '1.5708', '-Y', '1.5708'], check=True)
    bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                               '/demo_cam@sensor_msgs/msg/Image[gz.msgs.Image'],
                              start_new_session=True)
    rclpy.init()
    n = Recorder()
    try:
        while n.frames < FPS:                 # wait for camera + ground truth
            rclpy.spin_once(n, timeout_sec=0.1)
        for x, y, button, caption in WAYPOINTS:
            n.caption = caption
            if button:
                n.mode_pub.publish(String(data=button))
            if button == 'FOLLOW' and caption.startswith('Key 2 -> FOLLOW again'):
                end = n.frames + 10 * FPS     # person waits, cart catches up
                while n.frames < end:
                    n.person_pub.publish(Twist())
                    rclpy.spin_once(n, timeout_sec=0.05)
                continue
            while not n.walk_to(x, y):
                rclpy.spin_once(n, timeout_sec=0.05)
        end = n.frames + int(HOLD_LAST_SEC * FPS)
        while n.frames < end:
            rclpy.spin_once(n, timeout_sec=0.05)
    finally:
        n.person_pub.publish(Twist())
        n.ffmpeg.stdin.close()
        n.ffmpeg.wait()
        os.killpg(bridge.pid, signal.SIGINT)   # ros2 run + its child
        rclpy.shutdown()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', OUT_MP4, '-vf',
                    'setpts=PTS/4,fps=10,scale=720:-1', '-loop', '0', '-q:v', '60',
                    OUT_WEBP], check=True)
    print(f'wrote {OUT_MP4} ({n.frames / FPS:.1f} s) and {OUT_WEBP}')


if __name__ == '__main__':
    main()
