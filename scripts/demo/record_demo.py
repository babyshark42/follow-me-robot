#!/usr/bin/env python3
"""
Record the demo video: one short scene per feature, each in a fresh
headless simulation, joined into one file.

    python3 scripts/demo/record_demo.py              # all scenes, ~10 min
    python3 scripts/demo/record_demo.py crossing     # re-record one scene, re-join
    python3 scripts/demo/record_demo.py --controllers   # P, LQR and MPC, ~5 min

-> docs/media/demo.mp4 (real time) and docs/media/demo.webp (6x speed)
   --controllers: docs/media/demo_controllers.mp4 / .webp - the same tight
   U-turn driven by the P follower, the LQR follower and the MPC follower

Each scene starts start_all.launch.py gui:=false (via compare_followers.start_sim),
spawns a top-down camera (demo_camera.sdf), walks the user along fixed
waypoints and presses the remote buttons. The overlay shows the breadcrumb
trail (/follow/breadcrumbs), what the follow node is doing (its [CAUTION] /
[BLOCKED] / [AVOID] / [SIDE] log lines on /rosout) and how much the safety
layer cuts the speed (/cmd_vel against /cmd_vel_raw). Positions are Gazebo
ground truth.
"""

import math
import os
import pty
import signal
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker
from PIL import Image as PILImage, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'experiments'))
from compare_followers import (  # noqa: E402
    CROSS_FROM, CROSS_TO, CROSSER, CROSS_SPEED, PERSON_SPEED, ROUTES, Runner,
    start_sim, stop_node)

MEDIA = os.path.join(ROOT, 'docs', 'media')
OUT_MP4 = os.path.join(MEDIA, 'demo.mp4')
OUT_WEBP = os.path.join(MEDIA, 'demo.webp')
WORK = os.path.join(ROOT, 'log', 'demo')

HFOV = 1.6
W, H, FPS = 1280, 720, 15
TITLE_SEC = 3.0
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
MONO = '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'


def world_to_px(cam, x, y, z=0.3):
    cx, cy, cz = cam
    span_x = 2 * (cz - z) * math.tan(HFOV / 2)
    span_y = span_x * H / W
    return (W / 2 + (x - cx) / span_x * W, H / 2 - (y - cy) / span_y * H)


class Recorder(Runner):
    """compare_followers.Runner (poses, user walking with yielding, the
    crosser) plus the camera, overlay and the scene's video file."""

    def __init__(self, cam, out):
        super().__init__()
        self.cam = cam
        self.caption = ''
        self.key = ''
        self.frames = 0             # written to the video, title card included
        self.scene_start = 0        # frame where the scene itself starts
        self.recording = False
        self.got_image = False
        self.odom = None
        self.crumbs = []
        self.cmd_raw = Twist()
        self.cmd = Twist()
        self.state, self.state_until = '', 0.0
        self.controller = ''
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(Marker, '/follow/breadcrumbs', self._crumbs_cb, 10)
        self.create_subscription(Twist, '/cmd_vel_raw',
                                 lambda m: setattr(self, 'cmd_raw', m), 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', m), 10)
        self.create_subscription(Log, '/rosout', self._log_cb, 50)
        self.create_subscription(Image, '/demo_cam', self._image_cb, 10)
        self.font = ImageFont.truetype(FONT, 22)
        self.big = ImageFont.truetype(FONT, 44)
        self.small = ImageFont.truetype(MONO, 18)
        self.ffmpeg = subprocess.Popen(
            ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
             '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264',
             '-pix_fmt', 'yuv420p', '-crf', '23', out], stdin=subprocess.PIPE)

    # ── Inputs ────────────────────────────────────────────────────────────

    def _odom_cb(self, m):
        p = m.pose.pose
        q = p.orientation
        self.odom = (p.position.x, p.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def _crumbs_cb(self, m):
        self.crumbs = [(p.x, p.y) for p in m.points]

    def _log_cb(self, m):
        if m.name not in FOLLOW_NODES:
            return
        now, text = time.monotonic(), m.msg
        if text.startswith('[MPC] trail') or text.startswith('[LQR] trail'):
            self.state, self.state_until = ('sharp turn: P turns the cart first, then '
                                            f'{text[1:4]} takes over'), now + 0.8
        elif text.startswith('[MPC] OSQP'):
            self.state, self.state_until = 'MPC: no QP solution, P command this cycle', now + 0.8
        elif text.startswith('[CAUTION]'):
            reason = text.split()[1]
            if self.state_until < now or self.state.startswith('CAUTION'):
                self.state, self.state_until = f'CAUTION ({reason}): max 0.3 m/s', now + 0.8
        elif text.startswith('[BLOCKED]'):
            self.state, self.state_until = 'BLOCKED: waiting 2 s', now + 2.0
        elif text.startswith('[AVOID] Obstacle'):
            self.state, self.state_until = 'AVOID: turning towards the trail', now + 6.0
        elif text.startswith('[AVOID] Path clear'):
            self.state, self.state_until = 'AVOID done: back on the trail', now + 1.0
        elif text.startswith('[SIDE]') and self.state_until < now:
            self.state, self.state_until = 'SIDE: easing away from the shelf', now + 0.8
        elif text.startswith('[LIDAR]') and self.state_until < now:
            self.state, self.state_until = 'SLOW: obstacle ahead', now + 0.6

    def _odom_to_world(self, pts):
        """Crumbs are in odom; odom drifts from the world a little."""
        if self.odom is None:
            return []
        gx, gy, gyaw = self.cart
        ox, oy, oyaw = self.odom
        d = gyaw - oyaw
        c, s = math.cos(d), math.sin(d)
        return [(gx + c * (x - ox) - s * (y - oy), gy + s * (x - ox) + c * (y - oy))
                for x, y in pts]

    # ── Frames ────────────────────────────────────────────────────────────

    def _image_cb(self, msg):
        self.got_image = True
        if not self.recording or self.cart is None or self.person is None:
            return
        img = PILImage.frombytes('RGB', (msg.width, msg.height), bytes(msg.data))
        d = ImageDraw.Draw(img, 'RGBA')
        px = lambda x, y: world_to_px(self.cam, x, y)  # noqa: E731

        if self.mode == 'FOLLOW':
            for x, y in self._odom_to_world(self.crumbs[1:-1]):
                u, v = px(x, y)
                d.ellipse([u - 5, v - 5, u + 5, v + 5], fill=(255, 150, 0, 230))
        for name, (x, y, _) in self.peds.items():
            u, v = px(x, y)
            d.ellipse([u - 14, v - 14, u + 14, v + 14], outline=(90, 90, 90, 255), width=3)
            d.text((u + 16, v - 26), 'shopper', fill=(70, 70, 70, 255), font=self.small)
        for (x, y, yaw), label, col in ((self.cart, 'CART', (230, 80, 30)),
                                        (self.person, 'USER', (30, 110, 230))):
            u, v = px(x, y)
            d.ellipse([u - 16, v - 16, u + 16, v + 16], outline=col + (255,), width=3)
            d.line([u, v, u + 24 * math.cos(yaw), v - 24 * math.sin(yaw)],
                   fill=col + (255,), width=3)
            d.text((u + 18, v - 30), label, fill=col + (255,), font=self.small)

        d.rectangle([0, 0, W, 44], fill=(0, 0, 0, 170))
        d.text((14, 9), self.caption, fill='white', font=self.font)
        if self.controller:
            label = 'controller: ' + self.controller
            tw = d.textlength(label, font=self.small)
            d.rectangle([W - tw - 34, H - 84, W - 10, H - 48], fill=(20, 60, 140, 210))
            d.text((W - tw - 22, H - 78), label, fill='white', font=self.small)
        if self.state and time.monotonic() < self.state_until and self.mode == 'FOLLOW':
            d.rectangle([0, 46, W, 80], fill=(200, 60, 20, 190))
            d.text((14, 51), 'cart: ' + self.state, fill='white', font=self.font)
        if self.key:
            d.rectangle([W - 260, 52, W - 10, 92], fill=(30, 30, 30, 200))
            d.text((W - 248, 60), self.key, fill='white', font=self.small)

        raw, out = self.cmd_raw.linear.x, self.cmd.linear.x
        safety = f'{out / raw:4.0%}' if abs(raw) > 0.02 else ' -- '
        dist = math.hypot(self.person[0] - self.cart[0], self.person[1] - self.cart[1])
        d.rectangle([0, H - 40, W, H], fill=(0, 0, 0, 170))
        d.text((14, H - 31),
               f't={(self.frames - self.scene_start) / FPS:5.1f}s  mode={self.mode or "?":<6}  '
               f'user {dist:4.2f} m  v={out:4.2f} m/s  w={self.cmd.angular.z:+4.2f} rad/s  '
               f'safety passes {safety}',
               fill='white', font=self.small)
        self._write(img)

    def _write(self, img):
        self.ffmpeg.stdin.write(img.tobytes())
        self.frames += 1

    def title_card(self, title, lines):
        img = PILImage.new('RGB', (W, H), (24, 28, 34))
        d = ImageDraw.Draw(img)
        d.text((80, 220), title, fill='white', font=self.big)
        for i, line in enumerate(lines):
            d.text((80, 310 + i * 40), line, fill=(200, 205, 210), font=self.font)
        for _ in range(int(TITLE_SEC * FPS)):
            self._write(img)
        self.scene_start = self.frames
        self.recording = True

    def close(self):
        self.ffmpeg.stdin.close()
        self.ffmpeg.wait()

    # ── Scene helpers (all advance in video time, i.e. camera frames) ─────

    def spin_frames(self, sec, every=None):
        end = self.frames + int(sec * FPS)
        while self.frames < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if every:
                every()

    def press(self, mode):
        for _ in range(20):
            if self.request_mode(mode):
                return
            rclpy.spin_once(self, timeout_sec=0.2)

    def walk(self, *points, every=None, hold_still=True):
        for x, y in points:
            while not self.walk_to(x, y):
                rclpy.spin_once(self, timeout_sec=0.05)
                if every:
                    every()
        if hold_still:
            self.person_pub.publish(Twist())


# ── Scenes ────────────────────────────────────────────────────────────────

def scene_manual(n):
    """MANUAL: the real cart_teleop_node, keys typed into its terminal."""
    master, slave = pty.openpty()
    teleop = subprocess.Popen(['ros2', 'run', 'smart_cart_behaviour', 'cart_teleop_node'],
                              stdin=slave, stdout=slave, stderr=slave,
                              start_new_session=True)

    def drain():                                 # a full pty blocks its prints
        try:                                     # and with them its ROS thread
            while os.read(master, 4096):
                pass
        except OSError:
            pass
    threading.Thread(target=drain, daemon=True).start()
    n.spin_frames(4.0)                           # node starts and switches to MANUAL

    def key(k, label, caption, sec):
        n.key, n.caption = f'key {label}', caption
        os.write(master, k.encode())
        n.spin_frames(sec)

    key(' ', 'SPACE', 'MANUAL: cart_teleop_node switches the cart to MANUAL', 2.0)
    key('a', 'A', 'A = turn left on the spot', 2.0)
    key('w', 'W', 'W = forward 0.3 m/s', 3.0)
    key('d', 'D', 'D = turn right', 2.0)
    key('w', 'W', 'W = forward', 3.0)
    key('d', 'D', 'D = turn right, towards the user', 1.0)
    key('w', 'W', 'W = forward into the user: the safety layer slows, then stops it', 8.0)
    key('s', 'S', 'S = back away: allowed even this close', 2.5)
    key(' ', 'SPACE', 'SPACE = stop', 2.0)
    key('\x03', 'Ctrl+C', 'Quit teleop: the cart goes back to IDLE', 3.0)
    n.key = ''
    teleop.wait(timeout=10)
    os.close(master)
    os.close(slave)


def scene_follow(n):
    n.caption = 'IDLE: the cart waits while the user walks away'
    n.walk((-4.0, 0.0))
    n.spin_frames(1.0)
    n.press('FOLLOW')
    n.caption = 'Key 2 = FOLLOW: the cart follows the user\'s trail (orange dots)'
    n.walk((-0.5, -0.3), hold_still=False)
    n.press('STOP')
    n.caption = 'Key 1 = STOP while moving: the cart stops at once'
    n.walk((4.5, -0.3))
    n.spin_frames(2.0)
    n.press('FOLLOW')
    n.caption = 'Key 2 = FOLLOW again: the cart catches up and holds ~1.2 m'
    n.spin_frames(12.0)
    n.press('IDLE')
    n.caption = 'Key 3 = IDLE'
    n.spin_frames(2.0)


def scene_route(route, intro, caption):
    def scene(n):
        n.press('FOLLOW')
        n.caption = intro
        n.walk((-1.0, -0.2), hold_still=False)
        n.caption = caption
        n.walk(*ROUTES[route])
        n.caption = 'The user stops: the cart comes up behind and holds'
        n.spin_frames(15.0)
    return scene


def scene_pedestrian(stand_sec, captions):
    """random_person_3 is driven by this script (its node is stopped): it waits
    at the side of the aisle and steps in between the user and the cart once
    the user has passed. captions: waiting, stepping in, [walking on], clear."""
    def scene(n):
        stop_node(f'{CROSSER}_node')
        n.caption = 'A shopper walks to the side of the aisle'
        while not n.cross_to(*CROSS_FROM, PERSON_SPEED):
            rclpy.spin_once(n, timeout_sec=0.05)
        n.crosser_pub.publish(Twist())
        n.yield_ignore = {CROSSER}           # the user walks past them
        n.press('FOLLOW')
        n.caption = captions[0]
        target = (CROSS_FROM[0], -0.2) if stand_sec else CROSS_TO
        st = {'phase': 'wait', 'until': 0}

        def crosser():
            p = st['phase']
            if p == 'wait' and n.person[0] > CROSS_FROM[0] + 0.5:
                st['phase'], n.caption = 'in', captions[1]
                n.yield_ignore = set()
            elif p == 'in' and n.cross_to(*target, CROSS_SPEED):
                if stand_sec:
                    st['phase'], st['until'] = 'stand', n.frames + stand_sec * FPS
                else:
                    st['phase'], n.caption = 'done', captions[-1]
            elif p == 'stand' and n.frames >= st['until']:
                st['phase'], n.caption = 'out', captions[2]
            elif p == 'out' and n.cross_to(*CROSS_FROM, CROSS_SPEED):
                st['phase'], n.caption = 'done', captions[-1]
            elif p in ('wait', 'stand', 'done'):
                n.crosser_pub.publish(Twist())

        n.walk(ROUTES['crossing'][0], every=crosser)
        while st['phase'] != 'done':
            rclpy.spin_once(n, timeout_sec=0.05)
            crosser()
        n.spin_frames(15.0, every=crosser)
    return scene


SCENES = {
    'manual': dict(
        title='1  MANUAL', cam=(-7.0, 0.5, 6.0), random_people=False,
        lines=['Drive the cart by keyboard (cart_teleop_node).',
               'Commands still pass the safety layer: it stops before the user.',
               'Backing away is always allowed.'],
        run=scene_manual),
    'follow': dict(
        title='2  FOLLOW and the remote buttons', cam=(-0.5, 0.0, 10.0),
        random_people=False,
        lines=['IDLE: the cart waits.  FOLLOW: it follows the user\'s trail.',
               'STOP: it stops at once.  FOLLOW again: it catches up.'],
        run=scene_follow),
    'tight': dict(
        title='3  Tight U-turn round a shelf', cam=(3.0, 1.0, 7.0), random_people=False,
        lines=['The user turns close round the end of the shelf.',
               'The cart follows the trail instead of cutting the corner.'],
        run=scene_route('tight', 'FOLLOW: the cart follows the user into the store',
                        'Tight U-turn: the cart drives along the trail (orange dots)')),
    'crossing': dict(
        title='4  A shopper walks in between', cam=(3.0, 0.0, 7.0), random_people=True,
        lines=['A shopper waits at the side, then crosses between the user and the cart.',
               'The cart slows to 0.3 m/s, waits if needed, then carries on.'],
        run=scene_pedestrian(0, [
            'FOLLOW along the main aisle; a shopper waits at the side',
            'The shopper crosses between the user and the cart',
            'The way is clear: the cart follows the user again'])),
    'blocked': dict(
        title='5  A shopper stops in front of the cart', cam=(3.0, 0.0, 7.0),
        random_people=True,
        lines=['The shopper stands in the aisle for 5 s, then steps back.',
               'The cart waits 2 s, then turns away; it goes back to the trail once clear.'],
        run=scene_pedestrian(5, [
            'FOLLOW along the main aisle; a shopper waits at the side',
            'The shopper stops in the cart\'s way',
            'The shopper steps back to the side',
            'The cart goes back to the trail and follows the user'])),
    'shoppers': dict(
        title='6  Store with shoppers walking around', cam=(2.5, 0.8, 10.0),
        random_people=True,
        lines=['Three shoppers walk at random; the user waits for them like a shopper.',
               'The cart follows the trail round the shelf and keeps clear of everyone.'],
        run=scene_route('uturn', 'FOLLOW with three shoppers walking around',
                        'U-turn round the shelf with shoppers in the store')),
}


CONTROLLER_SCENES = {
    'p_tight': dict(
        title='P-control (default)', follower='breadcrumb', controller='P (carrot 0.8 m)',
        cam=(3.0, 1.0, 7.0), random_people=False,
        lines=['Steers at a point 0.8 m ahead on the trail:  ω = 1.5·α',
               'Same as the state feedback ω = −[1.88, 1.50]·[e_lateral, e_heading]',
               'Gazebo, tight U-turn: reached 2/2, closest to the shelf 0.20–0.23 m'],
        run=scene_route('tight', 'P-control: FOLLOW into the store',
                        'Tight U-turn round the end of the shelf')),
    'lqr_tight': dict(
        title='LQR steering (follower:=lqr)', follower='lqr',
        controller='LQR (Q = diag(4, 0.25), R = 1)', cam=(3.0, 1.0, 7.0), random_people=False,
        lines=['ω = v·κ − K(v)·[e_lateral, e_heading], K from the discrete Riccati equation',
               'Error measured at the closest point of the trail (no look-ahead)',
               'Offline it steered 2–4 times harder than P and passed the shelf closer'],
        run=scene_route('tight', 'LQR: FOLLOW into the store',
                        'Tight U-turn round the end of the shelf')),
    'mpc_tight': dict(
        title='MPC (follower:=mpc)', follower='mpc', controller='MPC (2 s plan, OSQP)',
        cam=(3.0, 1.0, 7.0), random_people=False,
        lines=['Plans v and ω 2 s ahead along the trail as a QP, every 0.05 s',
               'Constraints: speed limits, wheel acceleration, shelf corridor from LiDAR',
               'Gazebo, tight U-turn: reached 3/3, but touched the shelf in 1 of 3 runs'],
        run=scene_route('tight', 'MPC: FOLLOW into the store',
                        'Tight U-turn round the end of the shelf')),
}
FOLLOW_NODES = {'follow_me_breadcrumb_node', 'follow_me_lqr_node', 'follow_me_mpc_node'}


def record_scene(name, spec, out):
    os.makedirs(WORK, exist_ok=True)
    log = open(os.path.join(WORK, f'{name}_sim.log'), 'w')
    sim = start_sim(log, spec.get('follower', 'breadcrumb'), spec['random_people'])
    bridge = None
    rclpy.init()
    n = Recorder(spec['cam'], out)
    n.controller = spec.get('controller', '')
    try:
        cx, cy, cz = spec['cam']
        subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-name', 'demo_camera',
                        '-file', os.path.join(HERE, 'demo_camera.sdf'),
                        '-x', str(cx), '-y', str(cy), '-z', str(cz),
                        '-P', '1.5708', '-Y', '1.5708'], check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                                   '/demo_cam@sensor_msgs/msg/Image[gz.msgs.Image'],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                  start_new_session=True)
        start = time.monotonic()
        while n.cart is None or n.person is None or not n.got_image:
            rclpy.spin_once(n, timeout_sec=0.1)
            if time.monotonic() - start > 60:
                raise RuntimeError('no camera image or ground truth')
        n.title_card(spec['title'], spec['lines'])
        spec['run'](n)
        print(f'  {name}: {n.frames / FPS:.0f} s', flush=True)
    finally:
        n.person_pub.publish(Twist())
        n.close()
        n.destroy_node()
        rclpy.shutdown()
        for proc in (bridge, sim):
            if proc is None:
                continue
            try:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=15)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                pass
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        log.close()


def main():
    args = sys.argv[1:]
    scenes, out_mp4, out_webp = SCENES, OUT_MP4, OUT_WEBP
    if '--controllers' in args:
        args.remove('--controllers')
        scenes = CONTROLLER_SCENES
        out_mp4 = os.path.join(MEDIA, 'demo_controllers.mp4')
        out_webp = os.path.join(MEDIA, 'demo_controllers.webp')
    names = args or list(scenes)
    os.makedirs(WORK, exist_ok=True)
    parts = []
    for name in names:
        out = os.path.join(WORK, f'{name}.mp4')
        record_scene(name, scenes[name], out)
        parts.append(out)
    parts = [os.path.join(WORK, f'{name}.mp4') for name in scenes]
    if not all(os.path.exists(p) for p in parts):
        print('recorded', ', '.join(names), '- other scenes missing, not joined')
        return
    listing = os.path.join(WORK, 'parts.txt')
    with open(listing, 'w') as f:
        f.writelines(f"file '{p}'\n" for p in parts)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0',
                    '-i', listing, '-c', 'copy', out_mp4], check=True)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', out_mp4, '-vf',
                    'setpts=PTS/6,fps=8,scale=640:-1', '-loop', '0', '-q:v', '55',
                    out_webp], check=True)
    print(f'wrote {out_mp4} and {out_webp}')


if __name__ == '__main__':
    main()
