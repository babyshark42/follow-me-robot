#!/usr/bin/env python3
"""
3D views rendered by Gazebo: the cart close up, the whole store and the
store seen from behind the cart and the user. Starts a headless simulation
(start_all.launch.py gui:=false), spawns a camera at each pose in turn and
saves one frame.

    python3 docs/figures/make_3d_views.py
    -> docs/media/view_cart.png, view_store.png, view_aisle.png
    python3 docs/figures/make_3d_views.py --bumper
    -> docs/media/view_cart_bumper.png, view_cart_bumper_rear.png
       (sensor_layout:=bumper with goods in the basket, front and rear)
"""

import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from PIL import Image as PILImage

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
MEDIA = os.path.join(ROOT, 'docs', 'media')
CAMERA_SDF = os.path.join(ROOT, 'scripts', 'demo', 'demo_camera.sdf')
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'experiments'))
from compare_followers import LOG_DIR, start_sim  # noqa: E402

# name: (camera position, point it looks at) in the world frame
VIEWS = {
    'view_cart':  ((-7.15, -0.85, 0.95), (-8.0, 0.0, 0.40)),
    'view_store': ((-6.6, -4.6, 6.5), (4.0, 0.3, 0.0)),
    'view_aisle': ((-10.3, -0.9, 1.8), (-4.0, 0.0, 0.5)),
}
BUMPER_VIEWS = {
    'view_cart_bumper':      ((-7.15, -0.85, 0.95), (-8.0, 0.0, 0.40)),
    'view_cart_bumper_rear': ((-8.85, 0.85, 0.95), (-8.0, 0.0, 0.40)),
}


class Grabber(Node):

    def __init__(self):
        super().__init__('view_grabber')
        self.frame, self.count = None, 0
        self.create_subscription(Image, '/demo_cam', self._cb, 10)

    def _cb(self, msg):
        self.frame = PILImage.frombytes('RGB', (msg.width, msg.height), bytes(msg.data))
        self.count += 1


def gz_service(args):
    subprocess.run(['gz', 'service', '-s', '/world/supermarket/remove',
                    '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '2000', '--req', args],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    bumper = '--bumper' in sys.argv
    views = BUMPER_VIEWS if bumper else VIEWS
    os.makedirs(LOG_DIR, exist_ok=True)
    log = open(os.path.join(LOG_DIR, 'views_sim.log'), 'w')
    if bumper:
        sim = start_sim(log, 'breadcrumb', random_people=False, layout='bumper', load=True)
    else:
        sim = start_sim(log, 'breadcrumb', random_people=True)
    bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                               '/demo_cam@sensor_msgs/msg/Image[gz.msgs.Image'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                              start_new_session=True)
    rclpy.init()
    n = Grabber()
    try:
        time.sleep(3)
        for name, ((cx, cy, cz), (tx, ty, tz)) in views.items():
            yaw = math.atan2(ty - cy, tx - cx)
            pitch = math.atan2(cz - tz, math.hypot(tx - cx, ty - cy))   # + looks down
            subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-name', 'view_cam',
                            '-file', CAMERA_SDF, '-x', str(cx), '-y', str(cy),
                            '-z', str(cz), '-P', str(pitch), '-Y', str(yaw)],
                           check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            start = n.count
            while n.count < start + 20:             # let it render a few frames
                rclpy.spin_once(n, timeout_sec=0.1)
            out = os.path.join(MEDIA, name + '.png')
            n.frame.save(out)
            print('wrote', os.path.relpath(out, ROOT), flush=True)
            gz_service('name: "view_cam" type: 2')
            time.sleep(1.0)
    finally:
        n.destroy_node()
        rclpy.shutdown()
        for proc in (bridge, sim):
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


if __name__ == '__main__':
    main()
