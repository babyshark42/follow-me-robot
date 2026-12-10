#!/usr/bin/env python3
"""
Compare the follow controllers on the same route:
follow_me_node (follower:=direct, straight at the person),
follow_me_breadcrumb_node (follower:=breadcrumb, along the person's trail,
P control) and follow_me_mpc_node (follower:=mpc, along the trail, MPC).

    python3 scripts/experiments/compare_followers.py                    # both, uturn
    python3 scripts/experiments/compare_followers.py --route tight      # both, tight
    python3 scripts/experiments/compare_followers.py breadcrumb         # one
    python3 scripts/experiments/compare_followers.py --no-random        # no pedestrians
    python3 scripts/experiments/compare_followers.py --route tight --dropout 3   # UWB lost 3 s
    python3 scripts/experiments/compare_followers.py --filter cv breadcrumb     # constant-velocity Kalman
    python3 scripts/experiments/compare_followers.py breadcrumb mpc --route walkback
    python3 scripts/experiments/compare_followers.py --nlos 0.3 breadcrumb   # UWB NLOS
    python3 scripts/experiments/compare_followers.py --drive ros2_control breadcrumb
    python3 scripts/experiments/compare_followers.py --launch localization:=ekf breadcrumb

Each run starts its own headless simulation (start_all.launch.py
gui:=false follower:=...). Routes (person waypoints, world frame):
  uturn  down the main aisle, through the 1.5 m gap after shelf A (0.75 m
         from its end) and back along the upper aisle
  tight  same U-turn but hugging the end and top side of shelf A
  crossing  straight down the main aisle; random_person_3 is taken over by
         this script and walks across the aisle at x = 3.2 just after the
         user has passed, i.e. between the user and the cart
  walkback  the user walks 4 m ahead, turns round and walks back past the
         cart (1 m to its left) to behind where it started: the cart has
         to turn round on the spot and follow the other way
  lowbox  straight along the main aisle; once the user is past x = -0.4 a
         0.3 m high box appears on the trail at x = -1.0, between the user
         and the cart. It is below the plane of the LiDAR in the basket
         (0.425 m) but not below the bumper LiDAR (0.25 m) or the front
         ultrasonic sensors (0.275 m)

--layout bumper / --load: sensor_layout:=bumper / basket_load:=true
The test person waits when a random pedestrian is close ahead.

Writes docs/media/follower_compare_<route>[_norandom].png and prints a
metrics table (random pedestrians are drawn grey).
Everything is measured from Gazebo ground truth.
"""

import math
import os
import shutil
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, String
from smart_cart_interfaces.srv import SetMode
from smart_cart_navigation.world_boxes import load_boxes as _load_world_boxes

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
WORLD = os.path.join(ROOT, 'packages', 'smart_cart_gazebo', 'worlds', 'supermarket.sdf')
OUT_PNG = os.path.join(ROOT, 'docs', 'media', 'follower_compare_{route}.png')
LOG_DIR = os.path.join(ROOT, 'log', 'compare_followers')

ROUTES = {
    'uturn': [(6.25, -0.3), (6.25, 3.0), (1.5, 3.0)],
    # 0.35 m past the shelf end; 0.47 m above its top edge (closer and the
    # test person, who has no avoidance, clips the shelf itself)
    'tight': [(5.85, -0.3), (5.85, 2.2), (1.5, 2.2)],
    'crossing': [(6.0, -0.3)],
    # Starts at (-6, 0), cart at (-8, 0). Back along y = 1.0: 0.5 m between
    # the user's body and the cart's side (the test person cannot avoid it)
    'walkback': [(-2.0, 0.0), (-2.0, 1.0), (-9.5, 1.0)],
    'lowbox': [(4.0, -0.3)],
}
LOWBOX = (-1.0, -0.15, 0.30, 0.30, 0.0)     # cx, cy, sx, sy, yaw; 0.3 m high
LOWBOX_AFTER_X = -0.4                        # appears once the user is past this x
LOWBOX_SDF = ('<sdf version="1.9"><model name="lowbox"><static>true</static><link name="l">'
              '<collision name="c"><geometry><box><size>0.3 0.3 0.3</size></box></geometry>'
              '</collision><visual name="v"><geometry><box><size>0.3 0.3 0.3</size></box>'
              '</geometry><material><diffuse>0.9 0.2 0.2 1</diffuse></material></visual>'
              '</link></model></sdf>')
PLOT_VIEW = {'walkback': (-10.5, -1.0, -1.5, 2.5),    # x0, x1, y0, y1
             'lowbox': (-9.0, 5.0, -2.0, 2.0)}
DEFAULT_VIEW = (-1.0, 8.0, -1.5, 4.6)
CROSSER = 'random_person_3'
CROSS_FROM, CROSS_TO = (3.2, -0.95), (3.2, 1.0)   # clear of both shelves
CROSS_AFTER_M = 0.5       # start crossing once the user is this far past x = 3.2
CROSS_SPEED = 0.4
REACHED_M = 1.6           # cart caught up if it ends within the hold distance
PEDESTRIANS = ('random_person', 'random_person_2', 'random_person_3')
DROPOUT_AT_Y = 1.0        # --dropout: silence UWB once the user is past this y
YIELD_M = 1.0             # test person waits for a pedestrian this close ahead
YIELD_HALF_RAD = math.radians(60)
PERSON_SPEED = 0.6
HOLD_END_SEC = 12.0
RUN_TIMEOUT_SEC = 150.0
CART_L, CART_W = 0.70, 0.50
TOUCH_M = 0.05            # clearance below this counts as touching
PERSON_R = 0.22           # body radius of the user and the pedestrians (torso)


def load_boxes():
    """Obstacle boxes (cx, cy, sx, sy, yaw) a cart could hit, from the world SDF."""
    return _load_world_boxes(WORLD)


def cart_outline(cart):
    """Points on the cart rectangle (world frame)."""
    x, y, yaw = cart
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for i in range(9):
        u = -CART_L / 2 + CART_L * i / 8
        pts += [(u, -CART_W / 2), (u, CART_W / 2)]
    for i in range(1, 6):
        v = -CART_W / 2 + CART_W * i / 6
        pts += [(-CART_L / 2, v), (CART_L / 2, v)]
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in pts]


def person_gap(cart, person):
    """Gap between the cart rectangle and the user's body (0 = touching)."""
    return max(0.0, min(math.hypot(px - person[0], py - person[1])
                        for px, py in cart_outline(cart)) - PERSON_R)


def clearance(cart, boxes):
    """Smallest gap between the cart rectangle and any box (0 = touching)."""
    outline = cart_outline(cart)
    best = math.inf
    for bx, by, sx, sy, byaw in boxes:
        bc, bs = math.cos(-byaw), math.sin(-byaw)
        for wx, wy in outline:
            px, py = wx - bx, wy - by
            lx, ly = bc * px - bs * py, bs * px + bc * py
            dx, dy = max(abs(lx) - sx / 2, 0.0), max(abs(ly) - sy / 2, 0.0)
            best = min(best, math.hypot(dx, dy))
    return best


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Runner(Node):

    def __init__(self):
        super().__init__('compare_followers')
        self.cart = self.person = None
        self.mode = None
        self.peds = {}            # name -> (x, y, yaw)
        for name in PEDESTRIANS:
            self.create_subscription(
                Odometry, f'/{name}/ground_truth',
                lambda m, n=name: self.peds.__setitem__(n, self._pose(m)), 10)
        self.crosser_pub = self.create_publisher(Twist, f'/{CROSSER}/cmd_vel', 10)
        self.yield_ignore = set()   # pedestrians the user just walks past
        self.mode_srv = self.create_client(SetMode, '/nav/set_mode')
        self.dropout_pub = self.create_publisher(Float32, '/uwb/sim_dropout', 10)
        self.person_pub = self.create_publisher(Twist, '/person/cmd_vel', 10)
        self.create_subscription(Odometry, '/smart_cart/ground_truth', self._cart_cb, 10)
        self.create_subscription(Odometry, '/person/ground_truth', self._person_cb, 10)
        self.create_subscription(String, '/nav/current_mode',
                                 lambda m: setattr(self, 'mode', m.data), 10)

    def request_mode(self, mode, timeout=5.0):
        """Call /nav/set_mode; True if navigation_node switched to it."""
        client = self.mode_srv
        if not client.wait_for_service(timeout_sec=timeout):
            return False
        future = client.call_async(SetMode.Request(mode=mode))
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.done() and future.result().success

    @staticmethod
    def _pose(m):
        p = m.pose.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))

    def _cart_cb(self, m):
        p = m.pose.pose
        self.cart = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _person_cb(self, m):
        p = m.pose.pose
        self.person = (p.position.x, p.position.y, yaw_of(p.orientation))

    def walk_to(self, x, y):
        t, arrived = steer(self.person, x, y, PERSON_SPEED)
        if self._pedestrian_ahead():
            t.linear.x = 0.0          # wait like a shopper; pedestrians turn away
        self.person_pub.publish(t)
        return arrived

    def cross_to(self, x, y, speed):
        t, arrived = steer(self.peds[CROSSER], x, y, speed)
        self.crosser_pub.publish(t)
        return arrived

    def _pedestrian_ahead(self):
        px, py, pyaw = self.person
        for name, (ox, oy, _) in self.peds.items():
            if name in self.yield_ignore:
                continue
            bearing = math.atan2(oy - py, ox - px) - pyaw
            if (math.hypot(ox - px, oy - py) < YIELD_M and
                    abs(math.atan2(math.sin(bearing), math.cos(bearing))) < YIELD_HALF_RAD):
                return True
        return False


def steer(pose, x, y, speed):
    """(Twist, arrived): turn towards (x, y), walk once roughly facing it."""
    px, py, pyaw = pose
    t = Twist()
    if math.hypot(x - px, y - py) < 0.15:
        return t, True
    err = math.atan2(y - py, x - px) - pyaw
    err = math.atan2(math.sin(err), math.cos(err))
    t.angular.z = max(-1.5, min(1.5, 2.5 * err))
    t.linear.x = speed if abs(err) < 0.3 else 0.0
    return t, False


def stop_node(name):
    """SIGINT the process running ROS node `name` (launched with __node:=)."""
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                args = f.read().split(b'\0')
        except OSError:
            continue
        if f'__node:={name}'.encode() in args:
            os.kill(int(pid), signal.SIGINT)


def start_sim(log, follower='breadcrumb', random_people=True, person_filter='rw',
              drive='gz', nlos=0.0, layout='basket', load=False, **extra):
    # A gz server left over from an earlier run shares the topics and the new
    # one never publishes; clear it first
    subprocess.run(['pkill', '-9', '-f', 'gz sim -r'], check=False)
    time.sleep(1)
    proc = subprocess.Popen(
        ['ros2', 'launch', 'smart_cart_behaviour', 'start_all.launch.py', 'gui:=false',
         f'follower:={follower}', f'random_people:={str(random_people).lower()}',
         f'person_filter:={person_filter}', f'drive:={drive}', f'nlos:={nlos}',
         f'sensor_layout:={layout}', f'basket_load:={str(load).lower()}',
         *[f'{k}:={v}' for k, v in extra.items()]],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    deadline = time.monotonic() + 90
    while time.monotonic() < deadline:
        with open(log.name) as f:
            if 'READY' in f.read():
                return proc
        time.sleep(1)
    raise RuntimeError('simulation did not become READY')


def run(follower, route, random_people=True, dropout=0.0, person_filter='rw',
        drive='gz', nlos=0.0, layout='basket', load=False, extra=None):
    extra = extra or {}
    dropout_sec = dropout
    os.makedirs(LOG_DIR, exist_ok=True)
    sim_log = open(os.path.join(LOG_DIR, f'{follower}_{route}_sim.log'), 'w')
    sim = start_sim(sim_log, follower, random_people, person_filter, drive, nlos,
                    layout, load, **extra)
    lowbox_placed = route != 'lowbox'
    time.sleep(3)
    waypoints = ROUTES[route]
    if route == 'crossing':
        stop_node(f'{CROSSER}_node')      # this script walks it instead
    crosser = 'approach'

    rclpy.init()
    n = Runner()
    boxes = load_boxes()
    trace = []                    # (t, cart, person)
    peds = []                     # (t, {name: (x, y)})
    try:
        start_t = time.monotonic()
        while n.cart is None or n.person is None:
            rclpy.spin_once(n, timeout_sec=0.1)
            if time.monotonic() - start_t > 30.0:
                raise RuntimeError('no ground truth from the simulation')
        # FOLLOW is refused until the UWB tag has been heard
        while not n.request_mode('FOLLOW'):
            for _ in range(5):
                rclpy.spin_once(n, timeout_sec=0.1)
        t0 = time.monotonic()
        wp, end_t = 0, None
        while time.monotonic() - t0 < RUN_TIMEOUT_SEC:
            rclpy.spin_once(n, timeout_sec=0.05)
            if wp < len(waypoints) and n.walk_to(*waypoints[wp]):
                wp += 1
            if not lowbox_placed and n.person[0] > LOWBOX_AFTER_X:
                subprocess.Popen(['ros2', 'run', 'ros_gz_sim', 'create', '-name', 'lowbox',
                                  '-string', LOWBOX_SDF, '-x', str(LOWBOX[0]),
                                  '-y', str(LOWBOX[1]), '-z', '0.15'],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                lowbox_placed = True
                print(f'  t={time.monotonic() - t0:5.1f}s low box placed', flush=True)
            # UWB silent while the user turns round the end of the shelf
            if dropout and n.person[1] > DROPOUT_AT_Y:
                n.dropout_pub.publish(Float32(data=dropout))
                print(f'  t={time.monotonic() - t0:5.1f}s UWB dropout {dropout:.1f}s at '
                      f'user ({n.person[0]:.2f},{n.person[1]:.2f})', flush=True)
                dropout = 0.0
            if route == 'crossing' and CROSSER in n.peds:
                before = crosser
                if crosser == 'approach' and n.cross_to(*CROSS_FROM, PERSON_SPEED):
                    crosser = 'wait'
                elif crosser == 'wait' and n.person[0] > CROSS_FROM[0] + CROSS_AFTER_M:
                    crosser = 'cross'
                elif crosser == 'cross' and n.cross_to(*CROSS_TO, CROSS_SPEED):
                    crosser = 'done'
                elif crosser in ('wait', 'done'):
                    n.crosser_pub.publish(Twist())
                # Someone standing at the side of the aisle: walk past them
                n.yield_ignore = {CROSSER} if crosser == 'wait' else set()
                if crosser != before:
                    cx, cy, _ = n.peds[CROSSER]
                    print(f'  t={time.monotonic() - t0:5.1f}s crosser {before} -> {crosser} '
                          f'at ({cx:.2f},{cy:.2f}), user x={n.person[0]:.2f}', flush=True)
            if wp == len(waypoints) and end_t is None:
                end_t = time.monotonic() + HOLD_END_SEC
            if end_t and time.monotonic() > end_t:
                break
            if not trace or time.monotonic() - t0 - trace[-1][0] >= 0.05:
                trace.append((time.monotonic() - t0, n.cart, n.person))
                peds.append(dict(n.peds))
        n.person_pub.publish(Twist())
        n.request_mode('STOP', timeout=1.0)
    finally:
        n.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(sim.pid, signal.SIGINT)
            sim.wait(timeout=15)
        except ProcessLookupError:
            pass
        except subprocess.TimeoutExpired:
            pass
        try:
            os.killpg(sim.pid, signal.SIGKILL)   # gz server can outlive launch
        except ProcessLookupError:
            pass
        sim_log.close()
        # Keep every run's log (the next run of the same route overwrites it)
        runs = os.path.join(LOG_DIR, 'runs')
        os.makedirs(runs, exist_ok=True)
        kept = os.path.join(runs, f'{follower}_{route}_{time.strftime("%H%M%S")}.log')
        shutil.copy(sim_log.name, kept)
        print(f'  log: {os.path.relpath(kept, ROOT)}', flush=True)

    if route == 'lowbox':
        boxes = boxes + [LOWBOX]
    gaps = [clearance(c, boxes) for _, c, _ in trace]
    dt = 0.05
    stuck, stuck_from = 0.0, None
    for (ta, ca, pa), (tb, cb, _) in zip(trace, trace[1:]):
        speed = math.hypot(cb[0] - ca[0], cb[1] - ca[1]) / max(tb - ta, 1e-3)
        if math.hypot(pa[0] - ca[0], pa[1] - ca[1]) > 2.0 and speed < 0.05:
            stuck += tb - ta
            stuck_from = ta if stuck_from is None else stuck_from
        elif stuck_from is not None:
            if tb - stuck_from > 1.0:
                print(f'  stuck {stuck_from:5.1f}-{tb:5.1f}s with the user '
                      f'{math.hypot(pa[0] - ca[0], pa[1] - ca[1]):.1f} m away, cart at '
                      f'({ca[0]:.2f},{ca[1]:.2f})', flush=True)
            stuck_from = None
    log_text = open(sim_log.name).read()
    _, c_end, p_end = trace[-1]
    final = math.hypot(p_end[0] - c_end[0], p_end[1] - c_end[1])
    ped_dists = [person_gap(c, ped)
                 for (_, c, _), seen in zip(trace, peds) for ped in seen.values()]
    # Closest approach to a pedestrian: cart speed and where they were
    closest = min(((person_gap(c, ped), i, ped) for i, ((_, c, _), seen)
                   in enumerate(zip(trace, peds)) for ped in seen.values()),
                  default=None)
    if closest:
        g, i, ped = closest
        (ta, ca, _), (tb, cb, _) = trace[max(i - 2, 0)], trace[min(i + 2, len(trace) - 1)]
        v = math.hypot(cb[0] - ca[0], cb[1] - ca[1]) / max(tb - ta, 1e-3)
        dx, dy = ped[0] - ca[0], ped[1] - ca[1]
        bearing = math.degrees(math.atan2(dy, dx) - ca[2])
        bearing = (bearing + 180) % 360 - 180
        print(f'  closest pedestrian {g:.2f} m at t={trace[i][0]:.1f}s: cart speed '
              f'{v:.2f} m/s, pedestrian at {bearing:+.0f}° from the cart heading', flush=True)
    return dict(
        follower=follower, route=route, trace=trace, peds=peds,
        random_people=random_people, dropout=dropout_sec, person_filter=person_filter,
        drive=drive, nlos=nlos, layout=layout, load=load, extra=extra,
        mpc_fallbacks=log_text.count('[MPC] OSQP'),
        min_ped=min(ped_dists, default=math.inf),
        min_user=min(person_gap(c, p) for _, c, p in trace),
        reached=wp == len(waypoints) and final <= REACHED_M,
        min_gap=min(gaps),
        touch_sec=sum(dt for g in gaps if g < TOUCH_M),
        stuck_sec=stuck,
        avoid_events=log_text.count('[AVOID] Obstacle'),
        final_dist=final,
        duration=trace[-1][0],
    )


def plot(results):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    fig, axes = plt.subplots(1, len(results), figsize=(6.5 * len(results), 5.2),
                             squeeze=False)
    for ax, r in zip(axes[0], results):
        for bx, by, sx, sy, _ in load_boxes():
            ax.add_patch(Rectangle((bx - sx / 2, by - sy / 2), sx, sy,
                                   color='#9e9e9e', alpha=0.6, lw=0))
        px = [p[0] for _, _, p in r['trace']]
        py = [p[1] for _, _, p in r['trace']]
        cx = [c[0] for _, c, _ in r['trace']]
        cy = [c[1] for _, c, _ in r['trace']]
        for name in PEDESTRIANS:
            pts = [seen[name] for seen in r['peds'] if name in seen]
            if pts:
                ax.plot([q[0] for q in pts], [q[1] for q in pts], ':', color='#8a8a8a',
                        lw=1.2, label='random pedestrians' if name == PEDESTRIANS[0] else None)
        ax.plot(px, py, '--', color='#1e6fd9', lw=1.6, label='person')
        ax.plot(cx, cy, '-', color='#e0561b', lw=2.2, label='cart')
        ax.plot(cx[0], cy[0], 'o', color='#e0561b')
        ax.plot(px[-1], py[-1], 's', color='#1e6fd9')
        x0, x1, y0, y1 = PLOT_VIEW.get(r['route'], DEFAULT_VIEW)
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        title = (f"{r['follower']} ({r['route']}): shelf gap {r['min_gap']:.2f} m, "
                 f"stuck {r['stuck_sec']:.1f} s, stop at {r['final_dist']:.2f} m")
        if r['min_ped'] < math.inf:
            title += f", pedestrian gap {r['min_ped']:.2f} m"
        if r['dropout']:
            title += f", UWB lost {r['dropout']:.0f} s"
        if r['nlos']:
            title += f", NLOS +{r['nlos']:.2f} m"
        if r['drive'] != 'gz':
            title += f", {r['drive']}"
        if r['layout'] != 'basket' or r['load']:
            title += f", {r['layout']}{' + load' if r['load'] else ''}"
        ax.set_title(title, fontsize=9)
        ax.legend(loc='lower right', fontsize=8)
    fig.tight_layout()
    out = OUT_PNG.format(route=results[0]['route'])
    if not results[0]['random_people']:
        out = out.replace('.png', '_norandom.png')
    if results[0]['dropout']:
        out = out.replace('.png', '_dropout.png')
    if results[0]['person_filter'] != 'rw':
        out = out.replace('.png', f"_{results[0]['person_filter']}.png")
    if results[0]['nlos']:
        out = out.replace('.png', '_nlos.png')
    if results[0]['drive'] != 'gz':
        out = out.replace('.png', f"_{results[0]['drive']}.png")
    if results[0]['extra']:
        # Experimental launch args: keep the figures in docs/media untouched
        tag = '_'.join(f'{k}{v}' for k, v in results[0]['extra'].items())
        out = os.path.join(LOG_DIR, os.path.basename(out).replace('.png', f'_{tag}.png'))
    if results[0]['layout'] != 'basket':
        out = out.replace('.png', f"_{results[0]['layout']}.png")
    if results[0]['load']:
        out = out.replace('.png', '_load.png')
    if len(results) == 1:
        out = out.replace('.png', f"_{results[0]['follower']}.png")
    fig.savefig(out, dpi=130)
    return out


def main():
    args = sys.argv[1:]
    route = 'uturn'
    if '--route' in args:
        i = args.index('--route')
        route = args[i + 1]
        del args[i:i + 2]
    random_people = '--no-random' not in args
    args = [a for a in args if a != '--no-random']
    person_filter = 'rw'
    if '--filter' in args:
        i = args.index('--filter')
        person_filter = args[i + 1]
        del args[i:i + 2]
    dropout = 0.0
    if '--dropout' in args:
        i = args.index('--dropout')
        dropout = float(args[i + 1])
        del args[i:i + 2]
    nlos = 0.0
    if '--nlos' in args:
        i = args.index('--nlos')
        nlos = float(args[i + 1])
        del args[i:i + 2]
    drive = 'gz'
    if '--drive' in args:
        i = args.index('--drive')
        drive = args[i + 1]
        del args[i:i + 2]
    layout = 'basket'
    if '--layout' in args:
        i = args.index('--layout')
        layout = args[i + 1]
        del args[i:i + 2]
    load = '--load' in args
    args = [a for a in args if a != '--load']
    extra = {}                    # --launch name:=value (repeatable)
    while '--launch' in args:
        i = args.index('--launch')
        k, v = args[i + 1].split(':=')
        extra[k] = v
        del args[i:i + 2]
    followers = args or ['direct', 'breadcrumb']
    results = [run(f, route, random_people, dropout, person_filter, drive, nlos, layout, load,
                   extra) for f in followers]
    print(f"{'follower':<11} {'reached':>7} {'min gap':>8} {'touch s':>8} "
          f"{'stuck s':>8} {'avoid':>6} {'final d':>8} {'time s':>7} {'ped gap':>8} "
          f"{'user gap':>9} {'mpc fb':>7}")
    for r in results:
        print(f"{r['follower']:<11} {str(r['reached']):>7} {r['min_gap']:8.2f} "
              f"{r['touch_sec']:8.1f} {r['stuck_sec']:8.1f} {r['avoid_events']:6d} "
              f"{r['final_dist']:8.2f} {r['duration']:7.1f} {r['min_ped']:8.2f} "
              f"{r['min_user']:9.2f} {r['mpc_fallbacks']:7d}")
    print(f'wrote {plot(results)}')


if __name__ == '__main__':
    main()
