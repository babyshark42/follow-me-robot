#!/usr/bin/env python3
"""
Generate the ROS 2 architecture diagram of the CURRENT code.

One description of the system (NODES / GZ_PORTS below) produces:
  Presentation/Smart_Cart_Architecture_A4.pdf   A4 landscape, print-ready
  docs/media/architecture.png                   same page, for README
  docs/architecture/architecture.rosdiag.json   open/edit in ROS2 Diagrammer
                                                (https://pboon09.github.io/ros2_diagrammer/)

Run from the repository root:
  python3 docs/architecture/make_architecture.py

Keep NODES in sync with the create_publisher / create_subscription calls
in packages/*/ when the code changes.
"""

import json
import os
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                      # noqa: E402
from matplotlib.patches import FancyBboxPatch, Rectangle  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))

# ── System description ───────────────────────────────────────────────────
# kind: own = our node · sim = simulation only · ready = ready-made · test = not launched
# pubs: (topic, type, note)   subs: (topic, type)
# srvs / clis: service servers / clients (name, type, note)
NODES = [
    dict(id='teleop', file='teleop_person_node.py', name='/teleop_person_node',
         pkg='smart_cart_behaviour', kind='own', x=40, y=66,
         pubs=[('/person/cmd_vel', 'geometry_msgs/Twist', '@20Hz'),
               ('/remote/button', 'std_msgs/String', 'no subscriber'),
               ('/remote/button_int', 'std_msgs/Int32', 'no subscriber')],
         subs=[('/person/odom', 'nav_msgs/Odometry')],
         clis=[('/nav/set_mode', 'smart_cart_interfaces/SetMode', 'keys 1/2/3/4')],
         params=['W/A/S/D move person · 1/2/3/4 = STOP/FOLLOW/IDLE/SUMMON',
                 'linear 0.6 m/s, angular 0.5 rad/s (+/- to change)'],
         desc='Keyboard: drives the person and acts as the remote'),
    dict(id='nav', file='navigation_node.py', name='/navigation_node',
         pkg='smart_cart_navigation', kind='own', x=330, y=66,
         pubs=[('/nav/current_mode', 'std_msgs/String', '@2Hz + on change'),
               ('/nav/status', 'smart_cart_interfaces/NavStatus', '@2Hz'),
               ('/cmd_vel_raw', 'geometry_msgs/Twist', '0 in IDLE/STOP @2Hz')],
         subs=[('/uwb/distances', 'smart_cart_interfaces/UwbRanges'),
               ('/odom', 'nav_msgs/Odometry')],
         srvs=[('/nav/set_mode', 'smart_cart_interfaces/SetMode', '5 modes')],
         params=['FOLLOW/SUMMON refused while the UWB tag is not heard',
                 'mode = idle, target_timeout = 5.0 s',
                 '/nav/current_mode = heartbeat for the followers'],
         desc='Mode state machine IDLE/FOLLOW/STOP/MANUAL/SUMMON, UWB watchdog'),
    dict(id='summon', file='summon_node.py', name='/summon_node',
         pkg='smart_cart_behaviour', kind='own', x=620, y=455,
         pubs=[('/cmd_vel_raw', 'geometry_msgs/Twist', '@20Hz in SUMMON'),
               ('/summon/state', 'std_msgs/String', 'on change')],
         subs=[('/nav/current_mode', 'std_msgs/String'),
               ('/uwb/distances', 'smart_cart_interfaces/UwbRanges'),
               ('/scan', 'sensor_msgs/LaserScan'),
               ('/tf', 'tf2_msgs/TFMessage')],
         clis=[('/nav/set_mode', 'smart_cart_interfaces/SetMode', 'IDLE when done/failed')],
         params=['GO / WAIT / WALL_LEFT|RIGHT / DONE / FAILED, stop at 1.0 m',
                 'Bug2 + TangentBug side choice, wall gap 0.40 m'],
         desc='Come to the user: drive at the UWB position, go round shelves (Bug)'),
    dict(id='cart_teleop', file='cart_teleop_node.py', name='/cart_teleop_node',
         pkg='smart_cart_behaviour', kind='test', x=910, y=66,
         pubs=[('/cmd_vel_raw', 'geometry_msgs/Twist', '@10Hz in MANUAL, through safety')],
         subs=[('/nav/current_mode', 'std_msgs/String')],
         clis=[('/nav/set_mode', 'smart_cart_interfaces/SetMode', 'MANUAL, IDLE on exit')],
         params=['not started by launch: ros2 run'],
         desc='Drive the cart by keyboard in MANUAL mode'),
    dict(id='uwb', file='uwb_simulator_node.py', name='/uwb_simulator_node',
         pkg='smart_cart_navigation', kind='sim', x=40, y=250,
         pubs=[('/uwb/distances', 'smart_cart_interfaces/UwbRanges', '@20Hz, stamped'),
               ('/uwb/distance', 'std_msgs/Float32', 'debug'),
               ('/uwb/angle', 'std_msgs/Float32', 'debug'),
               ('/uwb/markers', 'visualization_msgs/MarkerArray', 'RViz')],
         subs=[('/smart_cart/ground_truth', 'nav_msgs/Odometry'),
               ('/person/ground_truth', 'nav_msgs/Odometry'),
               ('/odom', 'nav_msgs/Odometry'),
               ('/person/odom', 'nav_msgs/Odometry'),
               ('/uwb/sim_dropout', 'std_msgs/Float32')],
         params=['noise 0.08 m + bias 0.02 m, max range 10 m',
                 'nlos_bias_m (launch nlos:=): extra range behind shelves',
                 '/uwb/sim_dropout: test input, ros2 topic pub (s of silence)'],
         desc='Simulated ranges from 4 cart anchors to the person tag'),
    dict(id='follow', file='follow_me_{breadcrumb,lqr,mpc}_node.py',
         name='/follow_me_<follower>_node  (one of them, launch follower:=)',
         rosname='/follow_me_breadcrumb_node', pkg='smart_cart_behaviour', kind='own',
         x=620, y=250,
         pubs=[('/cmd_vel_raw', 'geometry_msgs/Twist', '@20Hz in FOLLOW'),
               ('/follow/breadcrumbs', 'visualization_msgs/Marker', 'RViz')],
         subs=[('/nav/current_mode', 'std_msgs/String'),
               ('/uwb/distances', 'smart_cart_interfaces/UwbRanges'),
               ('/scan', 'sensor_msgs/LaserScan'),
               ('/tf', 'tf2_msgs/TFMessage')],
         params=['config/follower.yaml: hold 1.2/1.6 m, caution 0.3 m/s, ...',
                 'TF odom->base_link, base_link->lidar_link',
                 'breadcrumb = P (default) · lqr = LQR steering · mpc = QP/OSQP',
                 'person_filter:=rw|cv (Kalman model of the user)',
                 'direct = follow_me_node.py: same pubs/subs minus',
                 '  /follow/breadcrumbs and /tf (drives straight at the user)'],
         desc='Trilateration + Kalman (odom) + trail tracking (P, LQR or MPC) + LiDAR avoidance'),
    dict(id='safety', file='obstacle_stop_node.py', name='/obstacle_stop_node',
         pkg='smart_cart_behaviour', kind='own', x=910, y=250,
         pubs=[('/cmd_vel', 'geometry_msgs/Twist', '@20Hz (drive:=gz)'),
               ('/diff_drive_controller/cmd_vel', 'geometry_msgs/TwistStamped', 'ros2_ctrl')],
         subs=[('/cmd_vel_raw', 'geometry_msgs/Twist'),
               ('/scan', 'sensor_msgs/LaserScan'),
               ('/ultrasonic/left', 'sensor_msgs/LaserScan'),
               ('/ultrasonic/right', 'sensor_msgs/LaserScan'),
               ('/ultrasonic/rear_left', 'sensor_msgs/LaserScan'),
               ('/ultrasonic/rear_right', 'sensor_msgs/LaserScan')],
         params=['zones 0.40/0.80/1.50 m -> 0/50/80 %',
                 'rear_sensors (bumper layout): no backing up < 0.30 m',
                 'stamped_output, lidar_x 0.25 (basket) / 0.40 (bumper)',
                 'LiDAR stale > 0.5 s -> hold still, no turning'],
         desc='Last gate before the wheels: scales speed by closest obstacle'),
    dict(id='ekf', file='sensor_covariance_node.py → ekf_filter_node',
         name='/sensor_covariance_node + robot_localization  (localization:=ekf)',
         rosname='/ekf_filter_node', pkg='smart_cart_navigation', kind='own', x=910, y=455,
         pubs=[('/odometry/filtered', 'nav_msgs/Odometry', '@30Hz'),
               ('/tf', 'tf2_msgs/TFMessage', 'odom->base_link')],
         subs=[('/odom', 'nav_msgs/Odometry'),
               ('/imu', 'sensor_msgs/Imu')],
         params=['covariance node: /odom -> /odom/wheel (+ vy = -0.25 wz),',
                 '  /imu -> /imu/data (gyro sigma 0.01 rad/s)',
                 'ekf.yaml: 2D, fuses wheel vx, vy, wz + gyro wz',
                 'only then: DiffDrive TF -> /wheel_tf (not bridged)'],
         desc='IMU + wheel odometry EKF; the only odom->base_link publisher in ekf mode'),
    dict(id='random', file='random_person_node.py ×3', name='/random_person{,_2,_3}_node',
         pkg='smart_cart_behaviour', kind='sim', x=40, y=455,
         pubs=[('/<ns>/cmd_vel', 'geometry_msgs/Twist', '@10Hz')],
         subs=[('/<ns>/ground_truth', 'nav_msgs/Odometry'),
               ('/smart_cart/ground_truth', 'nav_msgs/Odometry'),
               ('/person/ground_truth', 'nav_msgs/Odometry'),
               ('/<other>/ground_truth', 'nav_msgs/Odometry')],
         params=['person_ns · random_people:=false skips them'],
         desc='Random walking shoppers that avoid shelves, cart and person'),
    dict(id='rsp', file='robot_state_publisher', name='(ready-made)',
         pkg='robot_state_publisher', kind='ready', x=330, y=455,
         rosname='/robot_state_publisher',
         pubs=[('/tf_static', 'tf2_msgs/TFMessage', ''),
               ('/robot_description', 'std_msgs/String', '')],
         subs=[('/joint_states', 'sensor_msgs/JointState')],
         params=['robot_description (xacro)'],
         desc='Cart links TF from the URDF'),
]

# Gazebo + ros_gz_bridge ports, left → right along the bottom bar
GZ_PORTS = [
    ('sub', '/person/cmd_vel', 'geometry_msgs/Twist'),
    ('pub', '/person/odom', 'nav_msgs/Odometry'),
    ('sub', '/<ns>/cmd_vel ×3', 'geometry_msgs/Twist'),
    ('pub', '/<ns>/ground_truth ×3', 'nav_msgs/Odometry'),
    ('pub', '/odom', 'nav_msgs/Odometry'),
    ('pub', '/smart_cart/ground_truth', 'nav_msgs/Odometry'),
    ('pub', '/person/ground_truth', 'nav_msgs/Odometry'),
    ('pub', '/imu @100Hz', 'sensor_msgs/Imu'),
    ('pub', '/joint_states', 'sensor_msgs/JointState'),
    ('pub', '/tf', 'tf2_msgs/TFMessage'),
    ('pub', '/clock → all nodes', 'rosgraph_msgs/Clock'),
    ('pub', '/scan @10Hz', 'sensor_msgs/LaserScan'),
    ('pub', '/ultrasonic/left', 'sensor_msgs/LaserScan'),
    ('pub', '/ultrasonic/right', 'sensor_msgs/LaserScan'),
    ('pub', '/ultrasonic/rear_left', 'sensor_msgs/LaserScan'),
    ('pub', '/ultrasonic/rear_right', 'sensor_msgs/LaserScan'),
    ('sub', '/cmd_vel', 'geometry_msgs/Twist'),
]

MODE_TABLE = [
    ('MODE (key)', '/cmd_vel_raw comes from'),
    ('IDLE (3)', 'navigation_node: 0'),
    ('FOLLOW (2)', 'follow node'),
    ('STOP (1)', 'navigation_node: 0'),
    ('MANUAL', 'cart_teleop_node'),
    ('SUMMON (4)', 'summon_node'),
    ('no UWB > 1 s', 'follow node stops'),
    ('no UWB > 5 s', 'FOLLOW/SUMMON -> IDLE'),
    ('no mode > 1.5 s', 'follow/summon stop'),
]

RULES = ('Rules: /cmd_vel_raw comes from the follow node in FOLLOW, summon_node in SUMMON, cart_teleop_node in MANUAL and '
         'navigation_node (0) in IDLE/STOP · /cmd_vel only from obstacle_stop_node · obstacle_stop only '
         'scales speed, the follow node steers · modes change only through the /nav/set_mode '
         'service (smart_cart_interfaces/SetMode: mode → success, message, current_mode) · no actions')
QOS = ('QoS/TF: every topic default reliable, depth 10 · odom→base_link from DiffDrive via /tf (ekf_filter_node with localization:=ekf) · '
       'base_link→links from robot_state_publisher · /clock bridged for use_sim_time nodes · '
       'ground truth = OdometryPublisher (world frame), not wheel odom · drive:=ros2_control: '
       'joint_state_broadcaster + diff_drive_controller publish /odom, /tf, /joint_states instead')

# ── Drawing constants (units = pt on an A4 landscape page, y grows down) ──
PAGE_W, PAGE_H = 842 * 1.4142, 842          # 1190.8 x 842
CARD_W = 228
ROW = 7.4
HEAD = 24
SECTIONS = ['Publishers', 'Subscribers', 'Service servers', 'Service clients',
            'Action servers', 'Action clients', 'Parameters']
GREEN = '#1B7A4E'
BLUE = '#1F5FBF'
INK = '#1C2026'
MUTED = '#5A6270'
FILL = {'own': 'white', 'sim': '#EEF0F3', 'ready': '#F6F7F9', 'test': '#F6F7F9'}
EDGE_STYLE = {'own': '-', 'sim': '-', 'ready': '--', 'test': '--'}
MONO = 'DejaVu Sans Mono'
SANS = 'DejaVu Sans'
BAR_Y, BAR_H = 700, 90


def strip(t):
    return t.split(' ')[0]


def layout_cards():
    """Row y positions for every endpoint; returns {node_id: card geometry}."""
    cards = {}
    for n in NODES:
        y = n['y'] + HEAD
        rows = {}
        for sec in SECTIONS:
            y += ROW + 1                     # section title
            items = {'Publishers': n['pubs'], 'Subscribers': n['subs'],
                     'Service servers': n.get('srvs', []),
                     'Service clients': n.get('clis', []),
                     'Parameters': n['params']}.get(sec, [])
            key = {'Publishers': 'pub', 'Subscribers': 'sub',
                   'Service servers': 'srv', 'Service clients': 'cli'}.get(sec)
            for i, it in enumerate(items):
                if key:
                    rows[(key, it[0])] = y + i * ROW + ROW / 2
            y += max(len(items), 0) * ROW + 3
        cards[n['id']] = dict(x=n['x'], y=n['y'], w=CARD_W, h=y - n['y'] + 4, rows=rows)
    return cards


def port_geometry():
    n = len(GZ_PORTS)
    x0, x1 = 60, PAGE_W - 40
    w = (x1 - x0) / n
    ports = {}
    for i, (role, topic, typ) in enumerate(GZ_PORTS):
        ports[strip(topic)] = dict(role=role, x=x0 + i * w + 2, w=w - 4,
                                   y=BAR_Y + 6, h=34, label=topic, type=typ)
    return ports


def connections():
    """(src, dst) pairs: node→node, gz→node, node→gz by matching topic names."""
    pubs = defaultdict(list)
    subs = defaultdict(list)
    for n in NODES:
        for t, *_ in n['pubs']:
            pubs[t].append(n['id'])
        for t, *_ in n['subs']:
            subs[t].append(n['id'])
    for role, topic, _ in GZ_PORTS:
        (pubs if role == 'pub' else subs)[strip(topic)].append('gz')
    out = []
    for t, ps in pubs.items():
        for p in ps:
            for s in subs.get(t, []):
                if p != s:
                    out.append((t, p, s))
    return out


def draw(path_pdf, path_png):
    cards = layout_cards()
    ports = port_geometry()
    fig = plt.figure(figsize=(PAGE_W / 72, PAGE_H / 72))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, PAGE_W)
    ax.set_ylim(PAGE_H, 0)
    ax.axis('off')

    # Title + legend
    ax.text(28, 26, 'Smart Cart (follow-me) — ROS 2 System Architecture (as implemented)',
            fontsize=14, weight='bold', family=SANS, color=INK, va='center')
    ax.text(600, 26, 'ROS 2 Jazzy + Gazebo Harmonic · generated from the code by '
            'docs/architecture/make_architecture.py', fontsize=7, family=SANS, color=MUTED, va='center')
    ly = 44
    ax.plot([28, 52], [ly, ly], color=GREEN, lw=1.6)
    ax.text(56, ly, 'topic: Publisher ● → Subscriber', fontsize=6, va='center', family=SANS)
    ax.plot([200, 224], [ly, ly], color=BLUE, lw=1.2, ls=(0, (3, 1.5)))
    ax.text(228, ly, 'service: client ○ → server', fontsize=6, va='center', family=SANS)
    ax.text(330, ly, 'no actions', fontsize=6, va='center', family=SANS, color=MUTED)
    for i, (kind, label) in enumerate([('own', 'own node'), ('ready', 'ready-made / test only'),
                                       ('sim', 'simulation only')]):
        bx = 400 + i * 120
        ax.add_patch(Rectangle((bx, ly - 5), 16, 10, fc=FILL[kind], ec=INK, lw=0.7,
                               ls=EDGE_STYLE[kind]))
        ax.text(bx + 20, ly, label, fontsize=6, va='center', family=SANS)
    ax.plot([28, PAGE_W - 28], [54, 54], color=INK, lw=1.2)

    # Cards
    for n in NODES:
        c = cards[n['id']]
        ax.add_patch(FancyBboxPatch((c['x'], c['y']), c['w'], c['h'],
                                    boxstyle='round,pad=0,rounding_size=4',
                                    fc=FILL[n['kind']], ec=INK, lw=0.8, ls=EDGE_STYLE[n['kind']],
                                    zorder=2))
        ax.text(c['x'] + 7, c['y'] + 9, n['file'], fontsize=7, weight='bold',
                family=MONO, zorder=3)
        ax.text(c['x'] + 7, c['y'] + 18, n['name'], fontsize=5.5, family=MONO,
                color=MUTED, zorder=3)
        ax.plot([c['x'], c['x'] + c['w']], [c['y'] + HEAD - 2] * 2, color='#C9CDD3',
                lw=0.5, zorder=3)
        y = c['y'] + HEAD
        for sec in SECTIONS:
            ax.text(c['x'] + 7, y + ROW / 2 + 0.5, sec, fontsize=5.2, weight='bold',
                    family=SANS, zorder=3, va='center')
            y += ROW + 1
            if sec == 'Publishers':
                lines = [f'{t} : {ty} {note}'.rstrip() for t, ty, note in n['pubs']]
            elif sec == 'Subscribers':
                lines = [f'{t} : {ty}' for t, ty in n['subs']]
            elif sec in ('Service servers', 'Service clients'):
                items = n.get('srvs' if sec == 'Service servers' else 'clis', [])
                lines = [f'{t} : {ty} {note}'.rstrip() for t, ty, note in items]
            elif sec == 'Parameters':
                lines = n['params']
            else:
                lines = []
            for i, ln in enumerate(lines):
                ax.text(c['x'] + 12, y + i * ROW + ROW / 2, ln, fontsize=5, family=MONO,
                        color=MUTED if sec == 'Parameters' else INK, zorder=3, va='center')
            y += len(lines) * ROW + 3
            if sec in ('Subscribers', 'Action clients'):
                ax.plot([c['x'] + 4, c['x'] + c['w'] - 4], [y - 1.5] * 2, color='#E1E4E8',
                        lw=0.4, zorder=3)

    # Mode table (yellow note)
    mx, my = 330, 300
    ax.add_patch(FancyBboxPatch((mx, my), 228, 18 + 12 * len(MODE_TABLE), boxstyle='round,pad=0,rounding_size=3',
                                fc='#FFF9DB', ec='#D9B84A', lw=0.8, zorder=2))
    for i, (a, b) in enumerate(MODE_TABLE):
        w = 'bold' if i == 0 else 'normal'
        ax.text(mx + 10, my + 12 + i * 12, a, fontsize=6, family=MONO, weight=w, zorder=3)
        ax.text(mx + 88, my + 12 + i * 12, b, fontsize=6, family=MONO, weight=w, zorder=3)

    # Gazebo bar + ports
    ax.add_patch(FancyBboxPatch((40, BAR_Y), PAGE_W - 70, BAR_H,
                                boxstyle='round,pad=0,rounding_size=4', fc='#EEF0F3',
                                ec=MUTED, lw=0.8, ls='--', zorder=1))
    for p in ports.values():
        ax.add_patch(FancyBboxPatch((p['x'], p['y']), p['w'], p['h'],
                                    boxstyle='round,pad=0,rounding_size=2', fc='white',
                                    ec=MUTED, lw=0.6, ls='--', zorder=2))
        cx = p['x'] + p['w'] / 2
        ax.text(cx, p['y'] + 7, 'Publisher' if p['role'] == 'pub' else 'Subscriber',
                fontsize=5, weight='bold', ha='center', family=SANS, zorder=3)
        ax.text(cx, p['y'] + 17, p['label'], fontsize=4.6, ha='center', family=MONO, zorder=3)
        ax.text(cx, p['y'] + 27, p['type'], fontsize=3.9, ha='center', family=MONO,
                color=MUTED, zorder=3)
    ax.text(50, BAR_Y + 56, 'gz sim + ros_gz_bridge (parameter_bridge)', fontsize=7.5,
            weight='bold', family=MONO)
    ax.text(50, BAR_Y + 67, '/ros_gz_bridge · ready-made, config ros_gz_bridge.yaml',
            fontsize=5.5, family=MONO, color=MUTED)
    ax.text(470, BAR_Y + 56, 'models: smart_cart (DiffDrive, gpu_lidar, 2× ultrasonic front|rear, '
            'OdometryPublisher) · person (DiffDrive, OdometryPublisher) · random_person ×3',
            fontsize=5.5, family=MONO, color=MUTED)
    ax.text(470, BAR_Y + 67, 'world: supermarket.sdf · odom→base_link TF from DiffDrive via /tf (/wheel_tf, unbridged, when localization:=ekf) · IMU 100 Hz',
            fontsize=5.5, family=MONO, color=MUTED)

    # Wires: Manhattan routing through the gutters next to the cards
    gutter_use = defaultdict(int)
    lane_use = [0]

    def gutter(key, base, step):
        k = gutter_use[key]
        gutter_use[key] += 1
        return base + step * (k + 1)

    def side_x(c, side):
        return c['x'] + c['w'] if side == 'R' else c['x']

    def wire(pts, start_dot=True, color=GREEN, dashed=False):
        xs, ys = zip(*pts)
        ax.plot(xs, ys, color=color, lw=0.75, zorder=4, solid_joinstyle='miter',
                ls=(0, (3, 1.5)) if dashed else '-')
        if start_dot:
            ax.plot(*pts[0], 'o', color=color, ms=2.2, zorder=5,
                    mfc='white' if dashed else color)
        (x0, y0), (x1, y1) = pts[-2], pts[-1]
        ax.annotate('', xy=(x1, y1), xytext=(x0, y0), zorder=5,
                    arrowprops=dict(arrowstyle='-|>', color=color, lw=0.75,
                                    mutation_scale=6, shrinkA=0, shrinkB=0))

    # Service calls: client -> server
    servers = {t: n['id'] for n in NODES for t, *_ in n.get('srvs', [])}
    for n in NODES:
        for t, *_ in n.get('clis', []):
            a, b = cards[n['id']], cards[servers[t]]
            ys, yt = a['rows'][('cli', t)], b['rows'][('srv', t)]
            if b['x'] > a['x'] + a['w']:
                gx = gutter(('L', b['x']), b['x'], -5)
                wire([(side_x(a, 'R'), ys), (gx, ys), (gx, yt), (b['x'], yt)],
                     color=BLUE, dashed=True)
            else:
                gx = gutter(('R', b['x']), b['x'] + b['w'], 5)
                wire([(a['x'], ys), (gx, ys), (gx, yt), (b['x'] + b['w'], yt)],
                     color=BLUE, dashed=True)

    for topic, src, dst in connections():
        if src != 'gz' and dst != 'gz':
            a, b = cards[src], cards[dst]
            ys, yt = a['rows'][('pub', topic)], b['rows'][('sub', topic)]
            if b['x'] > a['x'] + a['w']:          # target to the right
                gx = gutter(('L', dst), b['x'], -5)
                wire([(side_x(a, 'R'), ys), (gx, ys), (gx, yt), (b['x'], yt)])
            elif b['x'] + b['w'] < a['x']:        # target to the left
                gx = gutter(('R', dst), b['x'] + b['w'], 5)
                wire([(a['x'], ys), (gx, ys), (gx, yt), (b['x'] + b['w'], yt)])
            else:                                 # same column
                gx = gutter(('R', dst), b['x'] + b['w'], 5)
                wire([(side_x(a, 'R'), ys), (gx, ys), (gx, yt), (side_x(b, 'R'), yt)])
        elif src == 'gz':
            p, b = ports[topic], cards[dst]
            yt = b['rows'][('sub', topic)]
            lane_use[0] += 1
            lane = BAR_Y - 6 - lane_use[0] * 2.6
            px = p['x'] + p['w'] / 2 + (gutter_use[('port', topic)] - 1) * 4
            gutter_use[('port', topic)] += 1
            gx = gutter(('L', dst), b['x'], -5)
            wire([(px, p['y']), (px, lane), (gx, lane), (gx, yt), (b['x'], yt)])
        else:
            a, p = cards[src], ports[topic]
            ys = a['rows'][('pub', topic)]
            lane_use[0] += 1
            lane = BAR_Y - 6 - lane_use[0] * 2.6
            gx = gutter(('R', src), a['x'] + a['w'], 5)
            px = p['x'] + p['w'] / 2 + (gutter_use[('port', topic)] - 1) * 4
            gutter_use[('port', topic)] += 1
            wire([(a['x'] + a['w'], ys), (gx, ys), (gx, lane), (px, lane), (px, p['y'])])

    # Footer
    ax.text(28, PAGE_H - 34, RULES, fontsize=5.6, family=SANS, wrap=True)
    ax.text(28, PAGE_H - 20, QOS, fontsize=5.6, family=SANS)

    fig.savefig(path_pdf)
    fig.savefig(path_png, dpi=200, facecolor='white')
    plt.close(fig)


def rosdiag(path):
    """Same system as a ROS2 Diagrammer document (lines are auto-drawn by name)."""
    pkg_names = sorted({n['pkg'] for n in NODES} | {'ros_gz_bridge'})
    colors = ['#2E7D32', '#1565C0', '#6A1B9A', '#EF6C00', '#455A64']
    packages = [dict(id=f'pkg_{i + 1}', name=p, kind='pkg', description='',
                     namespace='', buildType='ament_python', license='MIT', version='0.1.0',
                     maintainer=dict(name='babyshark42', email=''),
                     visual=dict(showFrame=False, position=dict(x=0, y=0),
                                 size=dict(width=380, height=120), color=colors[i % 5]))
                for i, p in enumerate(pkg_names)]
    pkg_id = {p['name']: p['id'] for p in packages}
    nodes, endpoints = [], []
    ep = 0

    def iface(t):
        a, b = t.split('/')
        return f'{a}/msg/{b}'

    scale = 1.6
    all_nodes = NODES + [dict(
        id='gz', file='parameter_bridge', name='/ros_gz_bridge', pkg='ros_gz_bridge',
        x=40, y=BAR_Y, desc='Gazebo Harmonic + ros_gz_bridge (ros_gz_bridge.yaml)',
        pubs=[(strip(t), ty, '') for r, t, ty in GZ_PORTS if r == 'pub'],
        subs=[(strip(t), ty) for r, t, ty in GZ_PORTS if r == 'sub'],
        params=['config_file = ros_gz_bridge.yaml'])]
    for i, n in enumerate(all_nodes):
        nid = f'node_{i + 1}'
        nodes.append(dict(
            id=nid, packageId=pkg_id[n['pkg']], executable=n['file'].split(' ')[0],
            nodeName=n.get('rosname', n['name']).strip('/'), namespaceOverride=None,
            description=n.get('desc', ''), language='python',
            parameters=[dict(id=f'param_{i + 1}_{k}', name=f'p{k}', type='string',
                             defaultValue='', description=s)
                        for k, s in enumerate(n['params'])],
            visual=dict(position=dict(x=int(n['x'] * scale), y=int(n['y'] * scale)),
                        width=400, accentColor=None, sectionVisibility={}, collapsed=False)))
        for t, ty, *note in n['pubs']:
            ep += 1
            endpoints.append(dict(id=f'ep_{ep}', nodeId=nid, role='publisher', name=t,
                                  nameScope='absolute', interface=iface(ty),
                                  note=(note[0] if note else '')))
        for t, ty in n['subs']:
            ep += 1
            endpoints.append(dict(id=f'ep_{ep}', nodeId=nid, role='subscriber', name=t,
                                  nameScope='absolute', interface=iface(ty), note=''))
        for key, role in (('srvs', 'serviceServer'), ('clis', 'serviceClient')):
            for t, ty, note in n.get(key, []):
                a, b = ty.split('/')
                ep += 1
                endpoints.append(dict(id=f'ep_{ep}', nodeId=nid, role=role, name=t,
                                      nameScope='absolute', interface=f'{a}/srv/{b}', note=note))
    doc = dict(
        formatVersion=1,
        document=dict(id='doc_smart_cart', name='Smart Cart follow-me (as implemented)',
                      description='Generated by docs/architecture/make_architecture.py',
                      rosDistro='jazzy', createdAt='2026-11-07T00:00:00.000Z',
                      updatedAt='2026-12-10T00:00:00.000Z', appVersion='0.1.0'),
        settings=dict(theme='system', topicNameDisplay='resolved',
                      showInterfacePackagePrefix=True, autoConnectRequiresTypeMatch=False,
                      defaultEdgeShape='step', snapToGrid=True, gridSize=16,
                      enabledInterfacePackages=[], validationsEnabled={}),
        packages=packages, nodes=nodes, endpoints=endpoints, devices=[], files=[],
        annotations=[dict(id='note_1', kind='text', text=RULES, imageAssetId=None,
                          visual=dict(position=dict(x=0, y=-80), size=dict(width=1800, height=30),
                                      fontSize=14, fontWeight=400, fontStyle='normal',
                                      textDecoration='none', color='#555555', align='left',
                                      fill='transparent', borderColor='transparent',
                                      borderStyle='none', borderRadius=0, rotation=0,
                                      zIndex=1))],
        connections=[], customInterfaces=[], assets={})
    with open(path, 'w') as f:
        json.dump(doc, f, indent=1, ensure_ascii=False)


if __name__ == '__main__':
    os.makedirs(os.path.join(ROOT, 'docs', 'media'), exist_ok=True)
    draw(os.path.join(ROOT, 'Presentation', 'Smart_Cart_Architecture_A4.pdf'),
         os.path.join(ROOT, 'docs', 'media', 'architecture.png'))
    rosdiag(os.path.join(ROOT, 'docs', 'architecture', 'architecture.rosdiag.json'))
    print('wrote Presentation/Smart_Cart_Architecture_A4.pdf, docs/media/architecture.png, '
          'docs/architecture/architecture.rosdiag.json')
