#!/usr/bin/env python3
"""
Worked-example figures for the equations in README section 5. Every number
comes from the constants in the code (uwb_filter_node, follow_me_breadcrumb_node,
obstacle_stop_node), so the figures match what the cart does.

    python3 docs/figures/make_equation_figures.py
    -> docs/media/eq_trilateration.png, eq_kalman.png, eq_carrot.png,
       eq_speed.png, eq_lidar_zones.png
"""

import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                   # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle, Wedge  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
MEDIA = os.path.join(ROOT, 'docs', 'media')
sys.path.insert(0, os.path.join(ROOT, 'packages', 'smart_cart_navigation'))
sys.path.insert(0, os.path.join(ROOT, 'packages', 'smart_cart_behaviour'))
from smart_cart_navigation.uwb_filter_node import ANCHORS  # noqa: E402
from smart_cart_behaviour import follow_me_breadcrumb_node as fb  # noqa: E402
from smart_cart_behaviour import obstacle_stop_node as osn  # noqa: E402

USER = '#1e6fd9'      # user / measurements
CART = '#e0561b'      # cart / what the controller computes
INK = '#1f2933'
MUTED = '#7a7f87'
LIGHT = '#d5d8dc'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK,
                     'xtick.color': MUTED, 'ytick.color': MUTED})


def cart_body(ax, x=0.0, y=0.0, yaw=0.0, label=True):
    """Cart outline in base_link terms: body 0.70 x 0.50 m centred 0.25 m behind
    the front axle (base_link), drawn from the front axle at (x, y)."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(-0.60, -0.25), (0.10, -0.25), (0.10, 0.25), (-0.60, 0.25)]
    xy = [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]
    ax.add_patch(plt.Polygon(xy, closed=True, fc='#fbe3d6', ec=CART, lw=1.5, zorder=2))
    ax.plot(x, y, 'o', color=CART, ms=5, zorder=3)
    if label:
        ax.annotate('cart (base_link = front axle)', (x, y), (x - 0.55, y - 0.55),
                    color=CART, fontsize=8.5, arrowprops=dict(arrowstyle='-', color=CART, lw=0.8))


def save(fig, name):
    path = os.path.join(MEDIA, name)
    fig.savefig(path, dpi=150, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print('wrote', os.path.relpath(path, ROOT))


# ── 5.1 Trilateration ─────────────────────────────────────────────────────

def trilateration():
    p = np.array([2.0, 0.5])
    d = [float(np.linalg.norm(p - a)) for a in ANCHORS]
    fig, ax = plt.subplots(figsize=(8.2, 4.4))
    cart_body(ax, 0.25, 0.0, label=False)        # base_link origin is the cart centre here
    ax.plot(0, 0, '+', color=CART, ms=10, mew=1.5)
    ax.annotate('cart centre (0, 0)', (0, 0), (-0.95, -0.75), color=CART, fontsize=8.5,
                arrowprops=dict(arrowstyle='-', color=CART, lw=0.8))
    for i, ((ax_, ay_), di) in enumerate(zip(ANCHORS, d)):
        ax.add_patch(Circle((ax_, ay_), di, fill=False, ec=MUTED, lw=0.9, ls='--'))
        ax.plot(ax_, ay_, 's', color=INK, ms=5, zorder=4)
        ax.text(ax_ + (0.05 if ax_ > 0 else -0.05), ay_ + (0.07 if ay_ > 0 else -0.16),
                f'a{i}', ha='left' if ax_ > 0 else 'right', fontsize=9, color=INK)
        ax.plot([ax_, p[0]], [ay_, p[1]], color=LIGHT, lw=0.8, zorder=1)
    ax.plot(*p, 'o', color=USER, ms=9, zorder=5)
    ax.annotate('user tag p = (2.00, 0.50)', p, (p[0] + 0.25, p[1] + 0.55), color=USER,
                fontsize=9.5, arrowprops=dict(arrowstyle='-', color=USER, lw=0.8))
    rows = '\n'.join(f'd{i} = {di:.3f} m' for i, di in enumerate(d))
    ax.text(3.15, -1.55, 'ranges measured by the 4 anchors\n' + rows +
            '\n\nleast squares on the 3 lines\n(circle 0 minus circles 1-3)\n→ p = (2.00, 0.50)',
            fontsize=8.8, color=INK, va='bottom',
            bbox=dict(boxstyle='round,pad=0.5', fc='#f4f5f7', ec=LIGHT))
    ax.set_xlim(-1.3, 4.8)
    ax.set_ylim(-1.7, 1.9)
    ax.set_aspect('equal')
    ax.grid(alpha=0.25)
    ax.set_xlabel('x in the cart frame [m] (forward)')
    ax.set_ylabel('y [m] (left)')
    ax.set_title('Trilateration: each anchor gives a circle, the user is where they meet',
                 fontsize=10.5, color=INK, loc='left')
    save(fig, 'eq_trilateration.png')


# ── 5.1 Kalman filter ─────────────────────────────────────────────────────

def kalman():
    rng = np.random.default_rng(3)
    dt, n = 0.05, 120                     # 6 s at 20 Hz
    t = np.arange(n) * dt
    truth = np.where(t < 2.0, 3.0, 3.0 + 0.6 * (t - 2.0))   # stands, then walks 0.6 m/s
    z = truth + rng.normal(0, math.sqrt(0.3) * 0.3, n)      # trilateration noise ~0.16 m
    Q, R = fb.PERSON_Q, 0.3
    x, P = z[0], 1000.0
    est, gains = [], []
    for zi in z:
        Pm = P + Q
        K = Pm / (Pm + R)
        x = x + K * (zi - x)
        P = (1 - K) * Pm
        est.append(x)
        gains.append(K)
    fig, ax = plt.subplots(figsize=(8.2, 3.8))
    ax.plot(t, z, '.', color=USER, ms=4, alpha=0.6, label='z: position from trilateration')
    ax.plot(t, truth, color=MUTED, lw=1.2, ls='--', label='true position')
    ax.plot(t, est, color=CART, lw=2, label='p̂: Kalman estimate')
    ax.axvline(2.0, color=LIGHT, lw=1)
    ax.text(0.1, 4.95, 'user stands', color=MUTED, fontsize=8.5)
    ax.text(2.1, 4.95, 'user walks 0.6 m/s', color=MUTED, fontsize=8.5)
    i = 100
    ax.annotate(f'lag ≈ {truth[i] - est[i]:.2f} m\n(the price of smoothing)', (t[i], est[i]),
                (t[i] - 0.4, est[i] - 1.05), fontsize=8.5, color=INK,
                arrowprops=dict(arrowstyle='->', color=INK, lw=0.8))
    ax.text(0.1, 2.15, f'Q = {Q}, R = {R}:  K starts at 1.0 and settles at {gains[-1]:.2f}, '
            f'so each new z moves p̂ by {gains[-1] * 100:.0f} % of the gap',
            fontsize=8.5, color=INK)
    ax.set_ylim(2.0, 5.2)
    ax.set_xlabel('time [s]')
    ax.set_ylabel('x of the user in odom [m]')
    ax.grid(alpha=0.25)
    ax.legend(loc='upper left', bbox_to_anchor=(0.0, 0.92), fontsize=8.5, frameon=False)
    ax.set_title('Kalman filter: smooth the noisy position, at the cost of a small lag',
                 fontsize=10.5, color=INK, loc='left')
    save(fig, 'eq_kalman.png')


# ── 5.2 Carrot on the trail ───────────────────────────────────────────────

def carrot():
    # The user walked forward and turned left round the end of a shelf
    crumbs = [(0.40, 0.10), (0.75, 0.30), (1.05, 0.55), (1.30, 0.85), (1.45, 1.22)]
    user = (1.50, 1.62)
    path = [(0.0, 0.0), *crumbs, user]
    L = fb.path_length(path)
    t1 = fb.point_along(path, fb.LOOKAHEAD_M)
    t2 = fb.point_along(path, 2 * fb.LOOKAHEAD_M)
    a = math.atan2(t1[1], t1[0])
    d_direct = math.hypot(*user)
    kappa = max(2 * abs(py) / (px * px + py * py) for px, py in (t1, t2))
    v_p = min(0.8, 0.6 * (L - 1.0)) * math.cos(a)
    v = min(v_p, fb.CURVE_RATE / kappa, math.sqrt(2 * fb.STOP_DECEL * (d_direct - fb.STOP_AT_M)))
    fig, ax = plt.subplots(figsize=(8.6, 4.6))
    ax.add_patch(Rectangle((0.25, 0.85), 0.75, 1.3, fc=LIGHT, ec=MUTED, lw=0.8))
    ax.text(0.625, 1.75, 'shelf', ha='center', va='center', color=MUTED, fontsize=9)
    cart_body(ax)
    xs, ys = zip(*path)
    ax.plot(xs, ys, '-', color=USER, lw=1.2, alpha=0.6)
    ax.plot(*zip(*crumbs), 'o', color=USER, ms=6, mfc='white', mew=1.5,
            label='crumbs: one every 0.4 m the user walked')
    ax.plot(*user, 'o', color=USER, ms=10)
    ax.annotate('user p̂', user, (user[0] + 0.12, user[1] + 0.05), color=USER, fontsize=9)
    ax.plot([0, user[0]], [0, user[1]], ':', color=MUTED, lw=1.2)
    ax.annotate(f'straight line d = {d_direct:.2f} m\nruns into the shelf', (0.55, 0.59),
                (-0.95, 1.2), color=MUTED, fontsize=8.5,
                arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8))
    ax.plot(*t1, 'D', color=CART, ms=8, zorder=5, label='carrot t: 0.8 m along the trail')
    ax.plot(*t2, 'D', color=CART, ms=6, mfc='white', mew=1.5, zorder=5,
            label='1.6 m along (curvature check)')
    ax.add_patch(FancyArrowPatch((0, 0), t1, arrowstyle='-|>', mutation_scale=12,
                                 color=CART, lw=1.4, zorder=4))
    ax.add_patch(Wedge((0, 0), 0.45, 0, math.degrees(a), fc='none', ec=CART, lw=1))
    ax.text(0.5, 0.02, f'α = {math.degrees(a):.0f}°', color=CART, fontsize=9)
    ax.text(1.95, -0.75,
            f'L = {L:.2f} m (cart → crumbs → user),  α = {a:.2f} rad\n'
            f'P-law:  min(0.8, 0.6·(L − 1))·cos α = {v_p:.2f} m/s\n'
            f'curve:  κ = {kappa:.2f} 1/m  →  0.8/κ = {fb.CURVE_RATE / kappa:.2f} m/s\n'
            f'brake:  √(2·0.5·(d − 1.1)) = '
            f'{math.sqrt(2 * fb.STOP_DECEL * (d_direct - fb.STOP_AT_M)):.2f} m/s\n'
            f'→ v = {v:.2f} m/s (the lowest),  ω = 1.5·α = {1.5 * a:.2f} rad/s',
            fontsize=8.5, color=INK, va='bottom',
            bbox=dict(boxstyle='round,pad=0.5', fc='#f4f5f7', ec=LIGHT))
    ax.set_xlim(-1.0, 4.9)
    ax.set_ylim(-0.85, 2.3)
    ax.set_aspect('equal')
    ax.grid(alpha=0.25)
    ax.set_xlabel('x in the cart frame [m]')
    ax.set_ylabel('y [m]')
    ax.legend(loc='upper right', fontsize=8, frameon=False)
    ax.set_title('Trail following: aim at the carrot on the user\'s trail, not at the user',
                 fontsize=10.5, color=INK, loc='left')
    save(fig, 'eq_carrot.png')


# ── 5.2 Speed limits ──────────────────────────────────────────────────────

def speed():
    d = np.linspace(0.8, 3.5, 400)
    p_law = np.clip(fb.KP_LINEAR * (d - fb.FOLLOW_DIST_M), 0, fb.MAX_LINEAR_VEL)
    p_law[d - fb.FOLLOW_DIST_M <= fb.DEAD_ZONE_M] = 0
    brake = np.sqrt(2 * fb.STOP_DECEL * np.clip(d - fb.STOP_AT_M, 0, None))
    v = np.minimum(p_law, brake)
    fig, ax = plt.subplots(figsize=(8.2, 3.9))
    ax.axvspan(0.8, fb.CLOSE_ENOUGH_ENTER_M, color=LIGHT, alpha=0.6, lw=0)
    ax.axvspan(fb.CLOSE_ENOUGH_ENTER_M, fb.CLOSE_ENOUGH_EXIT_M, color=LIGHT, alpha=0.25, lw=0)
    ax.text(0.83, 0.86, 'hold:\ncart stops', fontsize=8.5, color=INK)
    ax.text(1.23, 0.86, 'hysteresis:\nstays stopped\nuntil d > 1.6', fontsize=8.5, color=INK,
            va='top')
    ax.plot(d, p_law, '--', color=MUTED, lw=1.4)
    ax.text(3.05, 0.83, 'P-law  min(0.8, 0.6·(L − 1))', color=MUTED, fontsize=8.5, ha='center')
    ax.plot(d, brake, ':', color=USER, lw=1.6)
    ax.text(1.75, 0.95, 'brake cap  √(2·0.5·(d − 1.1))', color=USER, fontsize=8.5)
    ax.plot(d, v, color=CART, lw=2.2)
    ax.text(2.45, 0.6, 'speed used = the lower one', color=CART, fontsize=9)
    for x in (1.6, 2.0, 3.0):
        vi = float(np.interp(x, d, v))
        ax.plot(x, vi, 'o', color=CART, ms=6)
        ax.annotate(f'{vi:.2f} m/s', (x, vi), (x + 0.04, vi - 0.12), fontsize=8.5, color=INK)
    ax.set_xlim(0.8, 3.5)
    ax.set_ylim(0, 1.1)
    ax.set_xlabel('distance to the user [m]  (trail length L = straight distance d here)')
    ax.set_ylabel('forward speed v [m/s]')
    ax.grid(alpha=0.25)
    ax.set_title('Forward speed against distance: fast when far, gentle braking to 1.1 m',
                 fontsize=10.5, color=INK, loc='left')
    save(fig, 'eq_speed.png')


# ── 5.3 / 5.4 LiDAR zones ─────────────────────────────────────────────────

def lidar_zones():
    fig, axes = plt.subplots(1, 2, figsize=(12.0, 5.2))
    lx = fb.LIDAR_X_M
    bumper = fb.SELF_HALF_X_M - 0.05
    note = dict(fontsize=8, color=INK)

    ax = axes[0]
    ax.add_patch(Rectangle((bumper, -fb.CAUTION_HALF_Y_M), fb.CAUTION_AHEAD_M,
                           2 * fb.CAUTION_HALF_Y_M, fc='#fdf0d5', ec='#d9a43a', lw=1))
    ax.annotate('caution zone (1.5 × ±0.8 m): something in the corridor,\n'
                'person-sized (< 0.7 m) or moving → v ≤ 0.3 m/s',
                (bumper + 1.2, fb.CAUTION_HALF_Y_M), (-0.75, 1.25), **note,
                arrowprops=dict(arrowstyle='-', color='#d9a43a', lw=0.8))
    ax.add_patch(Rectangle((bumper, -fb.CORRIDOR_HALF_Y_M), 2.6,
                           2 * fb.CORRIDOR_HALF_Y_M, fc='none', ec=CART, lw=1.2, ls='--'))
    ax.annotate('corridor |y| < 0.35 m: r_f = closest hit in it', (bumper + 2.6, 0.2),
                (2.0, 1.25), color=CART, fontsize=8,
                arrowprops=dict(arrowstyle='-', color=CART, lw=0.8))
    for r, lab, y in ((fb.OBSTACLE_STOP_DIST, 'r_f < 0.6 m: wait 2 s, then turn', -1.05),
                      (fb.OBSTACLE_SLOW_DIST, 'r_f < 1.0 m: slow down + steer', -1.3)):
        ax.plot([lx + r] * 2, [-fb.CORRIDOR_HALF_Y_M, fb.CORRIDOR_HALF_Y_M],
                color=CART, lw=1.8)
        ax.annotate(lab, (lx + r, -fb.CORRIDOR_HALF_Y_M), (lx + r + 0.1, y), color=CART,
                    fontsize=8, arrowprops=dict(arrowstyle='-', color=CART, lw=0.8))
    cart_body(ax, label=False)
    ax.add_patch(Rectangle((lx - fb.SELF_HALF_X_M, -fb.SELF_HALF_Y_M), 2 * fb.SELF_HALF_X_M,
                           2 * fb.SELF_HALF_Y_M, fc='none', ec=MUTED, lw=0.9, ls=':'))
    ax.annotate('hits on the cart\'s own body: ignored', (-0.15, fb.SELF_HALF_Y_M),
                (-0.75, 0.75), color=MUTED, fontsize=8,
                arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.8))
    ax.add_patch(Rectangle((-0.25, -fb.CART_HALF_Y_M - fb.SIDE_KEEP_M), 0.70, fb.SIDE_KEEP_M,
                           fc='#f6c3ae', ec='none'))
    ax.annotate('keep 0.12 m beside the front half', (0.0, -0.36), (-0.75, -0.8),
                color=CART, fontsize=8, arrowprops=dict(arrowstyle='-', color=CART, lw=0.8))
    ax.plot(lx, 0, '^', color=INK, ms=7)
    ux, uy = 2.75, 0.05
    ax.add_patch(Circle((ux, uy), fb.PERSON_MASK_M, fc='#dce8fa', ec=USER, lw=1, ls='--'))
    ax.plot(ux, uy, 'o', color=USER, ms=9)
    ax.annotate('user ± 0.45 m: ignored', (ux, uy - fb.PERSON_MASK_M), (2.35, -0.85),
                color=USER, fontsize=8, arrowprops=dict(arrowstyle='-', color=USER, lw=0.8))
    ax.set_xlim(-0.8, 3.4)
    ax.set_ylim(-1.45, 1.6)
    ax.set_aspect('equal')
    ax.grid(alpha=0.2)
    ax.set_xlabel('x in the cart frame [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('Follow node (5.3): how the LiDAR hits are used', fontsize=10, color=INK,
                 loc='left')

    ax = axes[1]
    half = osn.FRONT_ARC_DEG
    rings = ((osn.CAUTION_ZONE_M, '80 %', '#fdf0d5'),
             (osn.SLOW_ZONE_M, '50 %', '#f8d9b0'),
             (osn.EMERGENCY_STOP_M, '0 %', '#f2b8a2'))
    inner = {osn.CAUTION_ZONE_M: osn.SLOW_ZONE_M, osn.SLOW_ZONE_M: osn.EMERGENCY_STOP_M,
             osn.EMERGENCY_STOP_M: 0.0}
    for r, k, col in rings:
        ax.add_patch(Wedge((lx, 0), r, -half, half, fc=col, ec='white', lw=1.5))
        ax.text(lx + (r + inner[r]) / 2 + 0.02, 0, k, ha='center', va='center', fontsize=9,
                color=INK)
        ax.text(lx + r * math.cos(math.radians(half)), r * math.sin(math.radians(half)) + 0.04,
                f'{r:.2f} m', fontsize=8, color=MUTED, ha='center', va='bottom')
    cart_body(ax, label=False)
    ax.plot(lx, 0, '^', color=INK, ms=7)
    ax.annotate('< 0.40 m: no forward speed,\nturning and backing away allowed',
                (lx + 0.25, -0.12), (-0.75, -1.1), **note,
                arrowprops=dict(arrowstyle='-', color=INK, lw=0.8))
    ax.text(1.9, 1.25, f'r = closest LiDAR hit in ±{half:.0f}°\n    or ultrasonic\n'
            'v_out = k·v,  ω_out = k·ω\n\n'
            'example: obstacle at 0.70 m\n→ k = 0.5: 0.60 m/s from the\n'
            '   follow node becomes 0.30 m/s',
            fontsize=8.3, color=INK, va='top',
            bbox=dict(boxstyle='round,pad=0.4', fc='#f4f5f7', ec=LIGHT))
    ax.set_xlim(-0.8, 3.4)
    ax.set_ylim(-1.45, 1.6)
    ax.set_aspect('equal')
    ax.grid(alpha=0.2)
    ax.set_xlabel('x in the cart frame [m]')
    ax.set_title('Safety layer (5.4): share of the speed passed on, by distance',
                 fontsize=10, color=INK, loc='left')
    fig.tight_layout()
    save(fig, 'eq_lidar_zones.png')


if __name__ == '__main__':
    trilateration()
    kalman()
    carrot()
    speed()
    lidar_zones()
