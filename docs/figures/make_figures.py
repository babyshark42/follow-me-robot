#!/usr/bin/env python3
"""
Dimension drawings for the README, read straight from the model files.

  docs/media/cart_dimensions.png   cart (URDF) top + side view, person for scale
  docs/media/world_map.png         supermarket world (SDF) top view with sizes

Run from the repository root (needs xacro, i.e. a sourced ROS 2 shell):
  python3 docs/figures/make_figures.py
"""

import math
import os
import subprocess
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                    # noqa: E402
from matplotlib.patches import Circle, Rectangle, FancyBboxPatch   # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
PKG = os.path.join(ROOT, 'packages')
XACRO = os.path.join(PKG, 'smart_cart_description', 'urdf', 'smart_cart.urdf.xacro')
WORLD = os.path.join(PKG, 'smart_cart_gazebo', 'worlds', 'supermarket.sdf')
PERSON = os.path.join(PKG, 'smart_cart_gazebo', 'models', 'person_actor.sdf')
LAUNCH = os.path.join(PKG, 'smart_cart_behaviour', 'launch', 'start_all.launch.py')
OUT = os.path.join(ROOT, 'docs', 'media')

INK = '#1C2026'
MUTED = '#5A6270'
CART = '#E0662B'
SENS = '#1565C0'
PERS = '#2E7D32'
SHELF = '#D9A441'


def vec(s):
    return [float(v) for v in s.split()]


# ── Cart (URDF) ────────────────────────────────────────────────────────────
def load_cart(args=()):
    urdf = subprocess.run(['xacro', XACRO, *args], capture_output=True, text=True,
                          check=True).stdout
    r = ET.fromstring(urdf)
    joints = {j.find('child').get('link'): (j.find('parent').get('link'),
                                             vec(j.find('origin').get('xyz')))
              for j in r.findall('joint')}

    def pos(link):                       # position in base_link (no rotations used)
        x = y = z = 0.0
        while link in joints:
            link, (dx, dy, dz) = joints[link]
            x, y, z = x + dx, y + dy, z + dz
        return x, y, z

    links = {lk.get('name'): lk for lk in r.findall('link')}

    def geo(link, i=0):
        g = links[link].findall('visual')[i].find('geometry')[0]
        return g.tag, g.attrib

    base = vec(geo('base_link')[1]['size'])
    wheel = geo('front_left_wheel')[1]
    wr, ww = float(wheel['radius']), float(wheel['length'])
    lidar = geo('lidar_link', 1)[1]
    plugin = r.find('.//plugin[@name="gz::sim::systems::DiffDrive"]')
    return dict(
        base=base, wr=wr, ww=ww, pos=pos,
        ground=-(pos('front_left_wheel')[2] - wr),     # base_link height above floor
        lidar_r=float(lidar['radius']), lidar_h=float(lidar['length']),
        mass=float(links['base_link'].find('inertial/mass').get('value')),
        sep=float(plugin.findtext('wheel_separation')),
        drive=(plugin.findtext('left_joint'), plugin.findtext('right_joint')),
        lidar=[(s.findtext('.//samples'), s.findtext('.//range/max'))
               for s in r.iter('sensor') if s.get('name') == 'lidar'][0],
    )


def load_person():
    m = ET.parse(PERSON).getroot().find('model')
    top, rad = 0.0, 0.0
    for c in m.iter('visual'):
        p = vec(c.findtext('pose') or '0 0 0 0 0 0')
        g = c.find('geometry')[0]
        if g.tag == 'cylinder':
            top = max(top, p[2] + float(g.findtext('length')) / 2)
            if c.get('name') == 'torso':
                rad = float(g.findtext('radius'))
        elif g.tag == 'sphere':
            top = max(top, p[2] + float(g.findtext('radius')))
    return dict(height=top, torso_r=rad)


def dim(ax, p0, p1, text, off=(0, 0), color=MUTED, fs=8, rot=0):
    ax.annotate('', xy=p1, xytext=p0,
                arrowprops=dict(arrowstyle='<->', color=color, lw=0.8, shrinkA=0, shrinkB=0))
    mx, my = (p0[0] + p1[0]) / 2 + off[0], (p0[1] + p1[1]) / 2 + off[1]
    ax.text(mx, my, text, fontsize=fs, color=color, ha='center', va='center', rotation=rot,
            bbox=dict(fc='white', ec='none', pad=1))


ALT = '#7B3FBF'          # sensor_layout:=bumper
GOODS = '#D98C33'        # basket_load:=true


def cart_figure(c, person, bumper):
    """bumper: load_cart() of sensor_layout:=bumper, drawn dashed in purple."""
    L, Wd, Hb = c['base']
    g = c['ground']
    pos = c['pos']
    fig, (top, side) = plt.subplots(1, 2, figsize=(13, 6.2),
                                    gridspec_kw=dict(width_ratios=[1, 1.35]))

    # Top view (x right, y up)
    top.set_title('Top view (base_link frame)', fontsize=11, weight='bold', color=INK)
    top.add_patch(Rectangle((-L / 2, -Wd / 2), L, Wd, fc='#FBE3D6', ec=CART, lw=1.5))
    for w in ('front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel'):
        x, y, _ = pos(w)
        drive = w.replace('wheel', 'wheel_joint') in c['drive']
        top.add_patch(Rectangle((x - c['wr'], y - c['ww'] / 2), 2 * c['wr'], c['ww'],
                                fc=INK if drive else '#9AA0A8', ec=INK, lw=0.6))
    for a in ('fl', 'fr', 'rl', 'rr'):
        x, y, _ = pos(f'uwb_{a}_uwb_link')
        top.add_patch(Circle((x, y), 0.028, fc=SENS, ec='white', lw=0.8, zorder=5))
        top.text(x, y + (0.075 if y > 0 else -0.075), f'A{"fl fr rl rr".split().index(a)}'
                 f' ({x:+.2f}, {y:+.2f})', fontsize=7.5, color=SENS, ha='center',
                 va='center')
    lx, ly, _ = pos('lidar_link')
    top.add_patch(Circle((lx, ly), c['lidar_r'], fc='#333', ec='white', lw=0.8, zorder=5))
    top.text(lx, ly - 0.08, 'LiDAR', fontsize=7.5, ha='center', color=INK)
    for s in ('left_us_link', 'right_us_link'):
        x, y, _ = pos(s)
        top.add_patch(Rectangle((x - 0.009, y - 0.009), 0.018, 0.018, fc=SENS, zorder=5))
    top.text(pos('left_us_link')[0] - 0.02, 0.135, 'ultrasonic ×2', fontsize=7, color=SENS,
             ha='right', va='center')
    bpos = bumper['pos']
    blx, bly, _ = bpos('lidar_link')
    top.add_patch(Circle((blx, bly), c['lidar_r'], fc='none', ec=ALT, lw=1.4, ls='--', zorder=6))
    top.text(blx, bly - 0.065, 'LiDAR (bumper)', fontsize=7, color=ALT, ha='center',
             va='top')
    for s in ('rear_left_us_link', 'rear_right_us_link'):
        x, y, _ = bpos(s)
        top.add_patch(Rectangle((x - 0.009, y - 0.009), 0.018, 0.018, fc='none', ec=ALT,
                                lw=1.2, ls='--', zorder=6))
    top.text(bpos('rear_left_us_link')[0] + 0.03, 0, 'ultrasonic ×2\n(bumper layout)',
             fontsize=6.5, color=ALT, va='center', ha='left')
    top.annotate('', xy=(0.45, 0.45), xytext=(0.2, 0.45),
                 arrowprops=dict(arrowstyle='-|>', color=CART, lw=1.4))
    top.text(0.47, 0.45, 'front (+x)', fontsize=8, color=CART, va='center')
    fx = pos('front_left_wheel')[0]
    rx = pos('rear_left_wheel')[0]
    dim(top, (-L / 2, -0.42), (L / 2, -0.42), f'length {L:.2f} m')
    dim(top, (-L / 2 - 0.12, -Wd / 2), (-L / 2 - 0.12, Wd / 2), f'width {Wd:.2f} m', rot=90)
    dim(top, (rx, 0.37), (fx, 0.37), f'wheelbase {fx - rx:.2f} m')
    dim(top, (L / 2 + 0.2, -c['sep'] / 2), (L / 2 + 0.2, c['sep'] / 2),
        f'track {c["sep"]:.2f} m', rot=90)
    top.text(-L / 2, -0.55, 'dark = drive wheels (DiffDrive), grey = passive', fontsize=7.5,
             color=MUTED)
    top.text(-L / 2, -0.60, 'purple dashed = sensor_layout:=bumper (default: basket)',
             fontsize=7.5, color=ALT)
    top.set_xlim(-0.62, 0.72)
    top.set_ylim(-0.62, 0.52)

    # Side view (x right, z up, floor = 0), person behind for scale
    side.set_title('Side view (z from the floor) with the person for scale', fontsize=11,
                   weight='bold', color=INK)
    side.axhline(0, color=INK, lw=1)
    side.add_patch(Rectangle((-L / 2, g - Hb / 2), L, Hb, fc='#FBE3D6', ec=CART, lw=1.5))
    bx, _, bz = pos('basket_link')
    side.add_patch(Rectangle((bx - 0.275, g + bz - 0.2), 0.55, 0.4, fc='none', ec=CART,
                             lw=1, hatch='////', alpha=0.6))
    hx, _, hz = pos('handle_link')
    side.plot([hx, hx], [g + hz - 0.12, g + hz], color=INK, lw=3)
    side.add_patch(Circle((hx, g + hz), 0.02, fc=INK))
    for w in ('front_left_wheel', 'rear_left_wheel'):
        x, _, z = pos(w)
        side.add_patch(Circle((x, g + z), c['wr'], fc=INK, ec=INK))
    _, _, lz = pos('lidar_link')
    side.add_patch(Rectangle((lx - c['lidar_r'], g + lz - c['lidar_h'] / 2), 2 * c['lidar_r'],
                             c['lidar_h'], fc='#333'))
    ax_, _, az = pos('uwb_fl_uwb_link')
    for x in (ax_, -ax_):
        side.add_patch(Circle((x, g + az), 0.028, fc=SENS, zorder=5))
    usx, _, usz = pos('left_us_link')
    side.add_patch(Rectangle((usx - 0.009, g + usz - 0.007), 0.018, 0.014, fc=SENS))
    # Goods in the basket (basket_load:=true) and the plane of the basket LiDAR
    side.add_patch(Rectangle((bx - 0.225, g + Hb / 2), 0.45, 0.20, fc=GOODS, ec=GOODS,
                             alpha=0.35, lw=1))
    side.text(bx, g + Hb / 2 + 0.13, 'goods (basket_load)\nblock the LiDAR plane ····',
              fontsize=7, ha='center', va='center', color='#8A5010')
    side.plot([-L / 2 - 0.05, lx], [g + lz, g + lz], color=INK, lw=0.8, ls=':')
    blx_, _, blz = bumper['pos']('lidar_link')
    side.add_patch(Rectangle((blx_ - c['lidar_r'], g + blz - c['lidar_h'] / 2),
                             2 * c['lidar_r'], c['lidar_h'], fc='none', ec=ALT, lw=1.4, ls='--'))
    side.text(0.50, g + blz - 0.04, f'LiDAR (bumper) z = {g + blz:.2f} m', fontsize=7.5,
              color=ALT, va='center')
    rux, _, ruz = bumper['pos']('rear_left_us_link')
    side.add_patch(Rectangle((rux - 0.009, g + ruz - 0.007), 0.018, 0.014, fc='none', ec=ALT,
                             lw=1.2, ls='--'))
    top_z = g + hz + 0.012
    dim(side, (L / 2 + 0.08, 0), (L / 2 + 0.08, g + Hb / 2), f'{g + Hb / 2:.2f}', rot=90)
    dim(side, (-L / 2 - 0.08, 0), (-L / 2 - 0.08, top_z), f'overall height {top_z:.2f} m',
        rot=90)
    side.text(lx + 0.06, g + lz + 0.035, f'LiDAR z = {g + lz:.2f} m', fontsize=7.5, ha='left')
    side.text(ax_ + 0.05, g + az - 0.05, f'UWB anchors z = {g + az:.2f} m', fontsize=7.5,
              color=SENS)
    side.text(0.50, g + usz + 0.03, f'ultrasonic z = {g + usz:.2f} m', fontsize=7.5,
              color=SENS, va='center')
    side.text(pos('front_left_wheel')[0], 0.2 * c['wr'] - 0.06,
              f'wheel r = {c["wr"]:.3f} m', fontsize=7.5, ha='center')
    # person where the cart stops and waits (~1.3 m centre to centre, see README)
    px = 1.3
    h, tr = person['height'], person['torso_r']
    side.add_patch(FancyBboxPatch((px - tr, 0), 2 * tr, h - 0.22,
                                  boxstyle='round,pad=0,rounding_size=0.08',
                                  fc='#DDEFE0', ec=PERS, lw=1.2))
    side.add_patch(Circle((px, h - 0.11), 0.11, fc='#DDEFE0', ec=PERS, lw=1.2))
    dim(side, (px + tr + 0.1, 0), (px + tr + 0.1, h), f'person {h:.2f} m', rot=90)
    dim(side, (0, 1.05), (px, 1.05), '')
    side.text(px / 2, 1.1, 'UWB distance (cart centre -> tag): target 1.0 m,\n'
              'cart stops < 1.2 m and moves again > 1.6 m', fontsize=7.5, ha='center',
              va='bottom')
    side.plot([0, 0], [g + Hb / 2, 1.05], color=MUTED, lw=0.5, ls=':')
    side.plot([px, px], [h, 1.05], color=MUTED, lw=0.5, ls=':')
    side.text(px, -0.08, f'torso Ø {2 * tr:.2f} m', fontsize=7.5, ha='center', color=PERS)
    side.set_xlim(-0.65, px + 0.55)
    side.set_ylim(-0.15, h + 0.12)

    for ax in (top, side):
        ax.set_aspect('equal')
        ax.grid(True, color='#EEF0F3', lw=0.6)
        ax.tick_params(labelsize=7, colors=MUTED)
        ax.set_xlabel('x [m]', fontsize=8, color=MUTED)
    top.set_ylabel('y [m]', fontsize=8, color=MUTED)
    side.set_ylabel('z [m]', fontsize=8, color=MUTED)
    fig.suptitle(f'smart_cart.urdf.xacro — mass {c["mass"]:.0f} kg base, '
                 f'LiDAR {c["lidar"][0]} samples / 360° (basket) or '
                 f'{bumper["lidar"][0]} samples / 270° (bumper), '
                 f'range {float(c["lidar"][1]):.0f} m',
                 fontsize=10, color=MUTED, y=0.02)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'cart_dimensions.png'), dpi=170, facecolor='white')
    plt.close(fig)


# ── World (SDF) ────────────────────────────────────────────────────────────
def load_world():
    w = ET.parse(WORLD).getroot().find('world')
    boxes = []
    for m in w.findall('model'):
        size = m.find('.//collision/geometry/box/size')
        if size is None:
            continue
        x, y, z, _, _, yaw = vec(m.findtext('pose'))
        sx, sy, sz = vec(size.text)
        if abs(math.sin(yaw)) > 0.5:
            sx, sy = sy, sx
        boxes.append((m.get('name'), x, y, sx, sy, sz))
    return boxes


def spawns():
    """Spawn x, y of cart, person and random people parsed from the launch file."""
    src = open(LAUNCH).read()
    out = {}
    for name in ('smart_cart', 'person'):
        i = src.index(f"'-name', '{name}'")
        seg = src[i:i + 400]
        x = float(seg.split("'-x', '")[1].split("'")[0])
        y = float(seg.split("'-y', '")[1].split("'")[0])
        out[name] = (x, y)
    block = src.split('RANDOM_PEOPLE = [')[1].split(']')[0]
    for line in block.strip().splitlines():
        parts = [p.strip(" '(),") for p in line.split('#')[0].split(',')]
        if len(parts) >= 3 and parts[0]:
            out[parts[0]] = (float(parts[1]), float(parts[2]))
    return out


def world_figure(boxes, sp):
    fig, ax = plt.subplots(figsize=(13, 7.2))
    kinds = {'wall': ('#5A6270', 'walls'), 'shelf': (SHELF, 'shelves'),
             'perim': (SHELF, None), 'checkout': ('#8E7CC3', 'checkout'),
             'produce': ('#7FB77E', 'produce tables'), 'cooler': ('#9FC5E8', 'coolers'),
             'obstacle': ('#CC4125', 'obstacle box')}
    used = set()
    for name, x, y, sx, sy, sz in boxes:
        key = next((k for k in kinds if k in name), 'wall')
        col, lab = kinds[key]
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, fc=col, ec=INK, lw=0.5,
                               alpha=0.9, label=lab if lab and lab not in used else None))
        used.add(lab)
        if key in ('shelf', 'perim', 'checkout', 'produce', 'cooler', 'obstacle'):
            ty = y - sy / 2 - 0.1 if key == 'obstacle' else y
            ax.text(x, ty, f'{name}\n{sx:g}×{sy:g}×{sz:g} m', fontsize=6.3, ha='center',
                    va='top' if key == 'obstacle' else 'center', color=INK)
    b = {n: (x, y, sx, sy) for n, x, y, sx, sy, _ in boxes}
    xmin = b['front_wall_left'][0]
    xmax = b['back_wall'][0]
    ymin, ymax = b['right_wall'][1], b['left_wall'][1]
    dim(ax, (xmin, ymin - 0.7), (xmax, ymin - 0.7), f'{xmax - xmin:.1f} m (x {xmin:g} → {xmax:g})',
        fs=9, color=INK)
    dim(ax, (xmax + 0.6, ymin), (xmax + 0.6, ymax), f'{ymax - ymin:.1f} m', fs=9, rot=90,
        color=INK)
    gap_lo = b['front_wall_right'][1] + b['front_wall_right'][3] / 2
    gap_hi = b['front_wall_left'][1] - b['front_wall_left'][3] / 2
    dim(ax, (xmin + 0.4, gap_lo), (xmin + 0.4, gap_hi), f'entrance {gap_hi - gap_lo:.1f} m',
        rot=90, fs=7.5)
    sa_l, sa_r = b['shelf_A_left'], b['shelf_A_right']
    main = (sa_l[1] - sa_l[3] / 2) - (sa_r[1] + sa_r[3] / 2)
    dim(ax, (5.0, sa_r[1] + sa_r[3] / 2), (5.0, sa_l[1] - sa_l[3] / 2),
        f'main aisle {main:.2f} m', rot=90, fs=7.5, off=(0.25, 0))
    pl = b['perim_shelf_left']
    side = (pl[1] - pl[3] / 2) - (sa_l[1] + sa_l[3] / 2)
    dim(ax, (2.2, sa_l[1] + sa_l[3] / 2), (2.2, pl[1] - pl[3] / 2), f'{side:.2f} m', rot=90,
        fs=7.5, off=(0.22, 0))
    sb_l = b['shelf_B_left']
    cross = (sb_l[0] - sb_l[2] / 2) - (sa_l[0] + sa_l[2] / 2)
    dim(ax, (sa_l[0] + sa_l[2] / 2, 0.6), (sb_l[0] - sb_l[2] / 2, 0.6), f'{cross:.1f} m',
        fs=7.5, off=(0, 0.25))

    for name, (x, y) in sp.items():
        if name == 'smart_cart':
            ax.add_patch(Rectangle((x - 0.35, y - 0.25), 0.7, 0.5, fc=CART, ec=INK, lw=0.8,
                                   zorder=5))
            ax.text(x, y - 0.5, f'cart spawn\n({x:g}, {y:g})', fontsize=7, ha='center',
                    va='top', color=CART, weight='bold')
        else:
            col = PERS if name == 'person' else '#E69138'
            ax.add_patch(Circle((x, y), 0.25, fc=col, ec=INK, lw=0.8, zorder=5))
            if y < 3:
                ax.text(x, y + 0.4, f'{name}\n({x:g}, {y:g})', fontsize=7, ha='center',
                        va='bottom', color=col, weight='bold')
            else:                           # near the top shelves: label on the right
                ax.text(x + 0.4, y - 0.1, f'{name} ({x:g}, {y:g})', fontsize=7, ha='left',
                        va='center', color=col, weight='bold')
    ax.annotate('', xy=(-7.0, -5.9), xytext=(-8.4, -5.9),
                arrowprops=dict(arrowstyle='-|>', color=MUTED))
    ax.text(-6.9, -5.9, '+x', fontsize=8, color=MUTED, va='center')
    ax.set_xlim(xmin - 1.8, xmax + 1.3)
    ax.set_ylim(ymin - 1.4, ymax + 0.5)
    ax.set_aspect('equal')
    ax.grid(True, color='#EEF0F3', lw=0.6)
    ax.set_xlabel('x [m] (world)', fontsize=8, color=MUTED)
    ax.set_ylabel('y [m] (world)', fontsize=8, color=MUTED)
    ax.tick_params(labelsize=7, colors=MUTED)
    ax.legend(loc='upper left', bbox_to_anchor=(1.0, 1.0), fontsize=7.5, frameon=False)
    ax.set_title('supermarket.sdf — top view (sizes from the collision boxes)', fontsize=11,
                 weight='bold', color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'world_map.png'), dpi=170, facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    cart_figure(load_cart(), load_person(), load_cart(['sensor_layout:=bumper']))
    world_figure(load_world(), spawns())
    print('wrote docs/media/cart_dimensions.png, docs/media/world_map.png')
