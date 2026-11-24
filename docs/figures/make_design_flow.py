#!/usr/bin/env python3
"""
Design -> model -> estimation -> control flow with the equations used in
each step. Values match the code (URDF, uwb_simulator_node, person_filter,
follow_me_breadcrumb_node, obstacle_stop_node).

    python3 docs/figures/make_design_flow.py   -> docs/media/design_flow.png
"""

import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'media', 'design_flow.png')

INK = '#1f2933'
MUTED = '#52606d'

# (title, subtitle, colour, source, [lines]) — lines starting with '$' are maths
STAGES = [
    ('1  DESIGN', 'physical parameters', '#6c5ce7', 'smart_cart.urdf.xacro, person_actor.sdf',
     [r'Cart  $0.70 \times 0.50 \times 0.35$ m,  $m = 15$ kg,  wheel radius $r = 0.075$ m,  track $b = 0.54$ m',
      r'UWB anchors  $\mathbf{a}_i = (\pm 0.32,\ \pm 0.23)$ m,   LiDAR 360°/12 m at $x = 0.25$ m,   ultrasonic L/R',
      r'Person  cylinder $r = 0.22$ m, $h = 1.56$ m,   room $21 \times 10$ m']),
    ('2  MODEL', 'plant + sensor', '#0984e3', 'Gazebo DiffDrive, uwb_simulator_node',
     [r'$\dot{x} = v\cos\psi \qquad \dot{y} = v\sin\psi \qquad \dot{\psi} = \omega'
      r' \qquad\quad \omega_{R,L} = (v \pm \omega b/2)\,/\,r$',
      r'$\mathbf{p} = R(-\psi)\,(\mathbf{p}_{person} - \mathbf{p}_{cart})$'
      r'$\qquad$ person in the cart frame',
      r'$d_i = \Vert\mathbf{p} - \mathbf{a}_i\Vert + 0.02 + n_i, \quad n_i \sim \mathcal{N}(0,\ 0.08^2),'
      r' \quad i = 0, \ldots, 3$']),
    ('3  ESTIMATION', 'where is the person', '#00a383', 'follow_me_breadcrumb_node, person_filter',
     [r'$2(\mathbf{a}_i - \mathbf{a}_0)^{T}\mathbf{p} = d_0^2 - d_i^2 + \Vert\mathbf{a}_i\Vert^2'
      r' - \Vert\mathbf{a}_0\Vert^2 \ \ (i = 1, \ldots, 3) \quad\Rightarrow\quad'
      r' \mathbf{z} = (A^{T}A)^{-1}A^{T}\mathbf{b}$',
      r'$\mathbf{z}_{odom} = \mathbf{c} + R(\psi)\,\mathbf{z} \qquad P^{-} = P + Q \qquad'
      r' K = P^{-}(P^{-} + R)^{-1} \qquad \hat{\mathbf{p}} \leftarrow \hat{\mathbf{p}}'
      r' + K(\mathbf{z}_{odom} - \hat{\mathbf{p}})$',
      r'random walk in odom (the person barely moves between cycles),  $Q = 0.005I,\ R = 0.3I$']),
    ('4  FOLLOW', 'breadcrumb trail', '#e17055', 'follow_me_breadcrumb_node',
     [r'crumb $\hat{\mathbf{p}}$ when 0.4 m from the last 5;   drop crumbs the cart passed;'
      r'   path $=$ cart $\rightarrow$ crumbs $\rightarrow \hat{\mathbf{p}}$,  length $L$',
      r'carrot $\mathbf{t}$ 0.8 m along the path,  $\alpha = \mathrm{atan2}(t_y, t_x)$:'
      r'$\quad v = \min(0.8,\ 0.6\,(L - 1.0))\max(0, \cos\alpha), \quad \omega = 1.5\,\alpha$',
      r'$v \leq 0.8/\kappa,\ \kappa = 2|p_y|/d^2$ (0.8 and 1.6 m ahead)$\qquad'
      r' v \leq \sqrt{2 \cdot 0.5\,(d - 1.1)}$  ($d = \Vert\hat{\mathbf{p}}\Vert$)',
      r'hold: stop when $d < 1.2$ m, start again when $d > 1.6$ m',
      r'$\omega = 1.5\,\alpha \approx -K_P\,[e_{lateral},\ e_{heading}]^T,\ K_P = [1.88,\ 1.50]$'
      r'$\ \approx\ K_{LQR}(0.6\ \mathrm{m/s}) = [1.91,\ 1.82]$  ($Q = \mathrm{diag}(4, 1),\ R = 1$)']),
    ('5  AVOID', 'LiDAR reactive', '#d63031', 'follow_me_breadcrumb_node',
     [r'ignore hits on the cart and within 0.45 m of the person;   $r_{front}$ = closest in the'
      r' corridor $|y| < 0.35$ m ahead',
      r'caution $v \leq 0.3$: corridor hit, person-sized ($< 0.7$ m) or moving object'
      r' up to 1.5 m ahead, $|y| < 0.8$ m',
      r'$0.6 \leq r_{front} < 1.0$:  $\lambda = 1 - (r_{front} - 0.6)/0.4,\ v^{\prime} = (1-\lambda)v,\ '
      r'\omega^{\prime} = (1-\lambda)\omega + 1.8\lambda s$  ($s$ = trail side)',
      r'$r_{front} < 0.6$:  wait 2 s, then $v^{\prime} = 0,\ \omega^{\prime} = 1.2\,s$ until $r_{front} \geq 1.0$;'
      r'   side gap $< 0.12$ m $\Rightarrow$ steer away']),
    ('6  SAFETY', 'speed limit', '#2d3436', 'obstacle_stop_node',
     [r'$r = \min(\mathrm{LiDAR}\ \pm 45°,\ \mathrm{ultrasonic}_{left},\ \mathrm{ultrasonic}_{right})$'
      r'$\qquad v_{out} = k\,v^{\prime}, \quad \omega_{out} = k\,\omega^{\prime}$',
      r'$k = 0.5\ (r < 0.8),\quad 0.8\ (r < 1.5),\quad 1$;'
      r'   $r < 0.4$: $v_{out} = 0$, $\omega_{out} = \omega^{\prime}$ (can still turn away)',
      r'LiDAR silent > 0.5 s $\Rightarrow$ hold still (no turning);   UWB lost > 5 s $\Rightarrow$ IDLE;'
      r'   no mode > 1.5 s $\Rightarrow$ follower stops']),
]

ARROWS = ['URDF / SDF', r'/uwb/distances  $d_0, \ldots, d_3$', r'$\hat{\mathbf{p}}$ in odom',
          r'$(v,\ \omega)$', r'/cmd_vel_raw  $(v^{\prime},\ \omega^{\prime})$']

W, GAP, X0, LINE_H = 15.2, 0.55, 0.9, 0.43


def box_h(lines):
    return max(1.55, 0.3 + LINE_H * len(lines))


def main():
    n = len(STAGES)
    heights = [box_h(st[4]) for st in STAGES]
    H = sum(heights) + (n - 1) * GAP + 1.4
    fig, ax = plt.subplots(figsize=(W * 0.92, H * 0.92))
    ax.set_xlim(0, W + 1.4)
    ax.set_ylim(0, H)
    ax.axis('off')
    ax.text(X0, H - 0.35, 'Smart Cart follow-me — design → model → control',
            fontsize=15, weight='bold', color=INK, va='center')

    tops = []
    top = H - 0.85
    for k, (title, sub, col, src, lines) in enumerate(STAGES):
        BOX_H = heights[k]
        if k:
            top -= heights[k - 1] + GAP
        tops.append(top)
        ax.add_patch(FancyBboxPatch((X0, top - BOX_H), W - X0, BOX_H,
                                    boxstyle='round,pad=0,rounding_size=0.12',
                                    fc='white', ec=col, lw=1.6))
        ax.add_patch(FancyBboxPatch((X0, top - BOX_H), 2.75, BOX_H,
                                    boxstyle='round,pad=0,rounding_size=0.12',
                                    fc=col, ec=col, lw=1.6))
        ax.text(X0 + 0.15, top - 0.42, title, fontsize=12, weight='bold', color='white')
        ax.text(X0 + 0.15, top - 0.78, sub, fontsize=9, color='white')
        ax.text(X0 + 0.15, top - BOX_H + 0.12, src.replace(', ', '\n'), fontsize=6.8,
                color='white', style='italic', va='bottom', linespacing=1.3)
        for j, line in enumerate(lines):
            ax.text(X0 + 2.95, top - 0.33 - j * LINE_H, line, fontsize=9.6, color=INK,
                    va='center')

    for k, label in enumerate(ARROWS):
        y0 = tops[k] - heights[k]
        y1 = tops[k + 1]
        ax.add_patch(FancyArrowPatch((X0 + 1.1, y0), (X0 + 1.1, y1), arrowstyle='-|>',
                                     mutation_scale=14, color=MUTED, lw=1.4))
        ax.text(X0 + 1.3, (y0 + y1) / 2, label, fontsize=8.5, color=MUTED, va='center')

    # Closed loop: /cmd_vel drives the plant again
    yb = tops[-1] - heights[-1] / 2
    ym = tops[1] - heights[1] / 2
    xr = W + 0.55
    ax.add_patch(FancyArrowPatch((W, yb), (xr, yb), arrowstyle='-', color=MUTED, lw=1.4))
    ax.add_patch(FancyArrowPatch((xr, yb), (xr, ym), arrowstyle='-', color=MUTED, lw=1.4))
    ax.add_patch(FancyArrowPatch((xr, ym), (W, ym), arrowstyle='-|>', mutation_scale=14,
                                 color=MUTED, lw=1.4))
    ax.text(xr + 0.12, (yb + ym) / 2, '/cmd_vel  →  wheels  →  new pose  (loop 20 Hz)',
            rotation=90, fontsize=8.5, color=MUTED, ha='left', va='center')

    fig.savefig(OUT, dpi=150, bbox_inches='tight', facecolor='white')
    print('wrote', os.path.abspath(OUT))


if __name__ == '__main__':
    main()
