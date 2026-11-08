#!/usr/bin/env python3
"""
Design -> model -> estimation -> control flow with the equations used in
each step. Values match the code (URDF, uwb_simulator_node, uwb_filter_node,
follow_me_node, obstacle_stop_node).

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
    ('3  ESTIMATION', 'where is the person', '#00a383', 'follow_me_node, uwb_filter_node',
     [r'$2(\mathbf{a}_i - \mathbf{a}_0)^{T}\mathbf{p} = d_0^2 - d_i^2 + \Vert\mathbf{a}_i\Vert^2'
      r' - \Vert\mathbf{a}_0\Vert^2 \ \ (i = 1, \ldots, 3) \quad\Rightarrow\quad'
      r' \mathbf{z} = (A^{T}A)^{-1}A^{T}\mathbf{b}$',
      r'$P^{-} = P + Q \qquad K = P^{-}(P^{-} + R)^{-1} \qquad'
      r' \hat{\mathbf{p}} \leftarrow \hat{\mathbf{p}} + K(\mathbf{z} - \hat{\mathbf{p}}) \qquad'
      r' P \leftarrow (I - K)P^{-}$',
      r'random walk,  $Q = 0.05I,\ R = 0.3I$   $\Rightarrow$   '
      r'$d = \Vert\hat{\mathbf{p}}\Vert, \quad \theta = \mathrm{atan2}(\hat{p}_y,\ \hat{p}_x)$']),
    ('4  FOLLOW', 'P-control', '#e17055', 'follow_me_node (20 Hz)',
     [r'$v = \min(0.8,\ 0.6\,(d - 1.0)) \cdot \max(0,\ \cos\theta)$'
      r'$\qquad$ ($v = 0$ if $d - 1.0 < 0.15$)',
      r'$\omega = \mathrm{clamp}(0.6\,\theta,\ \pm 1.2)$'
      r'$\qquad$ ($\omega = 0$ if $|\theta| < 0.25$ rad)',
      r'hold: stop when $d < 1.2$ m, start again when $d > 1.6$ m']),
    ('5  AVOID', 'LiDAR reactive', '#d63031', 'follow_me_node',
     [r'$r_f$ = closest range in front $\pm 40°$,   $s = \pm 1$ towards the freer side (40–80°)',
      r'$0.6 \leq r_f < 1.0$:   $\lambda = 1 - (r_f - 0.6)/0.4 \qquad v^{\prime} = (1-\lambda)\,v'
      r' \qquad \omega^{\prime} = (1-\lambda)\,\omega + 1.8\,\lambda\,s$',
      r'$r_f < 0.6$:   $v^{\prime} = 0,\ \omega^{\prime} = 1.2\,s$  until $r_f \geq 1.0$']),
    ('6  SAFETY', 'speed limit', '#2d3436', 'obstacle_stop_node',
     [r'$r_{min} = \min(\mathrm{LiDAR}\ \pm 45°,\ \mathrm{US}_L,\ \mathrm{US}_R)$'
      r'$\qquad v_{out} = k\,v^{\prime}, \quad \omega_{out} = k\,\omega^{\prime}$',
      r'$k = 0.5\ (r < 0.8),\quad 0.8\ (r < 1.5),\quad 1$;'
      r'   $r < 0.4$: $v_{out} = 0$, $\omega_{out} = \omega^{\prime}$ (can still turn away)',
      r'LiDAR silent > 0.5 s $\Rightarrow$ $k = 0$;   only in FOLLOW mode, UWB lost > 5 s $\Rightarrow$ IDLE']),
]

ARROWS = ['URDF / SDF', r'/uwb/distances  $d_0, \ldots, d_3$', r'$(d,\ \theta)$',
          r'$(v,\ \omega)$', r'/cmd_vel_raw  $(v^{\prime},\ \omega^{\prime})$']

W, BOX_H, GAP, X0 = 13.5, 1.55, 0.55, 0.9


def main():
    n = len(STAGES)
    H = n * BOX_H + (n - 1) * GAP + 1.4
    fig, ax = plt.subplots(figsize=(W * 0.92, H * 0.92))
    ax.set_xlim(0, W + 1.4)
    ax.set_ylim(0, H)
    ax.axis('off')
    ax.text(X0, H - 0.35, 'Smart Cart follow-me — design → model → control',
            fontsize=15, weight='bold', color=INK, va='center')

    tops = []
    for k, (title, sub, col, src, lines) in enumerate(STAGES):
        top = H - 0.85 - k * (BOX_H + GAP)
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
            ax.text(X0 + 2.95, top - 0.33 - j * 0.43, line, fontsize=9.6, color=INK,
                    va='center')

    for k, label in enumerate(ARROWS):
        y0 = tops[k] - BOX_H
        y1 = tops[k + 1]
        ax.add_patch(FancyArrowPatch((X0 + 1.1, y0), (X0 + 1.1, y1), arrowstyle='-|>',
                                     mutation_scale=14, color=MUTED, lw=1.4))
        ax.text(X0 + 1.3, (y0 + y1) / 2, label, fontsize=8.5, color=MUTED, va='center')

    # Closed loop: /cmd_vel drives the plant again
    yb = tops[-1] - BOX_H / 2
    ym = tops[1] - BOX_H / 2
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
