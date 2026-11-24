#!/usr/bin/env python3
"""
P steering gain of the breadcrumb follower against the LQR gain.

    python3 docs/figures/make_lqr_figure.py      ->  docs/media/lqr_vs_p.png

For small errors, steering at the carrot L = 0.8 m ahead with
w = kp_heading * alpha is the state feedback w = -K [e_lat, e_head] with
K_P = [kp/L, kp]. The LQR gain comes from the discrete Riccati equation of
e_lat' = v e_head, e_head' = w (dt = 0.05 s) with Q = diag(4, 1), R = 1.
"""

import os

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

from smart_cart_behaviour.lqr_steering import lqr_gain  # noqa: E402

KP, L, DT = 1.5, 0.8, 0.05
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'media', 'lqr_vs_p.png')

v = np.linspace(0.1, 0.8, 50)
k = np.array([lqr_gain(x, DT, 4.0, 1.0, 1.0)[0] for x in v])
zeta_p = KP / (2 * np.sqrt(KP / L * v))
zeta_l = k[:, 1] / (2 * np.sqrt(k[:, 0] * v))

fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.8))
a1.plot(v, k[:, 0], color='#1e6fd9', lw=2, label='LQR  K_lat')
a1.plot(v, k[:, 1], color='#1e6fd9', lw=2, ls='--', label='LQR  K_head')
a1.axhline(KP / L, color='#e0561b', lw=2, label=f'P  K_lat = kp/L = {KP / L:.2f}')
a1.axhline(KP, color='#e0561b', lw=2, ls='--', label=f'P  K_head = kp = {KP:.2f}')
a1.set_xlabel('speed v [m/s]')
a1.set_ylabel('gain')
a1.set_title('gain: ω = −K_lat·e_lat − K_head·e_head', fontsize=10)
a1.set_ylim(0, 2.4)
a1.grid(alpha=0.3)
a1.legend(fontsize=8, loc='lower right')
a2.plot(v, zeta_l, color='#1e6fd9', lw=2, label='LQR (Q = diag(4, 1), R = 1)')
a2.plot(v, zeta_p, color='#e0561b', lw=2, label='P (carrot 0.8 m, kp = 1.5)')
a2.axhline(0.707, color='#888888', lw=1, ls=':')
a2.annotate('ζ = 0.707', (0.12, 0.72), fontsize=8, color='#666666')
a2.set_xlabel('speed v [m/s]')
a2.set_ylabel('damping ratio ζ')
a2.set_title('closed loop  s² + K_head·s + K_lat·v = 0', fontsize=10)
a2.grid(alpha=0.3)
a2.legend(fontsize=8)
fig.tight_layout()
fig.savefig(OUT, dpi=130)
print('wrote', os.path.normpath(OUT))
