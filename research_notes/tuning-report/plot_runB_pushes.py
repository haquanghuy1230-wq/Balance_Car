# Run B: pitch, duty, speed, travel around push 1 and push 2 (same scales), plus run A2's single push.
# usage: python plot_runB_pushes.py  -> plot_runB_pushes.png, table on stdout
import numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import log16 as L

def get(name):
    b, p, k = L.load_saved(name + '.hex'); return L.decode(b, p, k), p

B, p = get('runB'); A, _ = get('runA2')
W = [('B push 1', B, -3.45), ('B push 2', B, -0.35), ('A2 single push', A, -4.75)]
for lab, g, t0 in W:
    t = g['t']; pre = (t >= t0 - 0.3) & (t < t0); post = (t >= t0) & (t < t0 + 0.5)
    print(f"{lab:15s} before: pitch {g['pitch'][pre].mean():5.2f} travel {g['travel'][pre].mean():5.0f} "
          f"speed {g['speed'][pre].min():5.0f}..{g['speed'][pre].max():5.0f} sp_off {g['sp_off'][pre].mean():4.2f} | "
          f"after: |rate| max {np.abs(g['rate'][post]).max():5.0f} deg/s, pitch {g['pitch'][post].min():6.2f}..{g['pitch'][post].max():5.2f}, "
          f"duty at limit {(np.abs(g['duty'][post]) >= p['duty_limit']).sum() * L.DT:.3f} s, |speed| max {np.abs(g['speed'][post]).max():4.0f}")

f, ax = plt.subplots(4, 3, figsize=(15, 11), sharex=True, sharey='row')
for c, (lab, g, t0) in enumerate(W):
    m = (g['t'] >= t0 - 0.5) & (g['t'] < t0 + 1.2); t = g['t'][m] - t0
    ax[0, c].plot(t, g['pitch'][m], label='pitch'); ax[0, c].plot(t, g['acc'][m], lw=0.5, alpha=0.6, label='acc_pitch')
    ax[0, c].plot(t, p['setpoint_deg'] + g['sp_off'][m], label='setpoint + sp_off')
    ax[1, c].plot(t, g['duty'][m], 'k', label='duty'); ax[1, c].plot(t, (g['P'] + g['D'] + g['FF'])[m], lw=0.7, label='P+D+FF (unclamped)')
    for s in (1, -1): ax[1, c].axhline(s * p['duty_limit'], color='r', ls=':')
    ax[2, c].plot(t, g['speed'][m], label='speed')
    ax[3, c].plot(t, g['travel'][m], label='travel')
    ax[0, c].set_title(f'{lab} (t0 = {t0} s before trip)')
    ax[3, c].set_xlabel('t - t0 (s)')
for r, y in enumerate(['deg', 'duty', 'counts/s', 'counts']):
    ax[r, 0].set_ylabel(y)
ax[0, 0].set_ylim(-30, 10); ax[1, 0].set_ylim(-4000, 3000)
for a in ax.flat: a.grid(alpha=0.3); a.legend(fontsize=7, loc='lower left')
f.tight_layout(); f.savefig('plot_runB_pushes.png', dpi=100)
