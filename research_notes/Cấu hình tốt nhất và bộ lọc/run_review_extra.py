# Extra checks: balance point per run (mean pitch in 0.5 s windows with |speed| < 40 counts/s), mean duty there,
# and share of pitch/duty spectrum in the 6-10 Hz band (the "8 Hz chatter") vs the 2.5-4 Hz band (the ~0.32 s jitter).
import numpy as np
from run_review import load_hex, P
for n in ['42a', '43', '44', '45', '46', '47', '48', '49', '50', '51', '52']:
    g = load_hex(n); end = np.where(g['st'] == 1)[0][-1] + 1
    p, d, so = g['p'][:end], g['d'][:end], g['so'][:end]; v = (g['dl'][:end] + g['dr'][:end]) / 2 * 200
    sp = P[n][2]; bp, du, tgt = [], [], []
    for i in range(200, end - 99, 100):   # skip first 1 s (arming transient)
        if abs(v[i:i+100].mean()) < 40:
            bp.append(p[i:i+100].mean()); du.append(d[i:i+100].mean()); tgt.append(sp + so[i:i+100].mean())
    def band(x, lo, hi):
        x = x[200:] - x[200:].mean(); f = np.fft.rfftfreq(len(x), .005); a = np.abs(np.fft.rfft(x * np.hanning(len(x))))**2
        return a[(f >= lo) & (f < hi)].sum() / a[(f >= 1) & (f < 25)].sum()
    print(f"run{n}: still windows {len(bp)}/{(end-200)//100}; mean pitch there {np.mean(bp) if bp else float('nan'):+.2f} "
          f"(target sp+sp_off {np.mean(tgt) if tgt else float('nan'):+.2f}), mean duty {np.mean(du) if du else float('nan'):+.0f}; "
          f"pitch power 6-10 Hz {band(p,6,10):.2f}, 2.5-4 Hz {band(p,2.5,4):.2f}; duty power 6-10 Hz {band(d,6,10):.2f}, 2.5-4 Hz {band(d,2.5,4):.2f}; "
          f"mean v over log {v.mean():+.0f} cnt/s")
