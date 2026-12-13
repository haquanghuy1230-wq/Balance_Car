# Like-for-like jitter comparison: runs 40/41 only have 50 ms rows (last 1.5 s) and 500 ms windows,
# so compute the same 50 ms-subsampled pitch sd and window duty range for the .hex holds.
import numpy as np, re, os
from run_review import load_hex, txt_metrics, D, P
for n, (a, b) in {'40': (-1400, -450), '41': (-1400, -550)}.items():   # bounded pre-lay-down spans used in run_data_reanalysis.md
    rows = [l for l in open(os.path.join(D, f'run{n}.txt')) if l.startswith('t=')]
    pr = np.array([float(re.search(r'pitch=\s*([-\d.]+)', l).group(1)) for l in rows if a <= int(re.search(r't=\s*([+-]\d+)', l).group(1)) <= b])
    W = re.compile(r'^\s*([+-]\d+)\.\.\s*([+-]\d+)\s+([\d.]+)\s+([+-]\d+)\.\.\s*([+-]\d+)')
    win = [W.match(l).groups() for l in open(os.path.join(D, f'run{n}.txt')) if W.match(l)]
    dr = [int(g[4]) - int(g[3]) for g in win[5:-1]] if n == '40' else [int(g[4]) - int(g[3]) for g in win[:-1]]
    print(f"run{n}: 50ms rows {a}..{b}: n={len(pr)}, pitch sd {pr.std():.2f}, pp {np.ptp(pr):.2f}, mean {pr.mean():.2f}; hold-window duty range median {np.median(dr):.0f}")
for n, t0 in {'42a': 6.51, '46': 1.6, '49': 3.29, '50': 4.46, '51': 4.88}.items():
    g = load_hex(n); k = int(t0/0.005)
    p = g['p'][k:]; p50 = p[::10]
    d = g['d'][k:]; dr = [np.ptp(d[i:i+100]) for i in range(0, len(d) - 99, 100)]
    print(f"run{n}: settled from {t0}s: full-rate pitch sd {p.std():.2f}; 50ms-subsampled sd {p50.std():.2f}, pp {np.ptp(p50):.2f}; 500 ms window duty range median {np.median(dr):.0f}")
