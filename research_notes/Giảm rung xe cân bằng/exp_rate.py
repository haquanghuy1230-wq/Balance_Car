# Continuity check of the D-path filter: RATE_ALPHA sweep (plant from argv[1]), 4 seeds, pitch sd 6-14 s.
import sys
import numpy as np
from nlsim_v2 import run, DT
from exp_v2 import PL, CUR
A = [0.32, 0.44, 0.56, 0.7, 0.8, 0.9, 0.95, 1.0]
k = sys.argv[1]; k0 = int(6 / DT); R = []
for seed in (1, 2, 3, 4):
    log, _ = run([{**PL[k], **CUR, 'rate_alpha': a, 'seed': seed} for a in A], T=14)
    P = log['pitch'][k0:]; D = log['duty'][k0:]
    R.append(np.vstack([P.std(0), (D[1:] * D[:-1] < 0).sum(0) / (P.shape[0] * DT)]))
m = np.array(R).mean(0)
print(f"=== plant {k}: RATE_ALPHA sweep")
for i, a in enumerate(A):
    fc = a / (1 - a) / (2 * np.pi * DT) if a < 1 else float('inf')
    print(f"alpha {a:.2f} (fc {fc:6.1f} Hz)  sd {m[0,i]:.3f}  flips/s {m[1,i]:.1f}")
