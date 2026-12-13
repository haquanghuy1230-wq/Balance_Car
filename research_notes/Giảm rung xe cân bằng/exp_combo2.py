# Combinations of the robust levers (rate filter off, speed_alpha 0.1). argv[1] = plant key. 4 seeds, pitch sd 6-14 s.
import sys
import numpy as np
from nlsim_v2 import run, DT
from exp_v2 import PL, CUR
C = {"baseline": {}, "rate raw": dict(rate_alpha=1.0), "rate 40 Hz (a.56)": dict(rate_alpha=0.56), "speed_alpha .1": dict(speed_alpha=0.1),
     "rate raw + a.1": dict(rate_alpha=1.0, speed_alpha=0.1), "rate 40 Hz + a.1": dict(rate_alpha=0.56, speed_alpha=0.1),
     "rate raw + a.1 + tanh w100": dict(rate_alpha=1.0, speed_alpha=0.1, db_mode=2, db_ramp=100),
     "a.1 + db80": dict(speed_alpha=0.1, deadband=80)}
k = sys.argv[1]; k0 = int(6 / DT); R = []
for seed in (1, 2, 3, 4):
    log, alive = run([{**PL[k], **CUR, **v, 'seed': seed} for v in C.values()], T=14)
    P = log['pitch'][k0:]; D = log['duty'][k0:]
    R.append(np.vstack([P.std(0), np.abs(D).mean(0), (D[1:] * D[:-1] < 0).sum(0) / (P.shape[0] * DT), alive]))
m = np.array(R).mean(0); b = m[0, 0]
print(f"=== plant {k}")
for i, n in enumerate(C):
    print(f"{n:30s} sd {m[0,i]:.3f} {100*(m[0,i]/b-1):+5.0f}%  |duty| {m[1,i]:4.0f}  flips/s {m[2,i]:4.1f}  alive {m[3,i]:.2f}")
