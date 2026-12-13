# Multi-seed comparison (pitch sd is less noisy than p-p). argv[1] = plant key. Mean over seeds 1-4, metrics 6-14 s.
import sys
import numpy as np
from nlsim_v2 import run, DT
from exp_v2 import PL, CUR
C = {"baseline step db100": {}, "tanh w100": dict(db_mode=2, db_ramp=100), "tanh w150": dict(db_mode=2, db_ramp=150),
     "ramp w200": dict(db_mode=1, db_ramp=200), "step db80": dict(deadband=80), "rate raw (alpha 1)": dict(rate_alpha=1.0),
     "speed_alpha .1": dict(speed_alpha=0.1), "play 4c": dict(play_cnt=4), "tanh w100 + a.1": dict(db_mode=2, db_ramp=100, speed_alpha=0.1),
     "kd 18 (ref)": dict(kd=18), "F1 5.69 + kd 13.7 (=base?)": dict(rate2sp=5.69, kd=13.7)}
k = sys.argv[1]; k0 = int(6 / DT)
R = []
for seed in (1, 2, 3, 4):
    log, alive = run([{**PL[k], **CUR, **v, 'seed': seed} for v in C.values()], T=14)
    P = log['pitch'][k0:]; D = log['duty'][k0:]
    flips = (D[1:] * D[:-1] < 0).sum(0) / (P.shape[0] * DT)
    R.append(np.vstack([P.std(0), np.abs(D).mean(0), flips, alive]))
R = np.array(R); m = R.mean(0); s = R.std(0)
print(f"=== plant {k}: mean (sd) over 4 seeds, current gains")
print(f"{'case':30s} pitch_sd(deg)    |duty| mean   sign flips/s  alive")
b = m[0, 0]
for i, n in enumerate(C):
    print(f"{n:30s} {m[0,i]:.3f} ({s[0,i]:.3f}) {100*(m[0,i]/b-1):+5.0f}%   {m[1,i]:5.0f}      {m[2,i]:5.1f}       {m[3,i]:.2f}")
