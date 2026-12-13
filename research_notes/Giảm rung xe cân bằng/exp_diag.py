# Which imperfection drives the jitter? Remove one at a time at the current gains (plant N, 4 seeds, pitch sd 6-14 s).
import numpy as np
from nlsim_v2 import run, DT
from exp_v2 import PL, CUR
C = {"baseline (plant N)": {}, "ideal encoder (no quantisation)": dict(quant=0), "no sensor noise": dict(noise=0),
     "no backlash": dict(backlash_deg=0), "no Coulomb/stiction": dict(fs=0, fc=0), "no backlash, db 0, no friction": dict(backlash_deg=0, fs=0, fc=0, deadband=0),
     "no backlash + no friction (db100 kept)": dict(backlash_deg=0, fs=0, fc=0)}
k0 = int(6 / DT); R = []
for seed in (1, 2, 3, 4):
    log, alive = run([{**PL["N"], **CUR, **v, 'seed': seed} for v in C.values()], T=14)
    P = log['pitch'][k0:]; D = log['duty'][k0:]
    R.append(np.vstack([P.std(0), np.abs(D).mean(0), (D[1:] * D[:-1] < 0).sum(0) / (P.shape[0] * DT)]))
m = np.array(R).mean(0)
print(f"{'case':42s} pitch_sd  |duty|  flips/s")
for i, n in enumerate(C):
    print(f"{n:42s} {m[0,i]:.3f}   {m[1,i]:5.0f}   {m[2,i]:5.1f}")
