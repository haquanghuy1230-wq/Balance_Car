# Final check of the proposed test sequence (linear margins + nonlinear plant N), see model_gain_rederivation.md
import numpy as np
from sens_opt import P, spec
from lin_table import kv_window, robust, gain_margin
from nlsim import table
S = {
 "T0 run40 kd14 kv.0053":               dict(kd=14, kv=0.0053),
 "T1 kd18 kv.0018 kff.8 ki.0005":       dict(kd=18, kv=0.0018, kff=0.8, ki=0.0005),
 "T2 = T1 + speed alpha .1":            dict(kd=18, kv=0.0018, kff=0.8, ki=0.0005, speed_alpha=0.1),
 "T3 kd18 kv.0055 kff0 ki.0005 (no split)": dict(kd=18, kv=0.0055, ki=0.0005),
}
p = P()
print("linear (refit nominal): maxRe zeta_bal T_bal | Kv_tot window via kv (kff fixed) | box worst, frac | gain range")
for n, c in S.items():
    kw = dict(speed_alpha=c.get('speed_alpha', 0.2))
    mx, z, T, _ = spec(p, 200, c['kd'], c['kv'], c.get('ki', 0), c.get('kff', 0), **kw)
    lo, hi = kv_window(p, 200, c['kd'], c.get('ki', 0), c.get('kff', 0), **kw)
    w, f = robust(200, c['kd'], c['kv'], c.get('ki', 0), c.get('kff', 0), **kw)
    print(f" {n:40s} {mx:6.2f} {z:5.2f} {T:5.2f} | Kv_tot {200*lo+c.get('kff',0):.2f}-{200*hi+c.get('kff',0):.2f} | {w:6.2f} {f:.2f}")
N = dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4)
for title, extra, T, t0 in [("plant N", {}, 14, 6), ("plant N, setpoint error +0.2", dict(lean_off=0.2), 20, 10),
                            ("plant N, tilt 8", dict(th0=8), 8, 4), ("plant N, tilt 12", dict(th0=12), 8, 4),
                            ("H1 overcomp (no backlash)", dict(fs=100, fc=70, backlash_deg=0), 14, 6)]:
    print("\n=====", title); table([dict(N, **extra, **c) for c in S.values()], list(S), T=T, t0=t0)
