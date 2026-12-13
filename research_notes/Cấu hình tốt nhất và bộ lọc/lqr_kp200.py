# LQR near the firmware's practical stiffness. On this model even the minimum-energy LQR (d_max -> 0) has
# kp ~306, so kp 200 is NOT reachable by LQR; for each Bryson state-weight shape, scale R (d_max) until
# kp = 320 or 410 duty/deg, then compare the implied kd / Kv_tot / kp*ki with the hand-tuned set,
# linear (discrete, filters) and nonlinear (plant N: backlash 3 deg, Jr 6e-4, Coulomb 140/110, db 100).
import os, sys
import numpy as np
from scipy.optimize import brentq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'Suy luận lại thông số đứng yên'))
sys.path.insert(0, HERE)
from lqr_map import lqr_gains, firmware, lin_report   # noqa: E402
from sens_opt import P                                # noqa: E402
from nlsim import table                               # noqa: E402

p = P()
SHAPES = {"S1 (2deg,30dps,5cm,.2m/s)": (2, 30, 0.05, 0.2), "S2 (2,30,20cm,.3)": (2, 30, 0.20, 0.3),
          "S3 (2,60,10cm,.3)": (2, 60, 0.10, 0.3), "S4 (2,15,10cm,.3)": (2, 15, 0.10, 0.3),
          "S5 (2,30,50cm,.1)": (2, 30, 0.50, 0.1), "S6 (2,30,10cm,.6)": (2, 30, 0.10, 0.6)}
sets = {"CURRENT kd14 Kv1.24 ki.0015": dict(kp=200, kd=14, kv=0.0022, kff=0.8, ki=0.0015),
        "T1 kd18 Kv1.16 ki.0005": dict(kp=200, kd=18, kv=0.0018, kff=0.8, ki=0.0005),
        "kp200 + LQR ratio kd27 Kv1.6": dict(kp=200, kd=27, kv=0.004, kff=0.8, ki=0.0005)}
for kp_t in (320, 410):
    print(f"\n=== LQR scaled to kp = {kp_t}")
    for n, w in SHAPES.items():
        dmax = brentq(lambda dm: lqr_gains(p, *w, dm)[0] - kp_t, 1e-4, 1.0)
        kp, kd, Kv, Kpos, cl = lqr_gains(p, *w, dmax)
        print(f" {n:28s} d_max {dmax:.4f}  kd {kd:5.2f}  Kv_tot {Kv:5.3f}  kp*ki {Kpos:6.3f} (ki {Kpos/kp:.5f})  ideal poles "
              + ", ".join(f"{x.real:.2f}{x.imag:+.2f}j" for x in sorted(cl, key=abs) if x.imag >= 0))
        if kp_t == 320 or n.startswith("S1"):
            sets[f"LQR{kp_t} {n.split()[0]}"] = firmware(kp, kd, Kv, Kpos)
print("\n=== discrete check (refit model)")
for n, g in sets.items():
    lin_report(n, g, p)
N = dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4)
cases = [dict(N, **{k: v for k, v in g.items()}) for g in sets.values()]
print("\n=== nonlinear plant N, 14 s, metrics after 6 s")
table(cases, list(sets), T=14, t0=6)
print("\n=== nonlinear plant N with setpoint error +0.3 deg, 20 s")
table([dict(c, lean_off=0.3) for c in cases], list(sets), T=20, t0=10)
