# Robust gain choice: maximise the worst-case slowest decay (max Re s) over the parameter box x actuator
# gain {0.85, 1, 1.15} (battery 11.1-12.6 V, ts error), for kp 200/250.
import numpy as np, itertools
from sens_opt import P, spec
box = [P(l=l, ts=ts, w0=w0, Jr=Jr, Jb_scale=jb) for l, ts, w0, Jr, jb in itertools.product(
       [0.065, 0.085, 0.11], [0.3, 0.5, 0.65], [12.5, 13.8], [0, 4e-4, 1e-3], [0.7, 1.4])]
nom = P()
rows = []
for kp, kd, K, ki in itertools.product([200, 250], [14, 18, 22, 26, 30], np.arange(1.0, 1.61, 0.05), [0, 0.0003, 0.0005]):
    kv = K / kp
    mx, z, T, _ = spec(nom, kp, kd, kv, ki)
    if mx >= 0: continue
    w = []; zs = []
    for q in box:
        for g in (0.85, 1.0, 1.15):
            m2, z2, _, _ = spec(q, kp, kd, kv, ki, gain=g); w.append(m2); zs.append(z2)
    rows.append((max(w), kp, kd, K, kv, ki, mx, z, T, np.mean(np.array(w) < 0), min(zs)))
rows.sort()
print("worstRe  kp  kd  kp*kv  kv      ki      | nominal maxRe zeta_bal T_bal | frac_stable  min zeta_bal(box)")
for r in rows[:25]:
    print(f"{r[0]:6.2f}  {r[1]:3d} {r[2]:3d}  {r[3]:4.2f}  {r[4]:.4f} {r[5]:.4f} | {r[6]:6.2f}  {r[7]:5.2f}  {r[8]:5.2f} | {r[9]:.2f}  {r[10]:5.2f}")
print("\nreference points:")
for r in rows:
    if (r[1], r[2], round(r[3], 2), r[5]) in [(200, 14, 1.05, 0), (200, 18, 1.15, 0.0003), (200, 22, 1.15, 0.0003), (200, 22, 1.2, 0.0005), (200, 18, 1.1, 0.0005)]:
        print(f"{r[0]:6.2f}  {r[1]:3d} {r[2]:3d}  {r[3]:4.2f}  {r[4]:.4f} {r[5]:.4f} | {r[6]:6.2f}  {r[7]:5.2f}  {r[8]:5.2f} | {r[9]:.2f}  {r[10]:5.2f}")
