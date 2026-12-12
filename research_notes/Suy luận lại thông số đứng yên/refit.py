# Refit l, ts, w0, Jr of the WIP model against the kp-200 ground tests (discrete 200 Hz model, wipd.py).
# Measured: kv 0.003 runaway (real pole), kv 0.006 stable/lightly damped, kv 0.007-0.008 growing
# oscillation T 0.36-0.40 s, kd 14 barely helps at kv 0.007; back-EMF slope ~0.8-0.9 duty per count/s.
import numpy as np, itertools
from wipd import params, closed_d, poles, CNT

def lead(p, kv, kd=12, kp=200, **kw):
    s = poles(closed_d(p, kp, kd, kv=kv, **kw))
    s = s[np.abs(s) > 1e-4]                       # drop the free wheel-position integrator (ki = 0)
    k = np.argmax(s.real)
    return s[k]

def thresholds(p, kd=12, kp=200, **kw):
    kvs = np.arange(0.001, 0.0121, 0.00025)
    lo = hi = None; T_hi = None
    prev = None
    for kv in kvs:
        x = lead(p, kv, kd, kp, **kw)
        st = x.real < 0
        if prev is not None:
            if not prev[0] and st and lo is None:
                lo = kv
            if prev[0] and not st and lo is not None and hi is None:
                hi = kv; T_hi = 2 * np.pi / abs(x.imag) if abs(x.imag) > 1e-3 else np.inf
        prev = (st, x)
    return lo, hi, T_hi

if __name__ == "__main__":
    print("back-EMF duty per count/s (model, viscous only) = 3600/(w0*CNT)")
    rows = []
    for l, ts, w0, Jr in itertools.product([0.06, 0.075, 0.09, 0.105, 0.12, 0.14],
                                           [0.25, 0.35, 0.45, 0.6],
                                           [12.5, 13.8],
                                           [0, 2.5e-4, 5e-4, 1e-3, 1.5e-3]):
        p = params(l=l, ts=ts, w0=w0, Jr=Jr)
        lo, hi, T = thresholds(p)
        if lo is None or hi is None:
            continue
        x7 = lead(p, 0.007, 12); x7d = lead(p, 0.007, 14); x6 = lead(p, 0.006, 12)
        T7 = 2*np.pi/abs(x7.imag) if abs(x7.imag) > 1e-3 else np.inf
        cost = (max(0, 0.003 - lo) + max(0, lo - 0.006)) * 1e3 * 3 \
             + (max(0, 0.006 - hi) + max(0, hi - 0.007)) * 1e3 * 3 \
             + abs(T7 - 0.38) / 0.02 + (0 if x7d.real > 0 else 2)
        rows.append((cost, l, ts, w0, Jr, lo, hi, T, T7, x6.real, x7.real, x7d.real, 3600/(w0*CNT)))
    rows.sort()
    print(" cost    l     ts    w0    Jr      kv_lo   kv_hi  T@onset T@kv.007  Re(kv.006) Re(kv.007,kd12) Re(kd14)  bEMF")
    for r in rows[:25]:
        print(f"{r[0]:5.2f} {r[1]:5.3f} {r[2]:5.2f} {r[3]:5.1f} {r[4]:7.1e}  {r[5]:.5f} {r[6]:.5f}  {r[7]:5.2f}  {r[8]:5.2f}     {r[9]:6.2f}     {r[10]:6.2f}     {r[11]:6.2f}   {r[12]:.2f}")
    print("\nnominal params() for reference:")
    p = params(); lo, hi, T = thresholds(p)
    print(f" l .09 ts .35 w0 13.8 Jr 0: kv_lo {lo} kv_hi {hi} T_onset {T:.2f}; lead(kv .007)={lead(p,.007)}")
