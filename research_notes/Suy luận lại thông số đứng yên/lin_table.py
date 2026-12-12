# Focused linear tables at the operating point (discrete 200 Hz model). Two plants: refit nominal
# (Jr 1e-4, fits linear periods best) and plant N (Jr 6e-4, matches the run-40 limit cycle with backlash).
import numpy as np, itertools
from sens_opt import P, spec

PL = {"refit Jr1e-4": P(), "plantN Jr6e-4": P(Jr=6e-4)}
box = [P(l=l, ts=ts, w0=w0, Jr=Jr, Jb_scale=jb) for l, ts, w0, Jr, jb in itertools.product(
       [0.065, 0.085, 0.11], [0.3, 0.5, 0.65], [12.5, 13.8], [0, 4e-4, 1e-3], [0.7, 1.4])]

def kv_window(p, kp, kd, ki=0.0, kff=0.0, **kw):
    kvs = np.arange(0.0, 0.015, 0.0001); st = [spec(p, kp, kd, kv, ki, kff, **kw)[0] < 0 for kv in kvs]
    idx = [i for i, s in enumerate(st) if s]
    return (kvs[idx[0]], kvs[idx[-1]]) if idx else (None, None)

def best_kv(p, kp, kd, ki=0.0, **kw):
    kvs = np.arange(0.003, 0.009, 0.0001)
    r = [(spec(p, kp, kd, kv, ki, **kw)[0], kv) for kv in kvs]
    return min(r)

def robust(kp, kd, kv, ki=0.0, kff=0.0, **kw):
    w = [spec(q, kp, kd, kv, ki, kff, gain=g, **kw)[0] for q in box for g in (0.85, 1.15)]
    return max(w), np.mean(np.array(w) < 0)

def gain_margin(p, kp, kd, kv, ki=0.0, **kw):
    gs = np.arange(0.3, 3.01, 0.01); ok = [spec(p, kp, kd, kv, ki, gain=g, **kw)[0] < 0 for g in gs]
    idx = [i for i, s in enumerate(ok) if s]
    return gs[idx[0]], gs[idx[-1]]

if __name__ == "__main__":
    for name, p in PL.items():
        print(f"\n===== {name}: kv window / best kv / damping (ki 0, speed alpha 0.2)")
        print(" kp  kd   kv_lo   kv_hi  kp*kv_lo kp*kv_hi | best kv  maxRe  zeta_fast T_fast | at kv .0053: maxRe zeta T")
        for kp, kd in [(200, 10), (200, 12), (200, 14), (200, 18), (200, 22), (200, 26), (250, 18), (250, 22), (300, 22), (300, 26)]:
            lo, hi = kv_window(p, kp, kd)
            mx, kvb = best_kv(p, kp, kd); _, z, T, _ = spec(p, kp, kd, kvb)
            m2, z2, T2, _ = spec(p, kp, kd, 0.0053 * 200 / kp)
            print(f"{kp:4d} {kd:3d}  {lo:.4f}  {hi:.4f}  {kp*lo:5.2f}   {kp*hi:5.2f}   | {kvb:.4f} {mx:6.2f}  {z:5.2f}  {T:5.2f} | {m2:6.2f} {z2:5.2f} {T2:5.2f}")
    p = PL["refit Jr1e-4"]
    print("\n===== ki effect, kp200 kd18 kv .0053 (refit): slow pole / zeta / robust worst, frac")
    for ki in (0, 0.00025, 0.0005, 0.001, 0.0015, 0.002, 0.003):
        mx, z, T, s = spec(p, 200, 18, 0.0053, ki)
        w, f = robust(200, 18, 0.0053, ki)
        print(f" ki {ki:.5f}: maxRe {mx:6.2f}  zeta_fast {z:4.2f} T {T:4.2f} | box worst {w:6.2f} frac stable {f:.2f}")
    print("\n===== speed filter alpha (kp200 kd18 kv .0053 ki .0005, refit)")
    for sa in (0.05, 0.1, 0.2, 0.3, 0.5):
        lo, hi = kv_window(p, 200, 18, 0.0005, speed_alpha=sa)
        mx, z, T, _ = spec(p, 200, 18, 0.0053, 0.0005, speed_alpha=sa)
        w, f = robust(200, 18, 0.0053, 0.0005, speed_alpha=sa)
        print(f" alpha {sa:.2f} (tau {5*(1-sa)/sa:5.1f} ms): kv window {lo}-{hi}  maxRe {mx:6.2f} zeta {z:4.2f} T {T:4.2f} | box worst {w:6.2f} frac {f:.2f}")
    print("\n===== actuator-gain margin (stable range of gain multiplier), refit")
    for kp, kd, kv, ki in [(200, 14, 0.0053, 0), (200, 18, 0.0053, 0.0005), (200, 22, 0.0053, 0.0005), (200, 18, 0.0050, 0.0005), (250, 22, 0.0044, 0.0004)]:
        print(f" kp{kp} kd{kd} kv{kv} ki{ki}: gain {gain_margin(p, kp, kd, kv, ki)}, plantN {gain_margin(PL['plantN Jr6e-4'], kp, kd, kv, ki)}")
    print("\n===== kff vs kv split (linear identity check): kp200 kd18, kp*kv+kff = 1.06")
    for kff in (0, 0.4, 0.8):
        kv = (1.06 - kff) / 200
        print(f" kff {kff}: kv {kv:.4f} maxRe {spec(p, 200, 18, kv, 0.0005, kff)[0]:.3f}")
