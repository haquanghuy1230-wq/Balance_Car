# Sensitivity of the kv-window to each model parameter, then a gain scan with robustness over a box
# of plausible parameters. Discrete 200 Hz model (wipd.py).
import numpy as np, itertools, sys
from wipd import params, closed_d, poles
from refit import thresholds, lead

def P(l=0.085, ts=0.5, w0=13.8, Jr=1e-4, Jb_scale=1.0, M=1.12):
    p = params(l=l, ts=ts, w0=w0, Jr=Jr)
    p['M'] = M; p['Jb'] = Jb_scale * M * 0.2**2 / 12
    return p

def spec(p, kp, kd, kv, ki=0.0, kff=0.0, **kw):
    s = poles(closed_d(p, kp, kd, kv=kv, ki=ki, kff=kff, **kw))
    s = s[np.abs(s) > 1e-4]
    s = s[np.abs(s) < 150]                       # drop fast filter poles (> ~24 Hz)
    mx = s.real.max()
    osc = [x for x in s if 2*np.pi*0.7 < x.imag < 2*np.pi*8]      # balance (pitch/speed) mode band 0.7-8 Hz
    fast = min(osc, key=lambda x: -x.real / abs(x)) if osc else None  # least-damped one
    zf = -fast.real / abs(fast) if fast is not None else 1.0
    Tf = 2 * np.pi / fast.imag if fast is not None else np.inf
    return mx, zf, Tf, s

if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    if which in ("sens", "all"):
        print("== sensitivity of kv window (kp 200, kd 12) to +-30 % parameter changes; base = refit nominal")
        base = dict(l=0.085, ts=0.5, w0=13.8, Jr=1e-4, Jb_scale=1.0, M=1.12)
        lo, hi, T = thresholds(P(**base)); print(f" base: kv_lo {lo:.5f} kv_hi {hi:.5f} T_onset {T:.2f}")
        for k in base:
            for f in (0.7, 1.3) if k != 'Jr' else (0, 5):
                b = dict(base); b[k] = base[k] * f
                lo, hi, T = thresholds(P(**b))
                print(f" {k:8s} x{f:<4}: kv_lo {lo:.5f} kv_hi {hi:.5f} T_onset {T:.2f}")
        for kw in (dict(f_gyro=1000, f_acc=1000), dict(accel=False), dict(h_imu=0.0), dict(h_imu=0.15),
                   dict(cf_alpha=0.99), dict(speed_alpha=0.1), dict(speed_alpha=0.5), dict(rate_alpha=1.0)):
            lo, hi, T = thresholds(P(**base), **kw)
            print(f" {str(kw):30s}: kv_lo {lo} kv_hi {hi} T_onset {T if T is None else round(T,2)}")
    if which in ("scan", "all"):
        nom = P()
        box = [P(l=l, ts=ts, w0=w0, Jr=Jr, Jb_scale=jb) for l, ts, w0, Jr, jb in itertools.product(
            [0.065, 0.085, 0.11], [0.3, 0.5, 0.65], [12.5, 13.8], [0, 4e-4, 1e-3], [0.7, 1.4])]
        print(f"\n== gain scan, nominal refit + robustness box of {len(box)} models x actuator gain 0.85/1.15")
        res = []
        for kp, kd, kv, ki, sa in itertools.product([150, 200, 250, 300, 350], [10, 14, 18, 22, 26, 30],
                                                   np.arange(0.0035, 0.0091, 0.0005) , [0, 0.0005, 0.001],
                                                   [0.2]):
            kvx = kv * 200 / kp          # scan kp*kv (duty per count/s) = 0.7 .. 1.8
            mx, zf, Tf, _ = spec(nom, kp, kd, kvx, ki, speed_alpha=sa)
            if mx >= 0:
                continue
            worst = -1e9; nst = 0
            for q in box:
                for g in (0.85, 1.15):
                    m2 = spec(q, kp, kd, kvx, ki, speed_alpha=sa, gain=g)[0]
                    worst = max(worst, m2); nst += m2 < 0
            res.append((kp, kd, kvx, kp*kvx, ki, sa, mx, zf, Tf, worst, nst / (2*len(box))))
        res.sort(key=lambda r: (-r[10], r[6]))
        print(" kp  kd   kv      kp*kv  ki      sa   maxRe  zeta_fast T_fast | worst maxRe  frac_stable")
        for r in res[:40]:
            print(f"{r[0]:4d} {r[1]:3d} {r[2]:.5f} {r[3]:5.2f} {r[4]:.4f} {r[5]:.2f} {r[6]:6.2f}  {r[7]:5.2f}  {r[8]:5.2f} | {r[9]:6.2f}  {r[10]:.2f}")
        np.save("scan.npy", np.array(res))
