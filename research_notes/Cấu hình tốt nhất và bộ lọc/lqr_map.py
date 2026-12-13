# LQR on the refit WIP model -> firmware gains (kp, kd, Kv_tot = kp*kv + kff, kp*ki), then check each set
# in the discrete 200 Hz model (wipd.closed_d: real filters) and in the nonlinear backlash plant N (nlsim).
import os, sys
import numpy as np, scipy.linalg as sl
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'Suy luận lại thông số đứng yên'))
from wipd import CNT, R2D            # noqa: E402
from wip import plant4, D2R          # noqa: E402
from sens_opt import P, spec         # noqa: E402
from lin_table import robust, gain_margin  # noqa: E402

T = np.array([[1, -1, 0, 0], [0, 1, 0, 0], [0, 0, 1, -1], [0, 0, 0, 1]], float)  # x=[phi,th,phid,thd] -> z=[alpha,th,alphad,thd]

def lqr_gains(p, thmax_deg, thdmax_dps, xmax_m, vmax_ms, dmax):
    """Bryson weights on ground position r*phi, pitch, ground speed, pitch rate; d = duty fraction."""
    A, B = plant4(p); r = p['r']
    Q = np.diag([(r / xmax_m) ** 2, 1 / (thmax_deg * D2R) ** 2, (r / vmax_ms) ** 2, 1 / (thdmax_dps * D2R) ** 2])
    R = np.array([[1 / dmax ** 2]])
    S = sl.solve_continuous_are(A, B, Q, R)
    K = (np.linalg.inv(R) @ B.T @ S)[0]          # d = -K x
    Kz = K @ np.linalg.inv(T)                     # d = -Kz z (encoder coordinates: wheel relative to body)
    kp = -Kz[1] * 3600 * D2R; kd = -Kz[3] * 3600 * D2R
    Kv = -Kz[2] * 3600 / CNT; Kpos = -Kz[0] * 3600 / CNT
    cl = np.linalg.eigvals(A - B @ K[None, :])
    return kp, kd, Kv, Kpos, cl

def firmware(kp, kd, Kv, Kpos, kff=0.8):
    kff = min(kff, Kv)
    return dict(kp=kp, kd=kd, kv=(Kv - kff) / kp, kff=kff, ki=max(Kpos, 0) / kp)

def lin_report(name, g, p):
    mx, z, Tb, _ = spec(p, g['kp'], g['kd'], g['kv'], g['ki'], g['kff'])
    lo, hi = gain_margin(p, g['kp'], g['kd'], g['kv'], g['ki'], kff=g['kff'])
    w, f = robust(g['kp'], g['kd'], g['kv'], g['ki'], g['kff'])
    Kv = g['kp'] * g['kv'] + g['kff']
    print(f" {name:34s} kp{g['kp']:5.0f} kd{g['kd']:5.1f} Kv_tot{Kv:5.2f} kv{g['kv']:.4f} kff{g['kff']:.2f} ki{g['ki']:.5f}"
          f" | maxRe {mx:6.2f} zeta {z if z is None else round(z,2)} T {Tb if Tb is None else round(Tb,2)} | gain {lo:.2f}-{hi:.2f} | box worst {w:+.2f} frac {f:.2f}")

if __name__ == "__main__":
    p = P()                    # refit linear set: l .085, ts .5, w0 13.8, Jr 1e-4
    CUR = dict(kp=200, kd=14, kv=0.0022, kff=0.8, ki=0.0015)
    # self-check of the coordinate map: the current set expressed as Kz and mapped back must round-trip
    Kz = -np.array([CUR['kp'] * CUR['ki'] * CNT, CUR['kp'] * R2D, (CUR['kp'] * CUR['kv'] + CUR['kff']) * CNT, CUR['kd'] * R2D]) / 3600
    back = [-Kz[1] * 3600 * D2R, -Kz[3] * 3600 * D2R, -Kz[2] * 3600 / CNT, -Kz[0] * 3600 / CNT]
    assert np.allclose(back, [200, 14, 200 * 0.0022 + 0.8, 200 * 0.0015]), back
    # continuous ideal-sensor poles of the current set, for comparison with LQR
    A, B = plant4(p)
    print("current set ideal-sensor poles:", np.round(np.linalg.eigvals(A - B @ (Kz[None, :] @ T)), 2))
    print("\n=== LQR (Bryson) on refit model; weights = (th_max deg, thd_max deg/s, x_max m, v_max m/s, d_max)")
    W = {"W1 balanced (2,30,.05,.2,.3)": (2, 30, 0.05, 0.2, 0.3),
         "W2 loose pos (2,30,.20,.3,.3)": (2, 30, 0.20, 0.3, 0.3),
         "W3 tight pos (2,30,.02,.1,.3)": (2, 30, 0.02, 0.1, 0.3),
         "W4 cheap u (2,30,.05,.2,.6)": (2, 30, 0.05, 0.2, 0.6),
         "W5 tight pitch (1,20,.05,.2,.3)": (1, 20, 0.05, 0.2, 0.3),
         "W6 low effort (3,50,.10,.3,.2)": (3, 50, 0.10, 0.3, 0.2),
         "W7 (1,15,.05,.15,.5)": (1, 15, 0.05, 0.15, 0.5)}
    sets = {"CURRENT hand-tuned": CUR}
    for n, w in W.items():
        kp, kd, Kv, Kpos, cl = lqr_gains(p, *w)
        s = sorted(cl, key=abs)
        print(f" {n:32s} kp {kp:6.1f} kd {kd:5.2f} Kv_tot {Kv:5.2f} kp*ki {Kpos:6.3f}  ideal poles "
              + ", ".join(f"{x.real:.2f}{x.imag:+.2f}j" for x in s if x.imag >= 0))
        sets["LQR " + n.split()[0]] = firmware(kp, kd, Kv, Kpos)
    print("\n=== discrete 200 Hz check with real filters (refit model), gain range = actuator multiplier still stable,"
          " box = 108 models x gain .85/1.15")
    for n, g in sets.items():
        lin_report(n, g, p)
