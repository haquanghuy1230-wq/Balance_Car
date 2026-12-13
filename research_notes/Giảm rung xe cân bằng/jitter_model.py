# Linear-plus-relay describing function + nonlinear plant-N ablations / sweeps.
#   python jitter_model.py df      -> out_jitter_df.txt     (fast)
#   python jitter_model.py nl      -> out_jitter_nl.txt     (nonlinear sim, a few minutes)
import os, sys
import numpy as np, scipy.linalg as sl
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'Cấu hình tốt nhất và bộ lọc'))
sys.path.insert(0, os.path.join(HERE, '..', 'Suy luận lại thông số đứng yên'))
from wipd import plant_aug, params, CNT, DT, R2D   # noqa: E402

CUR = dict(kp=200, kd=16, kv=0.0020, ki=0.0015, kff=0.8)
PN = dict(l=0.085, ts=0.5, w0=13.8)                  # plant N (control_optimization.md); duty full scale 3600 in the model


def lin(kp, kd, kv, ki, kff, D=0, p=None):
    """wipd.closed_d rebuilt with (a) an extra duty input r (relay output) and (b) D samples of pure delay on the
    applied duty (stand-in for the measured ~25 ms motor->wheel lag). Returns F, B_r, C_u, C_pitch."""
    p = p or params(**PN, Jr=0)
    Ac, Bc = plant_aug(p); n = 6
    Mx = sl.expm(np.block([[Ac, Bc], [np.zeros((1, n + 1))]]) * DT); Ad, Bd = Mx[:n, :n], Mx[:n, n:]
    N = 11 + D; I = np.eye(N)
    gyro = I[4] * R2D; acc = I[5] * R2D; a_cnt = (I[0] - I[1]) * CNT
    rf = I[7] + 0.44 * (gyro - I[7]); cf = 0.997 * (I[6] + gyro * DT) + 0.003 * acc
    v = (a_cnt - I[10]) / DT; vf = I[8] + 0.2 * (v - I[8]); trav = I[9] + vf * DT
    u = kp * (cf + kv * vf + ki * trav) + kd * rf + kff * vf
    F = np.zeros((N, N)); Br = np.zeros(N)
    F[:n, :n] = Ad
    if D == 0:
        F[:n] += Bd @ (u / 3600)[None, :]; Br[:n] = Bd[:, 0] / 3600
    else:                               # delay line: states 11..11+D-1, oldest drives the plant
        F[:n] += Bd @ I[11 + D - 1][None, :] / 3600
        F[11] = u; Br[11] = 1
        for i in range(1, D): F[11 + i] = I[11 + i - 1]
    F[6], F[7], F[8], F[9], F[10] = cf, rf, vf, trav, a_cnt
    return F, Br, u, I[6]


def tf(F, B, C, w):
    z = np.exp(1j * w * DT)
    return np.array([C @ np.linalg.solve(zz * np.eye(len(B)) - F, B) for zz in z])


def df(g, db=100, D=0):
    """Relay r = db*sign(u) on top of the linear loop: limit cycle where angle(T_ur) = 0, |T_ur|*N(A) = 1."""
    F, B, Cu, Cp = lin(g['kp'], g['kd'], g['kv'], g['ki'], g['kff'], D)
    s = np.log(np.linalg.eigvals(F).astype(complex)) / DT
    osc = [x for x in s if 5 < x.imag < 300]
    w = 2 * np.pi * np.linspace(0.5, 20, 4000)
    T = tf(F, B, Cu, w); ph = np.angle(T)
    out = []
    for i in np.where((ph[:-1] < 0) & (ph[1:] >= 0) | (ph[:-1] > 0) & (ph[1:] <= 0))[0]:
        if abs(ph[i]) > 1: continue                       # skip the +-pi wrap
        if T[i].real <= 0: continue
        Au = 4 * db * abs(T[i]) / np.pi
        Tp = tf(F, B, Cp, w[i:i + 1])[0]
        out.append((w[i] / 2 / np.pi, Au, abs(Tp) * 4 * db / np.pi))
    return out, osc


if __name__ == '__main__' and sys.argv[1:] == ['df']:
    # self-check: with D=0 the rebuilt loop has the same eigenvalues as wipd.closed_d
    from wipd import closed_d
    F0 = closed_d(params(**PN, Jr=0), 200, 16, 0.002, 0.0015, 0.8)
    F1 = lin(200, 16, 0.002, 0.0015, 0.8)[0]
    assert np.allclose(np.sort_complex(np.linalg.eigvals(F0)), np.sort_complex(np.linalg.eigvals(F1)), atol=1e-6)
    print('Linear loop (plant N, no friction/backlash) + relay db*sign(u). Limit cycle: f, amplitude of u (duty) and of pitch (deg, fundamental).')
    print('Linear oscillatory modes listed as s = sigma +- j w (sigma > 0 = linearly unstable). Pitch sd of a sinusoid = amp/sqrt(2).')
    for D in (0, 3, 5, 6):
        print(f'\n--- extra duty delay {D*5} ms ---')
        sets = [('CURRENT kd16 kv.0020', {})] + [(f'kd {k}', dict(kd=k)) for k in (14, 17, 18, 20)] + \
               [(f'kp {k}', dict(kp=k)) for k in (170, 230)] + [(f'kff {k}', dict(kff=k)) for k in (0.6, 0.7, 0.9, 1.0)] + \
               [(f'kv {k}', dict(kv=k)) for k in (0.0018, 0.0022)] + [('kd14 kv.0022 (r54)', dict(kd=14, kv=0.0022)), ('kd16 kv.0022 (r55)', dict(kv=0.0022))]
        for name, ch in sets:
            g = dict(CUR, **ch); lc, osc = df(g, 100, D)
            modes = ', '.join(f'{x.real:+.1f}+-j{x.imag:.1f} ({x.imag/2/np.pi:.2f} Hz)' for x in sorted(osc, key=lambda x: x.imag))
            lcs = '; '.join(f'f {f:.2f} Hz (T {1/f:.3f} s) u-amp {Au:.0f} pitch-amp {Ap:.2f} deg' for f, Au, Ap in lc) or 'no relay limit cycle'
            print(f'{name:22s} | modes: {modes:40s} | db100: {lcs}')
        g = CUR; print('   deadband scan (CURRENT): ' + ' | '.join(
            f"db {db}: " + ('; '.join(f'T {1/f:.3f} s pitch-amp {Ap:.2f}' for f, Au, Ap in df(g, db, D)[0]) or 'none') for db in (50, 70, 100, 130)))


if __name__ == '__main__' and sys.argv[1:] == ['nl']:
    from nlsim_comp import run
    BASEP = dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4)        # plant N as in final_cand.py
    CASES = [('CURRENT (plant N, db100)', {}),
             ('db 0', dict(deadband=0)), ('db 50', dict(deadband=50)), ('db 70', dict(deadband=70)), ('db 130', dict(deadband=130)),
             ('no backlash', dict(backlash_deg=0)), ('backlash 1.5 deg', dict(backlash_deg=1.5)), ('backlash 5 deg', dict(backlash_deg=5)),
             ('no friction, db 0, no backlash (linear+quant+noise)', dict(fs=0, fc=0, deadband=0, backlash_deg=0, coast0=0)),
             ('no friction, db 100, no backlash (relay only)', dict(fs=0, fc=0, backlash_deg=0, coast0=0)),
             ('friction, db 0, no backlash (friction only)', dict(deadband=0, backlash_deg=0)),
             ('no friction, db 0, backlash 3 (backlash only)', dict(fs=0, fc=0, deadband=0, coast0=0)),
             ('no noise', dict(noise=0)),
             ('kd 14 kv .0022 (r54)', dict(kd=14, kv=0.0022)), ('kd 16 kv .0022 (r55)', dict(kv=0.0022)), ('kv .0018 (r57)', dict(kv=0.0018)),
             ('kd 17', dict(kd=17)), ('kd 18', dict(kd=18)), ('kd 20', dict(kd=20)),
             ('kp 170', dict(kp=170)), ('kp 230', dict(kp=230)),
             ('kff 0.6', dict(kff=0.6)), ('kff 0.7', dict(kff=0.7)), ('kff 0.9', dict(kff=0.9)), ('kff 1.0', dict(kff=1.0)),
             ('kd 18 db 70', dict(kd=18, deadband=70)), ('kd 18 kff 0.7', dict(kd=18, kff=0.7)), ('kd 18 kv.0018 db70', dict(kd=18, kv=0.0018, deadband=70)),
             ('db ramp 100 over |u|<50', dict(db_mode=1, db_ramp=50)), ('db ramp 100 over |u|<100', dict(db_mode=1, db_ramp=100)),
             ('kd 18 + db ramp 50', dict(kd=18, db_mode=1, db_ramp=50))]
    seeds = [1, 2]
    # nlsim_comp draws one rng per batch from case 0's seed -> run each seed as its own batch
    res = {}
    for s in seeds:
        cs = [{**BASEP, **CUR, **c, "seed": s} for _, c in CASES]
        log, alive = run(cs, T=12.0)
        k0 = int(4 / DT)
        for i, (name, _) in enumerate(CASES):
            p = log['pitch'][k0:, i]; d = log['duty'][k0:, i]; pos = log['pos'][k0:, i]
            x = p - p.mean(); f = np.fft.rfftfreq(len(x), DT); X = np.abs(np.fft.rfft(x * np.hanning(len(x))))
            bm = (f > 1.2) & (f < 20); per = 1 / f[bm][np.argmax(X[bm])]
            s_ = np.sign(d); fl = np.sum(s_[1:] * s_[:-1] < 0) / (len(d) * DT)
            res.setdefault(name, []).append((alive[i], p.std(), per, np.sqrt(np.mean(d**2)), fl, np.mean(np.abs(d) <= 200), np.ptp(pos)))
    print('Plant N nonlinear sim (fs 140 / fc 110 duty, backlash 3 deg, Jr 6e-4), CURRENT = kp200 kd16 kv.0020 ki.0015 kff.8 db100.')
    print('Metrics over 4-12 s, mean of seeds 1,2: pitch sd (deg), dominant period (s), duty rms, duty flips/s, frac |duty|<=200, pos p-p (counts)')
    for name, _ in CASES:
        a = np.array(res[name], dtype=float); m = a.mean(0)
        print(f'{name:52s} alive {int(a[:,0].min())}  sd {m[1]:.3f} ({a[0,1]:.3f}/{a[1,1]:.3f})  T {m[2]:.3f}  duty rms {m[3]:4.0f}  flips/s {m[4]:4.1f}  |d|<=200 {m[5]*100:3.0f}%  pos pp {m[6]:4.0f}')


if __name__ == '__main__' and sys.argv[1:] == ['nl2']:
    # mechanism-targeted changes (speed feedback from the motor-side encoder), across backlash 1.5 / 3 / 5 deg
    from nlsim_comp import run
    CASES = [('CURRENT', {}), ('speed_alpha 0.1', dict(speed_alpha=0.1)), ('speed_alpha 0.05', dict(speed_alpha=0.05)),
             ('kff .6 kv .0030 (Kv_tot 1.20)', dict(kff=0.6, kv=0.0030)), ('kff .7 (Kv_tot 1.10)', dict(kff=0.7)),
             ('kff .6 (Kv_tot 1.00)', dict(kff=0.6)), ('kff .5 (Kv_tot 0.90)', dict(kff=0.5)), ('kff .4 (Kv_tot 0.80)', dict(kff=0.4)),
             ('play_cnt 4 (backlash inverse)', dict(play_cnt=4)), ('play_cnt 8', dict(play_cnt=8)),
             ('kd 18', dict(kd=18)), ('kd 18 kff .7', dict(kd=18, kff=0.7)), ('kd 18 kff .6', dict(kd=18, kff=0.6)),
             ('kp 170 kd 18 kff .7', dict(kp=170, kd=18, kff=0.7)), ('kd 18 kff .7 db 70', dict(kd=18, kff=0.7, deadband=70)),
             ('kd 18 kff .7 speed_alpha .1', dict(kd=18, kff=0.7, speed_alpha=0.1))]
    PL = [('BL3 (plant N)', dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4)), ('BL1.5', dict(fs=140, fc=110, backlash_deg=1.5, Jr=6e-4)),
          ('BL5', dict(fs=140, fc=110, backlash_deg=5, Jr=6e-4))]
    cs = [{**pl, **CUR, **c, 'seed': 1} for _, pl in PL for _, c in CASES]
    log, alive = run(cs, T=16.0); k0 = int(4 / DT)
    print('pitch sd (deg) / period (s) / duty rms / pos p-p (counts, 4-16 s) / |mean speed| (cnt/s) per plant; alive=0 means it fell')
    print(f"{'case':34s} " + ' | '.join(f'{p:^34s}' for p, _ in PL))
    for i, (name, _) in enumerate(CASES):
        cells = []
        for j in range(len(PL)):
            q = j * len(CASES) + i
            p = log['pitch'][k0:, q]; d = log['duty'][k0:, q]; pos = log['pos'][k0:, q]
            x = p - p.mean(); f = np.fft.rfftfreq(len(x), DT); X = np.abs(np.fft.rfft(x * np.hanning(len(x))))
            bm = (f > 1.2) & (f < 20); per = 1 / f[bm][np.argmax(X[bm])]
            cells.append(f'{int(alive[q])} {p.std():.3f} {per:.2f} {np.sqrt(np.mean(d**2)):4.0f} {np.ptp(pos):4.0f} {abs(pos[-1]-pos[0])/12:4.0f}')
        print(f'{name:34s} ' + ' | '.join(f'{c:34s}' for c in cells))
