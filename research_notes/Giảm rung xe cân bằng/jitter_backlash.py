# Is the drivetrain rigid?  python jitter_backlash.py > out_jitter_backlash.txt
# Angular momentum about the wheel axle (Lagrange sum of the wheel and body rows; the motor torque cancels):
#   (m11+m12)*phi'' + (m12+m22)*th'' = M g l th,   phi = alpha_w + th  (alpha_w = wheel vs body)
# => alpha_w'' = (M g l th - (m11 + 2 m12 + m22) th'') / (m11 + m12)       [rigid gear, no slip, rotor momentum ~Jr/N ignored]
# The encoder sits on the motor shaft: alpha_m = alpha_w + b (b = position inside the gear play).
# So integrating the body-derived alpha_w'' twice and subtracting it from the encoder gives b (+ model error).
from jitter_common import *
np.set_printoptions(linewidth=200, suppress=True)
M, mw, r, g0 = 1.12, 0.08, 0.0325, 9.81            # wip.params (plant N: l 0.085)
CNT = 2050 / (2 * np.pi)


def coefs(l, Jb=1.12 * 0.2**2 / 12):
    m11 = (mw + M) * r * r + 0.5 * mw * r * r; m12 = M * r * l; m22 = Jb + M * l * l
    return M * g0 * l / (m11 + m12), (m11 + 2 * m12 + m22) / (m11 + m12)


def lp(x, a):  # firmware-style first-order low-pass
    y = np.empty_like(x); s = x[0]
    for i, v in enumerate(x): s += a * (v - s); y[i] = s
    return y


def integ2(x, lo=1.5, hi=20):  # double integration in the frequency domain, band-limited
    x = x - x.mean(); F = np.fft.rfft(x); f = np.fft.rfftfreq(len(x), DT); w = 2 * np.pi * f
    H = np.where((f >= lo) & (f < hi), -1 / np.maximum(w, 1e-9)**2, 0)
    return np.fft.irfft(F * H, len(x))


A_DLPF = DT / (DT + 1 / (2 * np.pi * 42))
for l in (0.085, 0.10, 0.07):
    kg, kt = coefs(l)
    print(f'\n######## l = {l} m: alpha_w\'\' = {kg:.0f}*th - {kt:.2f}*th\'\'  (rad) ########')
    for n in NEW:
        G = recon(n); m = win(n, G)
        rf = G['rf'].copy(); bad = np.isnan(rf); rf[bad] = np.interp(np.where(bad)[0], np.where(~bad)[0], rf[~bad])
        th = np.radians(lp(G['p'], 0.44))                     # pitch through the same D-filter lag as rate_f
        thdd = np.radians(np.gradient(rf, DT))
        aw_dd = kg * (th - th[m].mean()) - kt * thdd
        enc = lp(lp(G['pos'], A_DLPF), 0.44)                   # encoder through the gyro's filter chain (time alignment)
        aw = integ2(aw_dd[m]) * CNT                             # counts, wheel vs body from body dynamics
        am = band(enc[m], 1.5, 20)                              # counts, motor shaft vs body (encoder)
        c = np.corrcoef(aw, am)[0, 1]
        k = np.sum(aw * am) / np.sum(aw * aw)                  # scale that best maps dynamics -> encoder
        lags = range(-10, 11); xc = [np.corrcoef(np.roll(aw, L), am)[0, 1] for L in lags]
        Lb = list(lags)[int(np.argmax(xc))]
        b = am - aw                                             # play state + model error (counts)
        v = np.gradient(am, DT)
        print(f'run{n}: rms enc {am.std():.1f} cnt, rms dyn {aw.std():.1f} cnt, corr {c:.3f}, best scale enc/dyn {k:.2f}, '
              f'best lag {Lb*5:+d} ms (corr {max(xc):.3f}); rms(enc-dyn) {b.std():.1f} cnt; '
              f'mean(enc-dyn | v>+100) {b[v > 100].mean():+.1f}, (| v<-100) {b[v < -100].mean():+.1f} cnt')
        if l == 0.085:
            # phase-fold on the jitter cycle (as in jitter_analysis section 3)
            pb = band(G['p'][m], 1.5, 5); z = np.where((pb[:-1] < 0) & (pb[1:] >= 0))[0]
            ph = np.full(len(pb), np.nan)
            for a0, b0 in zip(z[:-1], z[1:]): ph[a0:b0] = np.arange(b0 - a0) / (b0 - a0)
            bins = np.floor(ph * 12)
            for lab, x in (('enc cnt', am), ('dyn cnt', aw), ('enc-dyn', b), ('duty/100', G['d'][m] / 100)):
                print(f'   {lab:>8}: ' + ' '.join(f'{np.nanmean(x[bins == j]):6.1f}' for j in range(12)))

# self-check: on a synthetic rigid trajectory the reconstruction returns the encoder signal
kg, kt = coefs(0.085); t = np.arange(1400) * DT
th = 0.01 * np.sin(2 * np.pi * 3 * t); thdd = -(2 * np.pi * 3)**2 * th
aw_true = integ2(kg * th - kt * thdd) * CNT
assert np.allclose(aw_true, band(-(kt * (2 * np.pi * 3)**2 + kg) / (2 * np.pi * 3)**2 * th * CNT, 1.5, 20), atol=0.5)


def play(x, half):  # backlash (play) operator: output follows x only when x pushes on an edge of the gap
    y = np.empty_like(x); s = x[0]
    for i, v in enumerate(x): s = min(max(s, v - half), v + half); y[i] = s
    return y


assert np.allclose(play(np.array([0, 5, 10, 5, 0.]), 2), [0, 3, 8, 7, 2])
print('\n######## Which drivetrain model maps encoder (motor) -> wheel-from-dynamics best?  (l = 0.085) ########')
print('pure delay: dyn(t) ~ k*enc(t-tau);  play: dyn ~ k*play(enc, half-width h);  play+delay.  R2 of best fit, band 1.5-20 Hz')
kg, kt = coefs(0.085)
for n in NEW:
    G = recon(n); m = win(n, G)
    rf = G['rf'].copy(); bad = np.isnan(rf); rf[bad] = np.interp(np.where(bad)[0], np.where(~bad)[0], rf[~bad])
    th = np.radians(lp(G['p'], 0.44)); thdd = np.radians(np.gradient(rf, DT))
    aw = integ2((kg * (th - th[m].mean()) - kt * thdd)[m]) * CNT
    enc = lp(lp(G['pos'], A_DLPF), 0.44)[m]
    def r2(xm):
        xm = band(xm, 1.5, 20); k = np.sum(xm * aw) / np.sum(xm * xm); return 1 - np.var(aw - k * xm) / np.var(aw), k
    best_d = max(((r2(np.roll(enc, L))[0], L * 5) for L in range(0, 11)))
    best_p = max(((r2(play(enc, h))[0], h) for h in np.arange(0, 21, 1.0)))
    best_pd = max(((r2(np.roll(play(enc, h), L))[0], h, L * 5) for h in np.arange(0, 16, 1.0) for L in range(0, 7)))
    # velocity-binned residual (zero lag): saturating -> play, linear in v -> delay / compliance
    am = band(enc, 1.5, 20); kk = np.sum(aw * am) / np.sum(am * am); b = am - aw / kk * 1.0
    v = np.gradient(am, DT); edges = [-2000, -500, -300, -150, -50, 50, 150, 300, 500, 2000]
    vb = [b[(v >= a) & (v < c)].mean() if np.sum((v >= a) & (v < c)) > 10 else np.nan for a, c in zip(edges[:-1], edges[1:])]
    print(f"run{n}: delay R2 {best_d[0]:.3f} @ {best_d[1]} ms | play R2 {best_p[0]:.3f} @ h={best_p[1]:.0f} cnt (gap {2*best_p[1]:.0f}) | "
          f"play+delay R2 {best_pd[0]:.3f} @ h={best_pd[1]:.0f}, {best_pd[2]} ms | zero-lag R2 {r2(enc)[0]:.3f}")
    print('   enc - dyn/k by encoder speed bin (cnt/s) ' + ' '.join(f'[{a},{c}):{x:+.1f}' for a, c, x in zip(edges[:-1], edges[1:], vb)))
