# Shared loader + exact firmware-state reconstruction for runs 42a-59 (hex logs, 1600 x 5 ms from arming).
# Reuses load_hex/period/P from ../Cấu hình tốt nhất và bộ lọc/run_review.py.
import os, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
RR = os.path.join(HERE, '..', 'Cấu hình tốt nhất và bộ lọc', 'run_review.py')
exec(open(RR, encoding='utf-8').read().split("\ndef hex_metrics")[0])   # -> load_hex, period, P, D
# kp, kd, setpoint, kv, ki, kff, sp_lim, deadband
P.update({'54': (200, 14, -0.58, .0022, .0015, .8, 5, 100), '55': (200, 16, -0.58, .0022, .0015, .8, 5, 100),
          '56': (200, 16, -0.58, .0020, .0015, .8, 5, 100), '57': (200, 16, -0.58, .0018, .0015, .8, 5, 100),
          '58': (200, 16, -0.58, .0020, .0015, .8, 5, 100), '59': (200, 16, -0.58, .0020, .0015, .8, 5, 100)})
# analysis window (s) per run: r55 pushed at ~5.7 s, r57 armed at +4.8 deg
WIN = {'55': (1, 5.5)}
RUNS = ['42a', '43', '44', '45', '46', '47', '48', '49', '50', '51', '52', '54', '55', '56', '57', '58', '59']
NEW = ['54', '55', '56', '57', '58', '59']
DT = 0.005; CPD = 2050 / 360.0   # encoder counts per degree of wheel-vs-body rotation (5.69)


def recon(n):
    """Replay balance.c on the log: speed, travel, sp_off, err, u_lin and the D-filtered gyro rate rate_f
    recovered from the logged duty (u = kp*err + kd*rate_f + kff*speed, +-deadband, int truncation)."""
    g = load_hex(n); kp, kd, sp, kv, ki, kff, lim, db = P[n]
    end = np.where(g['st'] == 1)[0][-1] + 1
    for k in g: g[k] = g[k][:end]
    wd = g['dl'] + g['dr']
    spd = np.zeros(end); trav = np.zeros(end); so = np.zeros(end)
    s = t = 0.0
    for i in range(end):           # state reset at arming = sample 0 of the log
        s += 0.2 * (0.5 * wd[i] / DT - s)
        if ki: t = np.clip(t + s * DT, -lim / ki, lim / ki)
        spd[i], trav[i] = s, t
        so[i] = np.clip(-(kv * s + ki * t), -lim, lim)
    err = g['p'] - sp - so
    d = g['d']; ul = np.where(d > 0, d - db + 0.5, np.where(d < 0, d + db - 0.5, 0.0))  # +-0.5: truncation midpoint
    rf = (ul - kp * err - kff * spd) / kd
    rf[(d == 0) | (np.abs(d) >= 2160)] = np.nan
    pos = np.cumsum(wd / 2)                         # counts, motor shaft vs body (encoder)
    xg = pos + CPD * (g['p'] - g['p'][0])           # wheel-on-ground position if the gear were rigid
    g.update(spd=spd, trav=trav, so_rc=so, err=err, ul=ul, rf=rf, pos=pos, xg=xg, wd=wd, end=end)
    return g


def win(n, g):
    a, b = WIN.get(n, (1, 8)); t = g['t']
    return (t >= a) & (t < b)


def band(x, lo, hi, dt=DT):
    x = x - x.mean(); F = np.fft.rfft(x); f = np.fft.rfftfreq(len(x), dt)
    return np.fft.irfft(np.where((f >= lo) & (f < hi), F, 0), len(x))


def flips(d):  # indices i where duty sign changes between i-1 and i (zero samples carry the previous sign)
    s = np.sign(d).copy()
    for i in range(1, len(s)):
        if s[i] == 0: s[i] = s[i - 1]
    return np.where(s[1:] * s[:-1] < 0)[0] + 1, s


if __name__ == '__main__':  # self-check: recon reproduces logged sp_off and a rate consistent with d(pitch)/dt
    for n in NEW:
        g = recon(n); m = win(n, g)
        e_so = np.max(np.abs(np.trunc(g['so_rc'] * 10) / 10 - g['so']))
        dp = np.gradient(g['p'], DT); r = g['rf']; ok = m & ~np.isnan(r)
        c = np.corrcoef(band(np.nan_to_num(r), 0.5, 20)[ok], band(dp, 0.5, 20)[ok])[0, 1]
        print(f'run{n}: max|sp_off recon - log| {e_so:.2f} deg; corr(rate_f recon, dpitch/dt) {c:.3f}; '
              f'rms rate_f {np.nanstd(r[m]):.1f} dps vs dpitch/dt {np.std(dp[m]):.1f}')
        assert e_so <= 0.11
