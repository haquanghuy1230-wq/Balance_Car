# Per-run metrics + plots for tuning-report.md (hex logs 42a-73: 1600 x 5 ms from arming).
# usage: python analyse_runs.py   -> runs_table.csv, out_analyse.txt (stdout), plot_<run>.png
# Controller replay follows Src/balance.c; rate_f is recovered from the logged duty (as in
# ../Giảm rung xe cân bằng/jitter_common.py) because the log does not store it.
import os, struct, csv, numpy as np
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.join(HERE, '..', 'Thông số đứng yên xe cân bằng', 'data')
DT, DUTY_MAX, CNT_MM = 0.005, 2160, 0.1   # 1 count ~ 0.1 mm at the ground (2050 counts / ~205 mm)
# run: kp, kd, setpoint, kv, ki, kff, sp_lim, deadband, rate_alpha, speed_alpha  (from user run notes / RAM writes)
B = dict(kp=200, kd=16, sp=-0.58, kv=.0020, ki=.0015, kff=.8, lim=5, db=100, ra=.44, sa=.2, dr=0)
def mk(**k): d = dict(B); d.update(k); return d
P = {'42a': mk(kd=14, sp=1.9, kv=.0053, ki=0, kff=0), '43': mk(kd=18, sp=1.9, kv=.0053, ki=0, kff=0),
     '44': mk(kd=18, sp=1.9, kv=.0022, ki=0), '45': mk(kd=18, sp=1.3, kv=.0022, ki=0), '46': mk(kd=18, sp=.65, kv=.0022, ki=0),
     '47': mk(kd=14, sp=.65, kv=.0022, ki=0), '48': mk(kd=14, sp=.65, kv=.0022, ki=.0005), '49': mk(kd=14, sp=.65, kv=.0022),
     '50': mk(kd=14, sp=.65, kv=.0022), '51': mk(kd=14, sp=.2, kv=.0022), '52': mk(kp=150, kd=12, sp=0, kv=0, ki=0, kff=0),
     '54': mk(kd=14, kv=.0022), '55': mk(kv=.0022), '56': mk(), '57': mk(kv=.0018), '58': mk(), '59': mk(),
     '60': mk(kd=17), '61b': mk(kff=.75), '62': mk(ra=1.0), '63': mk(sa=.15), '64': mk(db=80), '65': mk(db=80),
     '66': mk(), '67': mk(), '68': mk(sp=-0.10), '69': mk(), '70': mk(dr=30), '71': mk(dr=30), '72': mk(dr=100), '73': mk(dr=100)}
NOTE = {'55': 'user pushed at 5.7 s', '57': 'armed at +4.8 deg', '63': 'armed at -2.1 deg', '65': 'armed at +1.6 deg',
        '43': 'fell forward', '66': 'user pushed several times', '68': 'setpoint test', '52': 'PD only, growing swings'}
STEADY_FROM = 2.0   # s after arming; earlier = transient


def load(n):
    b = bytes(int(x, 16) for x in open(os.path.join(D, f'run{n}.hex')).read().split())
    r = np.array([struct.unpack('<hhbbBb', b[i*8:i*8+8]) for i in range(1600)], float)
    return dict(t=np.arange(1600)*DT, p=r[:, 0]/100, d=r[:, 1], dl=r[:, 2], dr=r[:, 3], st=r[:, 4], so=r[:, 5]/10)


def replay(g, c):
    """speed, travel, sp_off exactly as balance.c (state reset at arming = sample 0), then the terms of u."""
    n = len(g['t']); wd = g['dl'] + g['dr']; spd = np.zeros(n); trav = np.zeros(n); so = np.zeros(n); s = t = 0.0
    for i in range(n):
        s += c['sa'] * (0.5 * wd[i] / DT - s)
        if c['ki']: t = np.clip(t + s * DT, -c['lim'] / c['ki'], c['lim'] / c['ki'])
        spd[i], trav[i] = s, t
        so[i] = np.clip(-(c['kv'] * s + c['ki'] * t), -c['lim'], c['lim'])
    e0 = g['p'] - c['sp']; err = e0 - so; d = g['d']
    ul = np.where(d > 0, d - c['db'] + .5, np.where(d < 0, d + c['db'] - .5, 0.))     # undo deadband + truncation
    if c['dr']:  # soft deadband: |d| = |u| * (1 + db/dr) while |u| < dr
        soft = np.abs(d) < c['dr'] + c['db']
        ul = np.where(soft, np.sign(d) * (np.abs(d) + .5) / (1 + c['db'] / c['dr']), ul)
    Dterm = ul - c['kp'] * err - c['kff'] * spd                                          # = kd * rate_f
    Dterm[(d == 0) | (np.abs(d) >= DUTY_MAX)] = np.nan                                   # not recoverable there
    clamp = np.abs(-(c['kv'] * spd + c['ki'] * trav)) > c['lim']
    return dict(spd=spd, trav=trav, so=so, err=err, P=c['kp'] * e0, Vk=c['kp'] * c['kv'] * spd,
                I=c['kp'] * c['ki'] * trav, Pso=-c['kp'] * so, FF=c['kff'] * spd, Dt=Dterm, clamp=clamp)


def dom_freq(x, lo=0.2, hi=20):
    if len(x) < 200: return np.nan
    i = np.arange(len(x)); x = x - np.polyval(np.polyfit(i, x, 1), i)
    f = np.fft.rfftfreq(len(x), DT); a = np.abs(np.fft.rfft(x * np.hanning(len(x)))); m = (f >= lo) & (f <= hi)
    return f[m][np.argmax(a[m])]


def metrics(n):
    g, c = load(n), P[n]; armed = np.where(g['st'] == 1)[0]; end = armed[-1] + 1
    st_after = int(g['st'][end]) if end < 1600 else 1
    for k in g: g[k] = g[k][:end]
    r = replay(g, c); t, p, d = g['t'], g['p'], g['d']
    pos = np.cumsum((g['dl'] + g['dr']) / 2)
    ss = t >= STEADY_FROM; ps = p[ss] if ss.sum() > 200 else p
    m_ss = ps.mean(); sd = ps.std()
    amp = (np.percentile(ps, 95) - np.percentile(ps, 5)) / 2
    tr = t < STEADY_FROM
    over = np.max(np.abs(p[tr] - m_ss))                                   # peak deviation in the first 2 s
    # angle settling: first time after which the 0.5 s rolling sd of pitch stays below 1 deg (nan = never)
    k = 100; rs = np.array([p[max(0, i - k):i + 1].std() for i in range(len(p))]); bad = rs > 1.0
    t_set_ang = (t[np.where(bad)[0][-1]] + DT if bad.any() else 0.0) if not bad[-1] else np.nan
    ref = np.median(pos[t >= t[-1] - 3]) if t[-1] > 3 else pos[-1]; outp = np.abs(pos - ref) > 50
    t_set_pos = t[np.where(outp)[0][-1]] + DT if outp.any() else 0.0
    s = np.sign(d); s[s == 0] = np.nan
    fl = np.nansum(np.abs(np.diff(s[ss])) > 0) / (ss.sum() * DT) if ss.sum() > 1 else np.nan
    return dict(run=n, **{k: c[k] for k in ('kp', 'kd', 'sp', 'kv', 'ki', 'kff', 'db', 'dr', 'ra', 'sa')},
                Kv_tot=c['kp'] * c['kv'] + c['kff'], armed_s=end * DT,
                end=('fell (TRIPPED)' if st_after == 2 else 'disarmed by user' if st_after == 0 else 'still armed at log end'),
                e0=p[0] - c['sp'], mean_pitch=m_ss, pitch_sd=sd, amp=amp, freq=dom_freq(ps), overshoot=over,
                t_set_ang=t_set_ang, t_set_pos=t_set_pos, drift_max_mm=np.max(np.abs(pos)) * CNT_MM,
                final_mm=pos[-1] * CNT_MM, sat_frac=np.mean(np.abs(d) >= DUTY_MAX), duty_max=np.max(np.abs(d)),
                duty_rms=np.sqrt(np.mean(d[ss]**2)) if ss.any() else np.nan, flips=fl,
                so_clamp=np.mean(r['clamp']), so_mean=np.mean(r['so'][ss]) if ss.any() else np.nan,
                stable_end=t[-1] >= 7.9 and st_after != 2, note=NOTE.get(n, '')), g, r


def score(m):  # lower = better: falls last, then growing/large swings, then jitter + drift
    if m['end'].startswith('fell'): return 100 + (8 - m['armed_s'])
    return m['pitch_sd'] + m['drift_max_mm'] / 100 + 2 * m['sat_frac']


def plot(n, m, g, r, fn):
    c = P[n]; t = g['t']
    fig, ax = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    ax[0].plot(t, g['p'], lw=.8, label='pitch')
    ax[0].plot(t, c['sp'] + r['so'], lw=.8, label='setpoint + sp_off (effective)')
    ax[0].axhline(c['sp'], color='k', lw=.6, ls='--', label=f"setpoint {c['sp']}")
    ax[0].set_ylabel('deg'); ax[0].legend(loc='upper right', fontsize=8)
    ax[0].set_title(f"run {n}: kp {c['kp']} kd {c['kd']} sp {c['sp']} kv {c['kv']} ki {c['ki']} kff {c['kff']} db {c['db']}"
                    f" -> {m['end']}, pitch sd {m['pitch_sd']:.2f} deg")
    ax[1].plot(t, r['P'], lw=.7, label='P: kp*(pitch - setpoint)')
    ax[1].plot(t, r['Dt'], lw=.7, label='D: kd*rate_f (recovered)')
    ax[1].set_ylabel('duty'); ax[1].legend(loc='upper right', fontsize=8)
    ax[2].plot(t, r['Vk'], lw=.7, label='speed P: kp*kv*speed')
    ax[2].plot(t, r['I'], lw=.7, label='I (position): kp*ki*travel')
    ax[2].plot(t, r['FF'], lw=.7, label='kff*speed')
    if r['clamp'].any(): ax[2].fill_between(t, 0, 1, where=r['clamp'], transform=ax[2].get_xaxis_transform(),
                                           color='r', alpha=.15, label='sp_off clamped at sp_lim')
    ax[2].set_ylabel('duty'); ax[2].legend(loc='upper right', fontsize=8)
    ax[3].plot(t, g['d'], lw=.7, label='PWM duty applied (full scale 3600)')
    ax[3].axhline(DUTY_MAX, color='r', lw=.6, ls='--', label='limit +-2160 (60 %)'); ax[3].axhline(-DUTY_MAX, color='r', lw=.6, ls='--')
    ax[3].set_ylabel('duty'); ax[3].set_xlabel('time since arming (s)'); ax[3].legend(loc='upper right', fontsize=8)
    for a in ax: a.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(fn, dpi=110); plt.close(fig)


if __name__ == '__main__':
    # self-check: replayed sp_off must match the logged (0.1 deg truncated) value
    for n in ('56', '64'):
        m, g, r = metrics(n); assert np.max(np.abs(np.trunc(r['so'] * 10) / 10 - g['so'])) <= 0.11, n
    rows = [metrics(n) for n in P]; ms = [x[0] for x in rows]
    ranked = sorted(ms, key=score)
    for i, m in enumerate(ranked, 1): m['rank'] = i
    keys = ['rank', 'run', 'kp', 'kd', 'sp', 'kv', 'ki', 'kff', 'db', 'dr', 'ra', 'sa', 'Kv_tot', 'armed_s', 'end', 'e0', 'mean_pitch',
            'pitch_sd', 'amp', 'freq', 'overshoot', 't_set_ang', 't_set_pos', 'drift_max_mm', 'final_mm', 'sat_frac', 'duty_max',
            'duty_rms', 'flips', 'so_clamp', 'so_mean', 'note']
    with open(os.path.join(HERE, 'runs_table.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, keys, extrasaction='ignore'); w.writeheader(); [w.writerow(m) for m in ranked]
    for m in ranked:
        print(f"#{m['rank']:2d} r{m['run']:>3} kd{m['kd']:>3} sp{m['sp']:+.2f} kv{m['kv']:.4f} ki{m['ki']:.4f} kff{m['kff']:.2f} db{m['db']:>3} "
              f"ra{m['ra']:.2f} sa{m['sa']:.2f} | {m['armed_s']:.2f}s {m['end']:<22} e0{m['e0']:+.2f} | sd {m['pitch_sd']:.2f} amp {m['amp']:.2f} "
              f"f {m['freq']:.2f}Hz | over {m['overshoot']:.2f} tsetA {m['t_set_ang']:.2f} tsetP {m['t_set_pos']:.2f} | drift {m['drift_max_mm']:.0f}mm "
              f"final {m['final_mm']:+.0f}mm | sat {100*m['sat_frac']:.1f}% max {m['duty_max']:.0f} rms {m['duty_rms']:.0f} flips {m['flips']:.1f} "
              f"clampSO {100*m['so_clamp']:.0f}% {m['note']}")
    best, worst = ranked[0]['run'], ranked[-1]['run']
    for n in (best, worst):
        m, g, r = metrics(n); plot(n, m, g, r, os.path.join(HERE, f'plot_run{n}.png'))
    print('best', best, 'worst', worst)
