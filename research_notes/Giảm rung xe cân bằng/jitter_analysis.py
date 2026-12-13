# Mechanism of the ~0.33 s standstill jitter from logs 42a-59.  python jitter_analysis.py > out_jitter_analysis.txt
from jitter_common import *
np.set_printoptions(linewidth=200, suppress=True)


print('=== 1. Per-run summary (window 1-8 s or to trip; r55 1-5.5 s) ===')
print('run  kp kd   kv     kff Kv_tot kd_eff | sd   sd1.5-5 sd6-10 period | duty rms  flips/s flips/cyc |d|<=200% | wheel rms cnt/s  pos range')
rows = {}
for n in RUNS:
    g = recon(n); m = win(n, g)
    if m.sum() < 400: print(f'run{n}: too short ({m.sum()*DT:.1f} s)'); continue
    kp, kd, sp, kv, ki, kff = P[n][:6]; kvt = kp * kv + kff
    p = g['p'][m]; d = g['d'][m]; T = m.sum() * DT
    per = period(p); fl, _ = flips(d)
    r = dict(sd=p.std(), lo=band(p, 1.5, 5).std(), hi=band(p, 6, 10).std(), per=per, drms=np.sqrt(np.mean(d**2)),
             fps=len(fl) / T, fpc=len(fl) / T * per, small=np.mean(np.abs(d) <= 200) * 100,
             wrms=np.std(g['wd'][m] / 2 / DT), pr=np.ptp(g['pos'][m]), kvt=kvt, kde=kd - CPD * kvt)
    rows[n] = r
    print(f"{n:>3} {kp:3.0f} {kd:2.0f} {kv:.4f} {kff:.1f} {kvt:5.2f} {r['kde']:6.1f} | {r['sd']:.2f} {r['lo']:.2f}    {r['hi']:.3f}  {per:.3f}  | "
          f"{r['drms']:5.0f}   {r['fps']:5.1f}  {r['fpc']:5.2f}    {r['small']:4.0f}    | {r['wrms']:6.0f}  {r['pr']:6.0f}")

print('\n=== 2. Duty decomposition: u = sgn*db + kp*err + kd*rate_f + kff*speed (std of each term, duty units) ===')
print('run  | total  db-step  kp*err (kp*pitch, -kp*sp_off)  kd*rate_f  kff*speed | in 1.5-5 Hz: kp*err kd*rf kff*spd total | 6-10 Hz: kp*err kd*rf kff*spd total')
for n in NEW:
    g = recon(n); m = win(n, g) & ~np.isnan(g['rf'])
    kp, kd, sp, kv, ki, kff, lim, db = P[n]
    T = dict(step=db * np.sign(g['d']), pe=kp * g['err'], pp=kp * g['p'], ps=-kp * g['so_rc'], rd=kd * g['rf'], sf=kff * g['spd'])
    s = {k: v[m].std() for k, v in T.items()}
    bl = lambda lo, hi: [band(T[k][m], lo, hi).std() for k in ('pe', 'rd', 'sf')] + [band(g['d'][m], lo, hi).std()]
    a, b = bl(1.5, 5), bl(6, 10)
    print(f"{n} | {g['d'][m].std():5.0f} {s['step']:5.0f}  {s['pe']:5.0f} ({s['pp']:4.0f}, {s['ps']:4.0f})            {s['rd']:5.0f}     {s['sf']:5.0f}   |"
          f"  {a[0]:5.0f} {a[1]:5.0f} {a[2]:5.0f} {a[3]:5.0f}            | {b[0]:5.0f} {b[1]:5.0f} {b[2]:5.0f} {b[3]:5.0f}")

print('\n=== 3. Phase-folded jitter cycle (cycles = upward zero crossings of 1.5-5 Hz band-passed pitch), 12 bins ===')
print('phase 0 = band-passed pitch crossing zero upward (pitch rising through its mean); bin = 30 deg of cycle')
for n in NEW:
    g = recon(n); m = win(n, g); idx = np.where(m)[0]
    kp, kd, sp, kv, ki, kff, lim, db = P[n]
    pb = band(g['p'][m], 1.5, 5)
    z = np.where((pb[:-1] < 0) & (pb[1:] >= 0))[0]
    ph = np.full(len(pb), np.nan)
    for a, b in zip(z[:-1], z[1:]): ph[a:b] = (np.arange(b - a)) / (b - a)
    per_c = np.diff(z) * DT
    fl, s = flips(g['d'][m])
    fpc = [np.sum((fl >= a) & (fl < b)) for a, b in zip(z[:-1], z[1:])]
    print(f"run{n}: {len(z)-1} cycles, period mean {per_c.mean():.3f} sd {per_c.std():.3f} s; duty flips per cycle: "
          f"{dict(zip(*np.unique(fpc, return_counts=True)))}")
    q = {'pitch-mean': g['p'][m] - g['p'][m].mean(), 'rate_f': g['rf'][m], 'duty': g['d'][m], 'enc spd': g['wd'][m] / 2 / DT,
         'grnd spd': np.gradient(g['xg'][m], DT), 'sp_off': g['so_rc'][m], 'kp*err': kp * g['err'][m], 'kd*rf': kd * g['rf'][m],
         'kff*spd': kff * g['spd'][m], 'P(d>0)': (g['d'][m] > 0).astype(float), '|d|<=200': (np.abs(g['d'][m]) <= 200).astype(float)}
    bins = np.floor(ph * 12)
    for k, v in q.items():
        print(f'   {k:>9}: ' + ' '.join(f'{np.nanmean(v[bins == j]):7.2f}' for j in range(12)))
    # cross-spectral phase at the jitter frequency (duty, encoder speed, ground speed vs pitch)
    f0 = 1 / period(g['p'][m]); w = np.hanning(len(pb)); f = np.fft.rfftfreq(len(pb), DT); j = np.argmin(abs(f - f0))
    X = lambda x: np.fft.rfft((np.nan_to_num(x) - np.nanmean(x)) * w)[j - 1:j + 2].sum()
    Pp = X(g['p'][m])
    for k in ('duty', 'enc spd', 'grnd spd', 'rate_f'):
        Z = X(q[k]); print(f'   phase {k} vs pitch at {f0:.2f} Hz: {np.degrees(np.angle(Z / Pp)):+.0f} deg, |{k}|/|pitch| {abs(Z)/abs(Pp):.0f} per deg')

print('\n=== 4. Duty sign flips: event-averaged response (sign-normalised so the NEW duty sign is +) ===')
print('lag ms:', ' '.join(f'{x:6d}' for x in range(-30, 105, 5)))
LAT = {}
for n in NEW:
    g = recon(n); m = win(n, g); i0 = np.where(m)[0][0]
    d = g['d'][m]; fl, s = flips(d); wd = g['wd'][m]; rf = g['rf'][m]; acc = np.gradient(np.nan_to_num(rf), DT)
    hold = np.array([np.all(s[i:i + 4] == s[i]) for i in fl])           # new sign held >= 20 ms
    ev = fl[hold & (fl > 6) & (fl < len(d) - 21)]
    lags = np.arange(-6, 21)
    A = lambda x: np.array([np.nanmean(s[ev] * x[ev + L]) for L in lags])
    print(f'run{n}: {len(fl)} flips, {len(ev)} held >=20 ms ({100*len(ev)/len(fl):.0f}%)')
    for k, x in (('duty', d), ('enc cnt/5ms', wd / 2), ('rate_f dps', rf), ('acc dps/s', acc)):
        print(f'   {k:>11}: ' + ' '.join(f'{v:6.1f}' if abs(v) < 1000 else f'{v:6.0f}' for v in A(x)))
    # per-event latency: first sample (from the flip) with encoder motion in the new direction (>=1 count summed L+R)
    lat, pre, trav_cnt = [], [], []
    for i in ev:
        k = np.where(s[i] * wd[i:i + 40] >= 1)[0]
        lat.append(k[0] * 5 if len(k) else np.nan); pre.append(s[i] * wd[i - 2:i].sum() / 2)
    lat = np.array(lat); pre = np.array(pre); LAT[n] = lat
    mv = pre < -0.5   # encoder was moving AGAINST the new direction before the flip
    print(f'   latency to first encoder count in new dir: median {np.nanmedian(lat):.0f} ms, p25/p75 {np.nanpercentile(lat,25):.0f}/{np.nanpercentile(lat,75):.0f} ms;'
          f' if previously moving against: {np.nanmedian(lat[mv]):.0f} ms (n={mv.sum()}), else {np.nanmedian(lat[~mv]):.0f} ms (n={(~mv).sum()})')

print('\n=== 5. Body response to duty: regression acc(k) = c0 + c1*pitch + c2*duty(k-L) + c3*enc_speed(k) (window, all samples) ===')
for n in NEW:
    g = recon(n); m = win(n, g)
    rf = g['rf']; acc = np.gradient(np.nan_to_num(rf), DT); d = g['d']; v = g['wd'] / 2 / DT; p = g['p']
    res = []
    for L in range(0, 9):
        k = np.where(m)[0]; k = k[(k >= L)]; ok = ~np.isnan(rf[k])
        k = k[ok]
        X = np.c_[np.ones(len(k)), p[k], d[k - L], v[k]]
        c, *_ = np.linalg.lstsq(X, acc[k], rcond=None)
        r2 = 1 - np.var(acc[k] - X @ c) / np.var(acc[k]); res.append((L, r2, c))
    Lb = max(res, key=lambda x: x[1])
    print(f'run{n}: R2 by lag ' + ' '.join(f'{L*5}ms:{r2:.2f}' for L, r2, c in res) +
          f' | best {Lb[0]*5} ms: c1 {Lb[2][1]:+.0f} dps/s per deg, c2 {Lb[2][2]:+.3f} dps/s per duty, c3 {Lb[2][3]:+.3f}')
    # same fit split by time since the last held flip: does duty act on the body right after a reversal?
    fl, s = flips(d); last = np.full(len(d), 999.)
    j = 0
    for i in range(len(d)):
        while j < len(fl) and fl[j] <= i: j += 1
        if j: last[i] = (i - fl[j - 1]) * 5
    L = Lb[0]
    for lo, hi in ((0, 25), (25, 50), (50, 100), (100, 999)):
        k = np.where(m & (last - L * 5 >= lo) & (last - L * 5 < hi))[0]; k = k[(k >= L) & ~np.isnan(rf[k])]
        X = np.c_[np.ones(len(k)), p[k], d[k - L], v[k]]; c, *_ = np.linalg.lstsq(X, acc[k], rcond=None)
        print(f'      {lo:3d}-{hi:3d} ms after flip (n={len(k):4d}): c2 duty gain {c[2]:+.3f}, c3 {c[3]:+.3f}')

print('\n=== 6. Calm windows (>=0.3 s where |duty|<=250 and no duty sign flip) vs the rest ===')
for n in NEW + ['55p']:
    nn = n[:2]; g = recon(nn)
    m = (g['t'] >= 6.2) & (g['t'] < 8) if n == '55p' else win(nn, g)
    d = g['d']; fl, s = flips(d); calm = np.zeros(len(d), bool)
    ok = (np.abs(d) <= 250)
    i = 0
    while i < len(d):
        j = i
        while j < len(d) and ok[j] and s[j] == s[i]: j += 1
        if j - i >= 60: calm[i:j] = True
        i = max(j, i + 1)
    cm, rm = m & calm, m & ~calm
    segs = np.where(np.diff(np.r_[0, cm.astype(int), 0]))[0].reshape(-1, 2)
    lab = 'run55 after push 6.2-8 s' if n == '55p' else f'run{n}'
    print(f'{lab}: calm {cm.sum()*DT:.2f} s of {m.sum()*DT:.1f} s in {len(segs)} segs ' + ' '.join(f'[{g["t"][a]:.2f}-{g["t"][b-1]:.2f}]' for a, b in segs))
    for lab2, mm in (('calm', cm), ('rest', rm)):
        if mm.sum() == 0: continue
        print(f'   {lab2}: pitch {g["p"][mm].mean():+.2f} (sd {g["p"][mm].std():.2f}) sp_off {g["so_rc"][mm].mean():+.3f} err {g["err"][mm].mean():+.2f} '
              f'duty {d[mm].mean():+5.0f} |duty| {np.abs(d[mm]).mean():4.0f} speed {g["spd"][mm].mean():+5.0f} |enc spd| {np.abs(g["wd"][mm]/2/DT).mean():4.0f} '
              f'travel {g["trav"][mm].mean():+6.0f} kd*rf sd {np.nanstd(P[nn][1]*g["rf"][mm]):4.0f} pos {g["pos"][mm].mean():+5.0f}')
    for a, b in segs:   # what happens at the end of each calm segment
        e = b
        print(f'      seg {g["t"][a]:.2f}-{g["t"][b-1]:.2f}: duty sign {s[a]:+.0f}, mean duty {d[a:b].mean():+.0f}, err {g["err"][a:b].mean():+.2f}->{g["err"][b-1]:+.2f}, '
              f'rate_f end {g["rf"][b-1]:+.1f}, enc counts in seg {g["wd"][a:b].sum()/2:+.0f}, pitch drift {g["p"][b-1]-g["p"][a]:+.2f}, '
              f'exit duty {d[min(e,len(d)-1)]:+.0f}')

print('\n=== 7. Session trend r54 -> r59 (window), balance point proxies ===')
print('run  mean pitch  mean err  mean duty  mean sp_off  mean travel  final pos  mean p over |d|<=200  pitch at mean-duty=0 (fit)')
for n in NEW:
    g = recon(n); m = win(n, g); d = g['d']
    c = np.polyfit(d[m], g['p'][m], 1)
    sm = m & (np.abs(d) <= 200)
    print(f"{n}   {g['p'][m].mean():+.3f}     {g['err'][m].mean():+.3f}    {d[m].mean():+6.1f}     {g['so_rc'][m].mean():+.3f}      {g['trav'][m].mean():+7.0f}     "
          f"{g['pos'][-1]:+5.0f}      {g['p'][sm].mean():+.3f}                {c[1]:+.3f}")
