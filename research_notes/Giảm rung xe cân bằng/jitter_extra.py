# 6-10 Hz band origin, body "kick" events, drive-gain / balance trend.  python jitter_extra.py > out_jitter_extra.txt
from jitter_common import *
np.set_printoptions(linewidth=200, suppress=True)


def cycle_phase(p):
    pb = band(p, 1.5, 5); z = np.where((pb[:-1] < 0) & (pb[1:] >= 0))[0]
    ph = np.full(len(pb), np.nan)
    for a, b in zip(z[:-1], z[1:]): ph[a:b] = np.arange(b - a) / (b - a)
    return ph, z


print('=== A. Is the 6-10 Hz band a harmonic of the jitter cycle or independent? ===')
print('locked% = variance of the cycle-folded mean (36 bins) / total variance of the band-passed signal (100% = fully phase-locked)')
for n in NEW:
    g = recon(n); m = win(n, g); kd = P[n][1]
    rf = np.nan_to_num(g['rf'][m], nan=np.nanmean(g['rf'][m]))
    ph, z = cycle_phase(g['p'][m]); ok = ~np.isnan(ph); bins = np.floor(ph * 36)
    out = []
    for lab, x in (('pitch', g['p'][m]), ('rate_f', rf), ('duty', g['d'][m])):
        h = band(x, 6, 10); fm = np.array([h[bins == j].mean() for j in range(36)])
        rec = np.full(len(h), np.nan); rec[ok] = fm[bins[ok].astype(int)]
        out.append(f'{lab} sd {h.std():.3f} locked {100*np.nanvar(rec)/np.var(h[ok]):3.0f}%')
    # spectrum: share of 6-10 Hz power within +-0.4 Hz of 2f0, 3f0
    x = g['p'][m] - g['p'][m].mean(); f = np.fft.rfftfreq(len(x), DT); S = np.abs(np.fft.rfft(x * np.hanning(len(x))))**2
    f0 = 1 / period(g['p'][m]); hb = (f >= 6) & (f < 10)
    near = hb & ((abs(f - 2 * f0) < 0.4) | (abs(f - 3 * f0) < 0.4))
    fpk = f[hb][np.argmax(S[hb])]
    print(f'run{n}: ' + ' | '.join(out) + f' | f0 {f0:.2f} Hz, 6-10 Hz peak {fpk:.2f} Hz, power within 0.4 Hz of 2f0/3f0: {100*S[near].sum()/S[hb].sum():.0f}% '
          f'(band width share {100*near.sum()/hb.sum():.0f}%) | kd*rate_f 6-10 Hz rms {kd*band(rf,6,10).std():.0f} duty')

# r56 calm segments vs the rest (from jitter_analysis section 6), and r55 after the push
for n, segs, rng_ in (('56', [(2.02, 2.90), (4.61, 4.94), (6.45, 7.23)], (1, 8)), ('55', [(6.50, 7.33)], (6.2, 8))):
    g = recon(n); t = g['t']; m = (t >= rng_[0]) & (t < rng_[1])
    rf = np.nan_to_num(g['rf'], nan=0.0)
    hp, hr = band(g['p'][m], 6, 10), band(rf[m], 6, 10); tm = t[m]
    calm = np.zeros(len(tm), bool)
    for a, b in segs: calm |= (tm >= a) & (tm <= b)
    print(f'run{n} {rng_}: 6-10 Hz pitch sd calm {hp[calm].std():.3f} vs rest {hp[~calm].std():.3f} deg; rate_f sd calm {hr[calm].std():.1f} vs rest {hr[~calm].std():.1f} dps; '
          f'kd*rate_f 6-10 Hz calm {P[n][1]*hr[calm].std():.0f} vs rest {P[n][1]*hr[~calm].std():.0f} duty')

print('\n=== B. Short duty flips (new sign held < 20 ms): what triggers them ===')
for n in NEW:
    g = recon(n); m = win(n, g); kd = P[n][1]
    d = g['d'][m]; fl, s = flips(d); rfh = band(np.nan_to_num(g['rf'][m], nan=0.0), 6, 30) * kd
    short = np.array([not np.all(s[i:i + 4] == s[i]) for i in fl])
    hd = lambda idx: np.median(np.abs(rfh[idx]))
    print(f'run{n}: {short.sum()} of {len(fl)} flips are short; |kd*rate_f(6-30 Hz)| at short flips median {hd(fl[short]) if short.any() else float("nan"):.0f} '
          f'vs held flips {hd(fl[~short]):.0f} vs all samples {np.median(np.abs(rfh)):.0f} duty')

print('\n=== C. Body "kicks" (|d rate_f/dt| peak > 600 dps/s): timing vs duty flip and encoder motion ===')
print('Dr = rate_f change over -20..+30 ms around the peak; v_enc = encoder speed (mean wheel) at the peak; n_enc = encoder counts moved in the kick-causing direction')
print('since the encoder last reversed; dt_flip = ms since the duty flip whose sign causes the kick (kick dr>0 <-> duty<0)')
allk = []
for n in NEW:
    g = recon(n); m = win(n, g); idx0 = np.where(m)[0]
    rf = np.nan_to_num(g['rf'], nan=0.0); acc = np.gradient(rf, DT); d = g['d']; wd = g['wd'] / 2
    v = np.convolve(wd, np.ones(3) / 3, 'same') / DT
    fl, s = flips(d)
    pk = [i for i in idx0[5:-6] if abs(acc[i]) > 600 and abs(acc[i]) == np.max(np.abs(acc[i - 5:i + 6]))]
    K = []
    for i in pk:
        sg = -np.sign(acc[i])                       # kick dr>0 is caused by driving backward (duty<0): drive sign = -sign(acc)
        Dr = rf[i + 6] - rf[i - 4]
        prev = fl[fl <= i]; f_ok = [j for j in prev[::-1] if s[j] == sg]
        dtf = (i - f_ok[0]) * 5 if f_ok else np.nan
        k = i
        while k > 0 and np.sign(wd[k]) != -sg and i - k < 80: k -= 1   # back to the last sample moving against the drive
        nenc = sg * wd[k + 1:i + 1].sum()
        K.append((sg, Dr, v[i] * sg, nenc, dtf, d[i] * sg))
    K = np.array(K); allk.append(K)
    if not len(K): continue
    big = np.abs(K[:, 1]) > 8
    print(f'run{n}: {len(K)} kicks ({big.sum()} with |Dr|>8 dps); for those: |Dr| median {np.median(abs(K[big,1])):.1f} dps, v_enc (drive dir) median {np.median(K[big,2]):.0f} cnt/s, '
          f'n_enc median {np.median(K[big,3]):.0f} (p25 {np.percentile(K[big,3],25):.0f}, p75 {np.percentile(K[big,3],75):.0f}) counts, dt_flip median {np.nanmedian(K[big,4]):.0f} ms, duty (drive dir) median {np.median(K[big,5]):.0f}; '
          f'corr(|Dr|, v_enc) {np.corrcoef(abs(K[big,1]), K[big,2])[0,1]:.2f}, corr(|Dr|, duty) {np.corrcoef(abs(K[big,1]), K[big,5])[0,1]:.2f}')
K = np.vstack(allk); big = np.abs(K[:, 1]) > 8
c = np.polyfit(K[big, 2], np.abs(K[big, 1]), 1)
print(f'pooled: {big.sum()} kicks, |Dr| = {c[0]*100:.2f} dps per 100 cnt/s * v_enc {c[1]:+.1f}; rigid point-mass impulse estimate 100 cnt/s = 0.01 m/s -> 0.01/0.085 rad/s = 6.7 dps')

print('\n=== D. Drive gain / battery proxy: encoder speed vs duty while running (|duty|>250, same-sign speed) ===')
print('fit v_enc = a*(duty - sign*b) on samples 25 ms after duty (motor lag); a = counts/s per duty, b = apparent breakaway duty')
for n in NEW:
    g = recon(n); m = win(n, g); d = g['d']; v = np.convolve(g['wd'] / 2, np.ones(5) / 5, 'same') / DT
    L = 5; dd = d[:-L]; vv = v[L:]; mm = m[:-L] & (np.abs(dd) > 250) & (np.sign(vv) == np.sign(dd))
    X = np.c_[dd[mm], np.sign(dd[mm])]; cf, *_ = np.linalg.lstsq(X, vv[mm], rcond=None)
    print(f'run{n}: a {cf[0]:.3f} cnt/s per duty ({1/cf[0]:.2f} duty per cnt/s), b {-cf[1]/cf[0]:.0f} duty, n={mm.sum()}')

print('\n=== E. What grows the duty between a held duty flip and the next kick? (sign-normalised to the drive direction) ===')
print('terms of u: speed feedback = kff*speed - kp*sp_off (= Kv_tot-type positive velocity feedback from the motor-side encoder), pitch = kp*(pitch - setpoint), rate = kd*rate_f')
for n in NEW:
    g = recon(n); m = win(n, g); idx0 = np.where(m)[0]; kp, kd, sp, kv, ki, kff = P[n][:6]
    rf = np.nan_to_num(g['rf'], nan=0.0); acc = np.gradient(rf, DT); d = g['d']; fl, s = flips(d)
    pk = [i for i in idx0[5:-6] if abs(acc[i]) > 600 and abs(acc[i]) == np.max(np.abs(acc[i - 5:i + 6])) and abs(rf[i + 6] - rf[i - 4]) > 8]
    rows = []
    for i in pk:
        sg = -np.sign(acc[i]); prev = [j for j in fl[fl <= i][::-1] if s[j] == sg]
        if not prev or i - prev[0] > 60: continue
        j = prev[0]; k = i - 4                          # from the flip to just before the kick
        if k <= j: continue
        T = lambda x: sg * (x[k] - x[j])
        rows.append((T(d), T(kff * g['spd'] - kp * g['so_rc']), T(kp * (g['p'] - sp)), T(kd * rf), (k - j) * 5,
                     sg * g['wd'][j:k + 1].sum() / 2, T(g['p'])))
    R = np.array(rows); md = np.median(R, 0)
    print(f'run{n}: {len(R)} flip->kick intervals, median length {md[4]:.0f} ms: d(duty) {md[0]:+.0f} = speed fb {md[1]:+.0f} + pitch {md[2]:+.0f} + rate {md[3]:+.0f} '
          f'(medians); speed-fb share of sum {100*R[:,1].sum()/R[:,0].sum():.0f}%; encoder moved {md[5]:+.0f} counts, pitch moved {md[6]:+.2f} deg in the drive direction')

print('\n=== F. Historical low-jitter runs: one-sided duty? ===')
for n in ['45', '46', '48']:
    g = recon(n); m = win(n, g); d = g['d'][m]
    print(f"run{n} {P[n]}: mean duty {d.mean():+.0f}, frac duty>0 {(d > 0).mean():.2f}, mean |duty| {abs(d).mean():.0f}, "
          f"mean encoder speed {(g['wd'][m] / 2 / DT).mean():+.0f} cnt/s, mean sp_off {g['so_rc'][m].mean():+.2f}, mean err {g['err'][m].mean():+.2f}")
