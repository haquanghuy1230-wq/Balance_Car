# Standstill metrics for runs 31-52. .hex (42a-52, 8 s from arming, 5 ms) -> full metrics; .txt (31-41) -> window-level metrics.
# usage: python run_review.py   (reads ../Thông số đứng yên xe cân bằng/data)
import struct, re, os
import numpy as np
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Thông số đứng yên xe cân bằng', 'data')
# kp, kd, setpoint, kv, ki, kff, sp_lim, deadband (user run notes)
P = {'31': (150, 12, 3.2, 0, 0, 0, 3, 100), '32': (150, 12, 2.4, 0, 0, 0, 3, 100), '33': (150, 12, 2.4, .003, 0, 0, 5, 100),
     '34': (150, 12, 1.9, .003, 0, 0, 5, 100), '35': (200, 12, 1.9, .003, 0, 0, 5, 100), '36': (200, 12, 1.9, .006, 0, 0, 5, 100),
     '37': (200, 12, 1.9, .008, 0, 0, 5, 100), '38': (200, 12, 1.9, .007, 0, 0, 5, 100), '39': (200, 14, 1.9, .007, 0, 0, 5, 100),
     '40': (200, 14, 1.9, .0053, 0, 0, 5, 100), '41': (200, 14, 1.9, .0053, 0, 0, 5, 50), '42a': (200, 14, 1.9, .0053, 0, 0, 5, 100),
     '43': (200, 18, 1.9, .0053, 0, 0, 5, 100), '44': (200, 18, 1.9, .0022, 0, .8, 5, 100), '45': (200, 18, 1.3, .0022, 0, .8, 5, 100),
     '46': (200, 18, .65, .0022, 0, .8, 5, 100), '47': (200, 14, .65, .0022, 0, .8, 5, 100), '48': (200, 14, .65, .0022, .0005, .8, 5, 100),
     '49': (200, 14, .65, .0022, .0015, .8, 5, 100), '50': (200, 14, .65, .0022, .0015, .8, 5, 100), '51': (200, 14, .2, .0022, .0015, .8, 5, 100),
     '52': (150, 12, 0.0, 0, 0, 0, 5, 100)}
SETTLE_BAND = 50  # counts (5 mm): position must stay within this of the final-3-s median


def load_hex(n):
    b = bytes(int(x, 16) for x in open(os.path.join(D, f'run{n}.hex')).read().split())
    r = np.array([struct.unpack('<hhbbBb', b[i*8:i*8+8]) for i in range(1600)], dtype=float)
    return dict(t=np.arange(1600)*0.005, p=r[:, 0]/100, d=r[:, 1], dl=r[:, 2], dr=r[:, 3], st=r[:, 4], so=r[:, 5]/10)


def period(x, dt=0.005):  # dominant period (s) of detrended x, 1.2-20 Hz band, via FFT peak
    if len(x) < 200: return float('nan')
    x = x - np.polyval(np.polyfit(np.arange(len(x)), x, 1), np.arange(len(x)))
    f = np.fft.rfftfreq(len(x), dt); a = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    m = (f > 1.2) & (f < 20)
    return 1 / f[m][np.argmax(a[m])]


def hex_metrics(n):
    g = load_hex(n); kp, kd, sp = P[n][:3]
    alive = np.where(g['st'] == 1)[0]; end = alive[-1] + 1        # stop at trip
    t, p, d, so = g['t'][:end], g['p'][:end], g['d'][:end], g['so'][:end]
    pos = np.cumsum((g['dl'][:end] + g['dr'][:end]) / 2)          # counts from arming, + = forward
    v = np.convolve((g['dl'][:end] + g['dr'][:end]) / 2 * 200, np.ones(100)/100, 'same')  # 0.5 s mean speed
    ref = np.median(pos[t >= t[-1] - 3])
    out = np.abs(pos - ref) > SETTLE_BAND
    ks = (np.where(out)[0][-1] + 1) if out.any() else 0
    ts = t[ks] if ks < end else float('nan')
    S = slice(ks, end); settled_s = t[-1] - t[ks] if ks < end else 0
    peak = pos[np.argmax(np.abs(pos[:ks+1]))] if ks > 0 else 0.0
    r = dict(run=n, trip=end < 1600, t_end=t[-1], t_settle=ts, settled_s=settled_s, drift_at_settle=pos[ks] if ks < end else pos[-1],
             peak_drift=peak, final_pos=pos[-1], vmax=np.max(np.abs(v)))
    if settled_s >= 1.0:
        ps, ds = p[S], d[S]
        r.update(pos_pp=np.ptp(pos[S]), pitch_pp=np.ptp(ps), pitch_p90=np.percentile(ps, 95) - np.percentile(ps, 5),
                 pitch_mean=ps.mean(), pitch_sd=ps.std(), period=period(ps), duty_pp=np.ptp(ds),
                 duty_p90=np.percentile(ds, 95) - np.percentile(ds, 5), duty_rms=np.sqrt(np.mean(ds**2)),
                 so_mean=so[S].mean(), so_pp=np.ptp(so[S]), flips_per_s=np.sum(ds[1:]*ds[:-1] < 0)/settled_s)
    # whole-log pitch stats (for runs that never settle)
    r.update(all_pitch_pp=np.ptp(p), all_duty_pp=np.ptp(d), all_period=period(p[200:]) if end > 400 else float('nan'),
             clamp_frac=np.mean(np.abs(d) >= 2160), pos_range=(pos.min(), pos.max()))
    # 1-s block summary: mean pitch, pos at end, pitch p-p
    r['blocks'] = [(round(p[i:i+200].mean(), 2), int(pos[min(i+199, end-1)]), round(np.ptp(p[i:i+200]), 2), round(np.mean(so[i:i+200]), 2))
                   for i in range(0, end, 200) if i + 100 <= end]
    return r


W = re.compile(r'^\s*([+-]\d+)\.\.\s*([+-]\d+)\s+([\d.]+)\s+([+-]\d+)\.\.\s*([+-]\d+)\s+(\d+)\s+([+-]\d+)\s+([+-]\d+)\s+([+-][\d.]+)\.\.([+-][\d.]+)\s+([+-]\d+)')
R = re.compile(r'^t=\s*([+-]\d+) ms\s+pitch=\s*([-\d.]+)\s+err=\s*([-\d.]+)\s+duty=\s*([+-]\d+)')


def txt_metrics(n):
    win, rows = [], []
    for line in open(os.path.join(D, f'run{n}.txt')):
        m = W.match(line); q = R.match(line)
        if m:
            g = m.groups(); win.append(dict(t0=int(g[0]), e=float(g[2]), dmin=int(g[3]), dmax=int(g[4]), v=(int(g[6])+int(g[7]))/2,
                                         so0=float(g[8]), so1=float(g[9]), pos=int(g[10])))
        elif q:
            g = q.groups(); rows.append((int(g[0]), float(g[1]), int(g[3])))
    ws = win[:-1]  # last window = trip / lay-down
    pos = np.array([w['pos'] for w in ws]); ref = np.median(pos[-6:])
    out = np.abs(pos - ref) > SETTLE_BAND
    ks = (np.where(out)[0][-1] + 1) if out.any() else 0
    calm = ws[ks:]
    r = dict(run=n, n_win=len(ws), settled_s=0.5*len(calm), pos_seq=[w['pos'] for w in ws], v_seq=[round(w['v']) for w in ws],
             e_seq=[w['e'] for w in ws], drift_before=pos[ks-1] - pos[0] if ks > 0 else 0)
    if calm:
        r.update(pos_pp=np.ptp(pos[ks:]), max_err=np.median([w['e'] for w in calm]),
                 duty_pp=np.median([w['dmax']-w['dmin'] for w in calm]), so_span=(min(w['so0'] for w in calm), max(w['so1'] for w in calm)))
    rr = [x for x in rows if x[0] <= -100]
    if rr:
        pr = np.array([x[1] for x in rr]); r.update(rows_pitch_pp=np.ptp(pr), rows_pitch_mean=pr.mean(),
                                                     rows_duty_pp=np.ptp([x[2] for x in rr]), rows_span=(rr[0][0], rr[-1][0]))
    return r


def fmt(x, f='{:.2f}'):
    return '-' if x is None or (isinstance(x, float) and np.isnan(x)) else f.format(x)


if __name__ == '__main__':
    assert abs(period(np.sin(2*np.pi*3*np.arange(1000)*0.005)) - 1/3) < 0.01  # self-check of the FFT period estimate
    print('=== runs 31-41 (.txt, last 8 s before trip/lay-down; pos from log start) ===')
    for n in [str(k) for k in range(31, 42)]:
        r = txt_metrics(n)
        print(f"run{n} {P[n]} settled(last, pos within ±{SETTLE_BAND}) {r['settled_s']:.1f}s of {r['n_win']*0.5:.1f}s, drift before {r['drift_before']:+.0f}, "
              f"pos_pp {fmt(r.get('pos_pp'), '{:.0f}')}, median win max|err| {fmt(r.get('max_err'))}, median win duty range {fmt(r.get('duty_pp'), '{:.0f}')}, "
              f"sp_off {r.get('so_span')}, rows pitch pp {fmt(r.get('rows_pitch_pp'))} mean {fmt(r.get('rows_pitch_mean'))} duty pp {fmt(r.get('rows_duty_pp'), '{:.0f}')} {r.get('rows_span')}")
        print('   pos ', r['pos_seq']); print('   v   ', r['v_seq']); print('   err ', r['e_seq'])
    print('\n=== runs 42a-52 (.hex, 8 s from arming) ===')
    for n in ['42a', '43', '44', '45', '46', '47', '48', '49', '50', '51', '52']:
        r = hex_metrics(n)
        print(f"run{n} {P[n]} trip={r['trip']} t_end {r['t_end']:.2f}; t_settle {fmt(r['t_settle'])} s, settled {r['settled_s']:.2f} s; "
              f"peak drift {r['peak_drift']:+.0f}, drift@settle {r['drift_at_settle']:+.0f}, final pos {r['final_pos']:+.0f}, pos range {r['pos_range']}, vmax(0.5s) {r['vmax']:.0f}")
        if 'pitch_pp' in r:
            print(f"   settled: pos_pp {r['pos_pp']:.0f}, pitch pp {r['pitch_pp']:.2f} (p5-95 {r['pitch_p90']:.2f}, sd {r['pitch_sd']:.2f}), mean pitch {r['pitch_mean']:.2f}, "
                  f"period {r['period']:.3f} s, duty pp {r['duty_pp']:.0f} (p5-95 {r['duty_p90']:.0f}, rms {r['duty_rms']:.0f}), flips/s {r['flips_per_s']:.1f}, "
                  f"sp_off mean {r['so_mean']:+.2f} pp {r['so_pp']:.1f}")
        print(f"   whole log: pitch pp {r['all_pitch_pp']:.2f}, duty pp {r['all_duty_pp']:.0f}, period {fmt(r['all_period'], '{:.3f}')}, clamp frac {r['clamp_frac']:.3f}")
        print('   1s blocks (mean pitch, pos@end, pitch pp, mean sp_off):', r['blocks'])
