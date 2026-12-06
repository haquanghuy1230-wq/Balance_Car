# Per-run standstill metrics from the run*.txt summaries (500 ms windows + 50 ms rows). stdlib only.
import re, sys, math
# kp, kd, setpoint, kv, ki, kff, deadband  (from the user's run notes)
P = {12:(150,11,2.9,.001,.0005,0,100), 13:(150,11,3.2,.001,.0005,0,100), 14:(150,11,3.2,.0015,.0003,0,100),
     15:(150,11,3.2,.001,.0005,0,100), 16:(150,12,3.2,.001,.0005,0,100), 17:(150,12,3.2,.001,.0005,.3,100),
     18:(150,12,3.6,.001,.0005,.5,100), 19:(150,12,3.6,.001,.0005,.3,100), 20:(150,12,3.6,.001,.0005,.2,100),
     21:(150,12,3.2,.001,.0005,.3,100), 22:(150,12,3.2,.001,.0005,0,100), 23:(150,12,3.2,0,0,0,100),
     24:(150,12,3.2,.0003,0,0,100), 25:(150,12,3.2,0,0,0,100), 26:(150,13,3.2,0,0,0,100), 27:(150,12,3.2,0,0,0,130)}
W = re.compile(r'^\s*([+-]\d+)\.\.\s*([+-]\d+)\s+([\d.]+)\s+([+-]\d+)\.\.\s*([+-]\d+)\s+(\d+)\s+([+-]\d+)\s+([+-]\d+)\s+([+-][\d.]+)\.\.([+-][\d.]+)(?:\s+([+-]\d+))?')
R = re.compile(r'^t=\s*([+-]\d+) ms\s+pitch=\s*([-\d.]+)\s+err=\s*([-\d.]+)\s+duty=\s*([+-]\d+)\s+dL=\s*([+-]\d+) dR=\s*([+-]\d+)\s+sp_off=([+-][\d.]+)')
rms = lambda v: math.sqrt(sum(x*x for x in v)/len(v)) if v else float('nan')
def xcorr_lag(a, b, maxlag=6):  # lag (in 50 ms rows) at which b best matches a; + = b lags a
    ma, mb = sum(a)/len(a), sum(b)/len(b)
    best = max(range(-maxlag, maxlag+1), key=lambda L: sum((a[i]-ma)*(b[i+L]-mb) for i in range(max(0,-L), min(len(a), len(b)-L))))
    return best
def parse(n):
    win, rows, sp = [], [], None
    for line in open(f'run{n}.txt'):
        if line.startswith('logger'): sp = float(re.search(r'setpoint ([-\d.]+)', line).group(1))
        m = W.match(line); r = R.match(line)
        if m:
            g = m.groups(); win.append(dict(t0=int(g[0]), e=float(g[2]), dmin=int(g[3]), dmax=int(g[4]), fl=int(g[5]),
                 wl=int(g[6]), wr=int(g[7]), so0=float(g[8]), so1=float(g[9]), pos=int(g[10]) if g[10] else None))
        elif r:
            g = r.groups(); rows.append(dict(t=int(g[0]), p=float(g[1]), e=float(g[2]), d=int(g[3]), w=(int(g[4])+int(g[5]))*100, so=float(g[6])))
    return sp, win, rows
out = []
for n in sorted(P):
    kp, kd, spn, kv, ki, kff, db = P[n]
    sp, win, rows = parse(n)
    assert len(win) == 16 and abs(sp - spn) < 0.05, (n, len(win), sp)
    ws = win[:-1]                                   # last window holds the trip / lay-down
    calm = [w for w in ws if w['e'] <= 1.0]
    run_, best = 0, 0
    for w in ws: run_ = run_+1 if w['e'] <= 1.0 else 0; best = max(best, run_)
    spd = [(w['wl']+w['wr'])/2 for w in ws]
    # half-period count: sign changes of window wheel speed among moving windows (|v|>150)
    mv = [v for v in spd if abs(v) > 150]
    sc = sum(1 for a, b in zip(mv, mv[1:]) if a*b < 0)
    inband = sum(1 for w in ws if max(abs(w['dmin']), abs(w['dmax'])) < 250)
    clamp = sum(1 for w in ws if 2160 in (abs(w['dmin']), abs(w['dmax'])))
    pos = [w['pos'] for w in ws if w['pos'] is not None]
    # balance point: windows with wheels stopped (<=12 cnt/s) and narrow duty band; err = (duty -+ db)/kp, plus sp_off
    bp = []
    for w in ws:
        if abs(w['wl']) <= 12 and abs(w['wr']) <= 12 and w['dmax']-w['dmin'] <= 120 and w['dmin']*w['dmax'] > 0:
            d = (w['dmin']+w['dmax'])/2; e = (d - math.copysign(db, d))/kp
            bp.append(round(sp + (w['so0']+w['so1'])/2 + e, 2))
    rr = [r for r in rows if r['t'] <= -100]            # 50 ms rows before the final fall
    stop_rows = [r['p'] for r in rr if r['w'] == 0 and abs(r['d']) < 250 and abs(r['e']) < 1.5]
    # pitch zero crossings (about the row mean) in the 50 ms rows -> period estimate
    pm = sum(r['p'] for r in rr)/len(rr); zc = [r['t'] for a, r in zip(rr, rr[1:]) if (a['p']-pm)*(r['p']-pm) < 0]
    per = 2*(zc[-1]-zc[0])/(len(zc)-1)/1000 if len(zc) >= 3 else None
    lag_d = xcorr_lag([r['e'] for r in rr], [r['d'] for r in rr]) * 50
    lag_w = xcorr_lag([r['e'] for r in rr], [r['w'] for r in rr]) * 50
    print(f"run{n} kp{kp} kd{kd} sp{sp} kv{kv} ki{ki} kff{kff} db{db}")
    print(f"  windows: calm(<=1deg) {len(calm)}/15, longest calm {best*0.5:.1f}s, median max|err| {sorted(w['e'] for w in ws)[7]:.1f}, peak {max(w['e'] for w in ws):.1f}")
    if calm: print(f"  calm windows: mean max|err| {sum(w['e'] for w in calm)/len(calm):.2f}, duty half-range {sum((w['dmax']-w['dmin'])/2 for w in calm)/len(calm):.0f}, flips/win {sum(w['fl'] for w in calm)/len(calm):.1f}, |wheel| rms {rms([(w['wl']+w['wr'])/2 for w in calm]):.0f} cnt/s")
    print(f"  all windows: wheel-speed rms {rms(spd):.0f} cnt/s, speed sign changes {sc} over {len(mv)} moving windows, in-deadband windows {inband}, clamp windows {clamp}, pos range {(min(pos), max(pos)) if pos else '-'}")
    print(f"  sp_off span {min(w['so0'] for w in ws):+.1f}..{max(w['so1'] for w in ws):+.1f}; balance pt (stopped windows) {bp}; stopped-row pitch {sorted(stop_rows)[len(stop_rows)//2] if stop_rows else '-'} (n={len(stop_rows)})")
    print(f"  50ms rows ({rr[0]['t']}..{rr[-1]['t']}): err rms {rms([r['e'] for r in rr]):.2f}, duty rms {rms([r['d'] for r in rr]):.0f}, wheel rms {rms([r['w'] for r in rr]):.0f}, pitch period ~{per if per is None else round(per,2)} s, duty lag vs err {lag_d:+d} ms, wheel lag vs err {lag_w:+d} ms")
    print('  speed seq:', ' '.join(f'{v:+.0f}' for v in spd))
# |pos| vs window swing size for runs with position (22-27); pos is relative to log start, not to the arming spot
print('\npos vs swing (windows, excl. last):')
for n in range(22, 28):
    _, win, _ = parse(n); ws = win[:-1]
    x = [abs(w['pos']) for w in ws]; y = [w['e'] for w in ws]
    mx, my = sum(x)/len(x), sum(y)/len(y)
    r = sum((a-mx)*(b-my) for a, b in zip(x, y)) / math.sqrt(sum((a-mx)**2 for a in x) * sum((b-my)**2 for b in y))
    print(f'  run{n}: corr(|pos|, max|err|) = {r:+.2f}; pos {[w["pos"] for w in ws]}')
