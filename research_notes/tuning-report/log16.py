# Decode + plot the 16-byte RAM log (firmware log_rec_t '<hhhhhhbbBB', LOG_N 1000 x 5 ms).
# usage:
#   python log16.py RAW.hex LOG_W LOG_TRIG BAL_P_WORDS... --out NAME  (from log_read.sh: ring order)
#   python log16.py NAME.hex                                          (re-analyse a saved log)
#   python log16.py --selftest
# Writes NAME.hex (chronological, '#' header with log_w, trig, bal_p) and NAME.png, prints a summary.
# P, D, FF and sp_off are recomputed exactly as in Src/balance.c from the logged fields.
import struct, sys
import numpy as np

LOG_N, REC, DT = 1000, 16, 0.005
FMT = '<hhhhhhbbBB'
STATES = {0: 'DISARMED', 1: 'ARMED', 2: 'TRIPPED'}
TRIPS = {0: 'none', 1: 'angle', 2: 'stall', 3: 'sensor', 4: 'NaN'}
PNAMES = ['kp', 'kd', 'setpoint_deg', 'arm_window_deg', 'trip_deg', 'duty_limit', 'deadband',
          'stall_duty', 'stall_counts', 'stall_steps', 'kv', 'ki', 'sp_lim_deg', 'kff',
          'rate_alpha', 'speed_alpha', 'db_ramp']
INTS = {'duty_limit', 'deadband', 'stall_duty', 'stall_counts', 'stall_steps'}


def params(words):
    """bal_p as 17 hex words (as read by STM32_Programmer_CLI -r32) -> dict."""
    p = {}
    for name, w in zip(PNAMES, words):
        v = int(w, 16)
        p[name] = struct.unpack('<i', struct.pack('<I', v))[0] if name in INTS else \
                  struct.unpack('<f', struct.pack('<I', v))[0]
    return p


def unwrap(buf, log_w, log_trig):
    """ring bytes -> chronological bytes and trigger index (None if no trigger)."""
    n = min(log_w, LOG_N)
    recs = [buf[((log_w - n + k) % LOG_N) * REC:][:REC] for k in range(n)]
    k_trig = log_trig - (log_w - n) if log_trig else None
    return b''.join(recs), k_trig


def decode(b, p, k_trig):
    r = np.array([struct.unpack(FMT, b[i:i + REC]) for i in range(0, len(b) - REC + 1, REC)], float)
    n = len(r)
    t0 = k_trig if k_trig is not None else 0
    g = dict(t=(np.arange(n) - t0) * DT, pitch=r[:, 0] / 100, acc=r[:, 1] / 100, rate=r[:, 2] / 10,
             speed=r[:, 3], travel=r[:, 4], duty=r[:, 5], dl=r[:, 6], dr=r[:, 7],
             state=r[:, 8].astype(int) & 3, trip=(r[:, 8].astype(int) >> 2) & 7, stall=r[:, 9])
    lim = p['sp_lim_deg']
    g['sp_off'] = np.clip(-(p['kv'] * g['speed'] + p['ki'] * g['travel']), -lim, lim)
    g['P'] = p['kp'] * (g['pitch'] - p['setpoint_deg'] - g['sp_off'])
    g['D'] = p['kd'] * g['rate']
    g['FF'] = p['kff'] * g['speed']
    g['pos'] = np.cumsum((g['dl'] + g['dr']) / 2)  # counts since the start of the log
    return g


def summary(g, p):
    armed = g['state'] == 1
    sat = armed & (np.abs(g['duty']) >= p['duty_limit'])
    spsat = armed & (np.abs(g['sp_off']) >= p['sp_lim_deg'] - 1e-6)
    end = np.flatnonzero(g['state'] == 2)
    lines = [f"samples {len(g['t'])}, t {g['t'][0]:.3f} .. {g['t'][-1]:.3f} s, armed {armed.sum() * DT:.2f} s"]
    if end.size:
        k = end[0]
        lines.append(f"TRIPPED at t={g['t'][k]:.3f} s, cause={TRIPS.get(int(g['trip'][k]), '?')}, "
                     f"pitch {g['pitch'][k]:.2f}, acc {g['acc'][k]:.2f}, stall_count before {int(g['stall'][max(k - 1, 0)])}")
    lines.append(f"duty at limit {sat.sum() * DT:.3f} s, sp_off at limit {spsat.sum() * DT:.3f} s, "
                 f"max stall_count {int(g['stall'].max())} / {p['stall_steps']}")
    if armed.any():
        lines.append(f"max |pitch - acc| armed {np.abs(g['pitch'] - g['acc'])[armed].max():.2f} deg, "
                     f"|travel| max {np.abs(g['travel'][armed]).max():.0f} (clamp {p['sp_lim_deg'] / abs(p['ki']) if p['ki'] else 0:.0f})")
    return '\n'.join(lines)


def plot(g, p, png):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t = g['t']
    f, ax = plt.subplots(5, 1, figsize=(12, 13), sharex=True)
    ax[0].plot(t, g['pitch'], label='pitch (CF)')
    ax[0].plot(t, g['acc'], lw=0.6, alpha=0.6, label='acc_pitch')
    ax[0].plot(t, p['setpoint_deg'] + g['sp_off'], label='setpoint + sp_off')
    ax[0].set_ylabel('deg')
    ax[1].plot(t, g['duty'], 'k', label='duty')
    for k in ('P', 'D', 'FF'): ax[1].plot(t, g[k], lw=0.7, label=k)
    ax[1].axhline(p['duty_limit'], color='r', ls=':'); ax[1].axhline(-p['duty_limit'], color='r', ls=':')
    ax[1].set_ylabel('duty')
    ax[2].plot(t, g['speed'], label='speed (filtered)'); ax[2].set_ylabel('counts/s')
    ax[3].plot(t, g['travel'], label='travel (integral)')
    ax[3].plot(t, g['pos'] - g['pos'][0], lw=0.7, label='position from encoders')
    if p['ki']:
        c = p['sp_lim_deg'] / abs(p['ki'])
        ax[3].axhline(c, color='r', ls=':'); ax[3].axhline(-c, color='r', ls=':')
    ax[3].set_ylabel('counts')
    ax[4].plot(t, g['state'], label='state 0/1/2'); ax[4].plot(t, g['trip'], label='trip cause')
    ax[4].plot(t, g['stall'] / max(p['stall_steps'], 1), label='stall_count / stall_steps')
    ax[4].set_xlabel('t (s)' + (', 0 = trigger' if t[0] < 0 else ''))
    for a in ax: a.grid(alpha=0.3); a.legend(loc='upper left', fontsize=8)
    f.tight_layout(); f.savefig(png, dpi=110); plt.close(f)


def load_saved(path):
    hdr, data = {}, []
    for line in open(path):
        if line.startswith('#'):
            for kv in line[1:].split(';'):
                k, _, v = kv.strip().partition('=')
                hdr[k] = v.split()
        else:
            data += line.split()
    return bytes(int(x, 16) for x in data), params(hdr['bal_p']), \
        (int(hdr['k_trig'][0]) if hdr['k_trig'][0] != 'None' else None)


def selftest():
    p = params(['43480000', '41800000', 'BF147AE1', '41000000', '41C80000', '00000870', '00000064',
                '00000438', '00000001', '00000064', '3B03126F', '3AC49BA6', '40A00000', '3F4CCCCD',
                '3EE147AE', '3E4CCCCD', '42C80000'])
    assert p['kp'] == 200 and p['duty_limit'] == 2160 and abs(p['ki'] - 0.0015) < 1e-9
    buf = bytearray(LOG_N * REC)
    for i in range(LOG_N):  # sample written at log_w = 1000 + i holds pitch = i
        struct.pack_into(FMT, buf, ((1000 + i) % LOG_N) * REC, i, 0, 0, 0, 0, 0, 0, 0, 1 | (2 << 2), 0)
    b, k = unwrap(bytes(buf), 1500, 1480)  # last 1000 samples: log_w 500..1499 -> pitch 500..999, 0..499
    g = decode(b, p, k)
    assert k == 980 and g['pitch'][0] == 5.00 and g['pitch'][499] == 9.99 and g['pitch'][500] == 0
    assert g['state'][0] == 1 and g['trip'][0] == 2 and abs(g['t'][980]) < 1e-12
    print('log16 selftest ok')


if __name__ == '__main__':
    a = sys.argv[1:]
    if a == ['--selftest']:
        selftest(); sys.exit()
    if len(a) == 1:
        b, p, k = load_saved(a[0]); name = a[0][:-4]
    else:
        out = a[a.index('--out') + 1]; a = a[:a.index('--out')]
        raw = bytes(int(x, 16) for x in open(a[0]).read().split())
        log_w, log_trig, words = int(a[1], 16), int(a[2], 16), a[3:20]
        p = params(words); b, k = unwrap(raw, log_w, log_trig); name = out
        with open(name + '.hex', 'w') as fo:
            fo.write(f"# log_w={log_w}; trig={log_trig}; k_trig={k}; bal_p={' '.join(words)}\n")
            for i in range(0, len(b), REC): fo.write(' '.join(f'{x:02X}' for x in b[i:i + REC]) + '\n')
    g = decode(b, p, k)
    print(summary(g, p))
    plot(g, p, name + '.png')
    print(f'wrote {name}.hex, {name}.png')
