# V2 (Giảm rung): copy of ../Cấu hình tốt nhất và bộ lọc/nlsim_comp.py + options marked 'V2':
#  rate2spd: F1, speed += rate2spd*gyro (counts/s per deg/s; 5.69 = full ground-speed correction)
#  rate2sp: F1 in the speed-loop path only (kff keeps the relative speed): spg = spd + rate2sp*rate_f
#  spd_win: speed = moving average of the per-tick wheel speed over spd_win ticks (0 = off), before the IIR
#  db_mode 3: friction comp by wheel-velocity sign when |vrel_f| > fc_vth counts/s, else by command sign
# COPY of ../Suy luận lại thông số đứng yên/nlsim.py with extra controller options (search 'NEW'):
#  db_mode 0 sign step (firmware) | 1 linear ramp over db_ramp duty | 2 tanh(u/db_ramp)
#  dither: +-dither duty alternating every tick (100 Hz square)
#  gap_cnt/kick: Durdevic-Yang style gap traversal: after u changes sign add sign*kick*gap_rem/gap_cnt until the
#     encoder has moved gap_cnt counts in the new direction
#  play_cnt: backlash inverse on the MEASUREMENT (play operator, half-width counts) before speed/travel
#  trim_tau: slow setpoint auto-trim, trim += DT/trim_tau * sp_off (|trim| <= 3 deg)
#  kip: integral of pitch error added to u (duty per deg*s)
# Nonlinear time-domain simulation of the balance car at standstill, vectorised over a batch of cases.
# Plant: body + wheel (wip.params geometry) + reflected motor rotor Jr coupled through a gear with
# backlash (dead zone) and a stiff spring; Karnopp stick/slip Coulomb friction on the rotor side;
# back-EMF only while duty != 0 (DRV8871 coasts at duty 0, slow-decay brake otherwise).
# Sensors: MPU DLPF (first order 42/44 Hz), gyro LSB 1/65.5 deg/s + noise, accel angle with
# wheel-acceleration contamination, quadrature counts per wheel (integer). Controller = Src/balance.c.
import numpy as np
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Suy luận lại thông số đứng yên'))
from wipd import params, CNT, DT, R2D

BASE = dict(kp=200, kd=14, kv=0.0053, ki=0.0, kff=0.0, sp_lim=5.0, deadband=100, duty_lim=2160,
            speed_alpha=0.2, speed_div=1, rate_alpha=0.44, cf_alpha=0.997,
            l=0.085, ts=0.5, w0=13.8, Jr=3e-4, fs=140.0, fc=110.0, backlash_deg=0.0,
            K_gear=60.0, zeta_gear=0.3, quant=1, coast0=1, noise=1, lean_off=0.0, th0=1.0,
            delay_ms=0.5, seed=1,
            db_mode=0, db_ramp=50.0, dither=0.0, gap_cnt=0.0, kick=0.0, play_cnt=0.0, trim_tau=0.0, kip=0.0, rate2spd=0.0, rate2sp=0.0, spd_win=0.0, fc_vth=60.0)  # NEW

def run(cases, T=10.0, h=5e-5, log_every=1):
    B = len(cases)
    c = {k: np.array([cs.get(k, BASE[k]) for cs in cases], dtype=float) for k in BASE}
    rng = np.random.default_rng(int(c['seed'][0]))
    ps = [params(l=a, ts=b, w0=w, Jr=0) for a, b, w in zip(c['l'], c['ts'], c['w0'])]
    M, mw, r, Jb, g = ps[0]['M'], ps[0]['mw'], ps[0]['r'], ps[0]['Jb'], ps[0]['g']
    l = c['l']
    Jw = 0.5 * mw * r * r
    m11 = (mw + M) * r * r + Jw; m12 = M * r * l; m22 = Jb + M * l * l
    det = m11 * m22 - m12 * m12
    Tu = 2 * c['ts']; bemf = 2 * c['ts'] / c['w0']; Jr = 2 * c['Jr']
    tau_s = Tu * c['fs'] / 3600; tau_c = Tu * c['fc'] / 3600
    K = c['K_gear']; Cg = 2 * c['zeta_gear'] * np.sqrt(K * Jr)
    half = 0.5 * np.radians(c['backlash_deg'])
    # states (theta measured from the true balance point; lean_off = setpoint error, deg)
    phi = np.zeros(B); th = np.radians(c['th0']); a = np.zeros(B)
    phid = np.zeros(B); thd = np.zeros(B); ad = np.zeros(B)
    gf = np.zeros(B); af = th.copy()
    wg, wa = 2 * np.pi * 42, 2 * np.pi * 44
    # controller state
    cf = np.degrees(th) + c['lean_off']; rf = np.zeros(B); spd = np.zeros(B); trav = np.zeros(B)
    offL = rng.random(B); offR = rng.random(B)
    cntL_prev = np.floor(a * CNT + offL); cntR_prev = np.floor(a * CNT + offR)
    accL = np.zeros(B); accR = np.zeros(B); kdiv = np.zeros(B)
    duty = np.zeros(B); duty_next = np.zeros(B); sp_off = np.zeros(B)
    alive = np.ones(B, bool)
    pl = np.floor(offL) * 0.5 + np.floor(offR) * 0.5; pl_prev = pl.copy(); trim = np.zeros(B); ip = np.zeros(B)  # NEW
    hist = np.zeros((64, B)); vrel_f = np.zeros(B)  # V2
    u_prev = np.zeros(B); gap_rem = np.zeros(B); gsgn = np.zeros(B)  # NEW
    nsub = int(round(DT / h)); ndel = int(round(c['delay_ms'][0] * 1e-3 / h))
    nsteps = int(T / DT)
    log = {k: np.zeros((nsteps, B)) for k in ('pitch', 'duty', 'dL', 'dR', 'sp_off', 'spd', 'th', 'pos', 'trim')}
    phidd = np.zeros(B); thdd = np.zeros(B)
    for k in range(nsteps):
        # ---- controller tick (firmware order) ----
        # every option is per case (an earlier version read flags from case 0 only)
        gyro = np.degrees(gf) + c['noise'] * rng.normal(0, 0.05, B)
        gyro = np.round(gyro * 65.5) / 65.5
        acc = np.degrees(af) + c['noise'] * rng.normal(0, 0.15, B)
        rf += c['rate_alpha'] * (gyro - rf)
        cf = c['cf_alpha'] * (cf + gyro * DT) + (1 - c['cf_alpha']) * (acc + c['lean_off'])
        q = c['quant'] > 0
        cL = np.where(q, np.floor(a * CNT + offL), a * CNT); cR = np.where(q, np.floor(a * CNT + offR), a * CNT)
        dL = cL - cntL_prev; dR = cR - cntR_prev; cntL_prev, cntR_prev = cL, cR
        # NEW play operator on the mean count: only edges of the gap move the estimate
        pm = 0.5 * (cL + cR); pl = np.clip(pl, pm - c['play_cnt'], pm + c['play_cnt']); dpl = pl - pl_prev; pl_prev = pl.copy()
        usep = c['play_cnt'] > 0
        accL += np.where(usep, dpl, dL); accR += np.where(usep, dpl, dR); kdiv += 1
        upd = kdiv >= c['speed_div']          # speed loop update every speed_div ticks
        div = c['speed_div']
        v = 0.5 * (accL + accR) / (DT * div)
        vrel_f += 0.2 * (0.5 * (dL + dR) / DT - vrel_f)  # V2 relative wheel speed for db_mode 3
        hist = np.roll(hist, 1, axis=0); hist[0] = v  # V2 moving average
        w = np.maximum(c['spd_win'], 1); msk = np.arange(64)[:, None] < w[None, :]
        v = np.where(c['spd_win'] > 0, (hist * msk).sum(0) / w, v)
        v = v + c['rate2spd'] * gyro  # V2 F1
        spd = np.where(upd, spd + c['speed_alpha'] * (v - spd), spd)
        lim = c['sp_lim'] / np.maximum(np.abs(c['ki']), 1e-12)
        spg = spd + c['rate2sp'] * rf  # V2
        trav = np.where(upd, np.clip(trav + spg * DT * div, -lim, lim), trav)
        sp_off = np.where(upd, np.clip(-(c['kv'] * spg + c['ki'] * trav), -c['sp_lim'], c['sp_lim']), sp_off)
        accL = np.where(upd, 0.0, accL); accR = np.where(upd, 0.0, accR); kdiv = np.where(upd, 0, kdiv)
        trim = np.where(c['trim_tau'] > 0, np.clip(trim + DT / np.maximum(c['trim_tau'], 1e-9) * sp_off, -3, 3), 0.0)  # NEW
        err = cf - sp_off - trim               # setpoint = 0 in this frame (lean_off shifts the sensor)
        ip = np.clip(ip + err * DT, -2, 2)     # NEW pitch-error integral (deg*s)
        u = c['kp'] * err + c['kd'] * rf + c['kff'] * spd + c['kip'] * ip
        # NEW gap traversal: detect sign reversal of the linear command
        rev = (np.sign(u) != np.sign(u_prev)) & (np.abs(u) >= 1) & (c['gap_cnt'] > 0)
        gap_rem = np.where(rev, c['gap_cnt'], gap_rem); gsgn = np.where(rev, np.sign(u), gsgn)
        gap_rem = np.maximum(gap_rem - np.maximum(gsgn * 0.5 * (dL + dR), 0), 0)
        u_prev = np.where(np.abs(u) >= 1, u, u_prev)
        boost = np.where(gap_rem > 0, gsgn * c['kick'] * gap_rem / np.maximum(c['gap_cnt'], 1e-9), 0.0)
        rr = c['db_ramp']
        u_step = np.where(u >= 1, u + c['deadband'], np.where(u <= -1, u - c['deadband'], u))
        u_lin = u + c['deadband'] * np.clip(u / np.maximum(rr, 1e-9), -1, 1)
        u_tanh = u + c['deadband'] * np.tanh(u / np.maximum(rr, 1e-9))
        sv = np.where(np.abs(vrel_f) > c['fc_vth'], np.sign(vrel_f), np.where(u >= 1, 1.0, np.where(u <= -1, -1.0, 0.0)))
        u_vel = u + c['deadband'] * sv  # V2
        u = np.where(c['db_mode'] == 1, u_lin, np.where(c['db_mode'] == 2, u_tanh, np.where(c['db_mode'] == 3, u_vel, u_step)))
        u = u + boost + c['dither'] * (1 - 2 * (k % 2))
        u = np.clip(u, -c['duty_lim'], c['duty_lim'])
        u = np.trunc(u)
        alive &= np.abs(cf) < 25
        u = np.where(alive, u, 0)
        duty_next = u
        log['pitch'][k] = cf; log['duty'][k] = u; log['dL'][k] = dL; log['dR'][k] = dR
        log['sp_off'][k] = sp_off; log['spd'][k] = spd; log['th'][k] = np.degrees(th); log['pos'][k] = a * CNT; log['trim'][k] = trim
        # ---- plant, fine steps ----
        for j in range(nsub):
            if j == ndel:
                duty = duty_next
            d = duty / 3600
            be = np.where((duty == 0) & (c['coast0'] > 0), 0.0, bemf)
            beta = phi - th; betad = phid - thd
            dz = a - beta
            e = dz - np.clip(dz, -half, half)
            tg = np.where(e != 0, K * e + Cg * (ad - betad), 0.0)
            tdrv = Tu * d - be * ad - tg
            stuck = (np.abs(ad) < 1e-9) & (np.abs(tdrv) <= tau_s)
            sgn = np.where(np.abs(ad) > 1e-9, np.sign(ad), np.sign(tdrv))
            add = np.where(stuck, 0.0, (tdrv - tau_c * sgn) / Jr)
            ad_new = ad + add * h
            # velocity crossing zero inside the step -> stick if the drive cannot overcome static friction
            cross = (ad != 0) & (np.sign(ad_new) != np.sign(ad))
            ad_new = np.where((cross & (np.abs(tdrv) <= tau_s)) | stuck, 0.0, ad_new)
            # wheel / body
            Q1 = tg; Q2 = -tg + M * g * l * np.sin(th)
            phidd = (m22 * Q1 - m12 * Q2) / det
            thdd = (-m12 * Q1 + m11 * Q2) / det
            phid += phidd * h; thd += thdd * h
            phi += phid * h; th += thd * h
            ad = ad_new; a += ad * h
            gf += wg * (thd - gf) * h
            af += wa * (th - (r * phidd + 0.08 * thdd) / g - af) * h
    return log, alive

def metrics(log, t0=4.0, T=None):
    """Per case: pitch p-p (CF), duty p-p, dominant period of CF pitch (FFT), mean speed, sp_off range."""
    k0 = int(t0 / DT)
    out = []
    P = log['pitch'][k0:]; D = log['duty'][k0:]
    for i in range(P.shape[1]):
        x = P[:, i] - P[:, i].mean()
        f = np.fft.rfftfreq(len(x), DT); X = np.abs(np.fft.rfft(x * np.hanning(len(x))))
        band = (f > 0.5) & (f < 20)
        fpk = f[band][np.argmax(X[band])] if x.std() > 1e-3 else np.nan
        pos = log['pos'][:, i]
        out.append(dict(pitch_pp=np.ptp(P[:, i]), duty_min=D[:, i].min(), duty_max=D[:, i].max(),
                        T=1 / fpk if fpk == fpk else np.nan, drift=(pos[-1] - pos[k0]) / (len(x) * DT),
                        travel=pos[-1], sp=(log['sp_off'][k0:, i].min(), log['sp_off'][k0:, i].max()),
                        flips=np.sum(D[1:, i] * D[:-1, i] < 0) / (len(x) * DT) * 0.5))
    return out

def table(cases, names, T=10.0, t0=4.0):
    log, alive = run(cases, T=T)
    m = metrics(log, t0)
    print(f"{'case':38s} alive pitch_pp  duty min..max   T(s)  flips/0.5s  drift c/s  travel  sp_off range")
    for n, mm, al in zip(names, m, alive):
        print(f"{n:38s} {int(al):3d}  {mm['pitch_pp']:6.2f}  {mm['duty_min']:+6.0f}..{mm['duty_max']:+6.0f}  {mm['T']:5.2f}  {mm['flips']:6.1f}"
              f"   {mm['drift']:+7.0f}  {mm['travel']:+6.0f}  {mm['sp'][0]:+5.1f}..{mm['sp'][1]:+5.1f}")
    return log, m

if __name__ == "__main__":
    # self-check: friction/backlash/quantisation/noise off and kv in the linear-stable window ->
    # the response must decay (linear model says stable, fast mode zeta ~0.5)
    lin = dict(fs=0, fc=0, backlash_deg=0, quant=0, noise=0, coast0=0, deadband=0)
    log, m = table([dict(lin), dict(lin, kv=0.003), dict(lin, kv=0.0075)],
                   ["linear kv.0053 (expect decay)", "linear kv.003 (expect runaway)", "linear kv.0075 (expect osc)"], T=6, t0=3)
    assert m[0]['pitch_pp'] < 0.05, m[0]
