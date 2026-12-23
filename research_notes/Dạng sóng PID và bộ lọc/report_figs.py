# Figures + numbers for the report: controller on/off at start-up, and filter comparison.
# Inputs: RAM logs (16-byte log16 format) in ../Thông số đứng yên xe cân bằng/data:
#   start_pid.hex   car lifted, controller arms, 5 s from arming (2026-12-23)
#   fall_nopid2.hex controller off (bal_arm 0, battery off), car held upright then released
# Filters are replayed offline on the same logged sensor data: accel angle, gyro rate.
# usage: python report_figs.py      -> fig1..fig3 PNG + numbers on stdout
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, '..', 'Thông số đứng yên xe cân bằng', 'data')
sys.path.insert(0, os.path.join(HERE, '..', 'tuning-report'))
import log16
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

DT, ALPHA, RATE_ALPHA = 0.005, 0.997, 0.44   # firmware CF_ALPHA, bal_p.rate_alpha


def load(name):
    b, p, k = log16.load_saved(os.path.join(DATA, name + '.hex'))
    return log16.decode(b, p, k), p


def raw_rate(rate_f):
    """undo the firmware D-term low-pass rate_f += a*(raw - rate_f) -> raw gyro rate (deg/s)."""
    r = rate_f.copy()
    r[1:] = rate_f[:-1] + (rate_f[1:] - rate_f[:-1]) / RATE_ALPHA
    return r


def gyro_only(rate, th0):
    return th0 + np.concatenate([[0], np.cumsum(rate[1:] * DT)])


def comp(acc, rate, th0, alpha=ALPHA):
    th = np.empty_like(acc); th[0] = th0
    for k in range(1, len(acc)):
        th[k] = alpha * (th[k - 1] + rate[k] * DT) + (1 - alpha) * acc[k]
    return th


def kalman(acc, rate, th0, q_angle=0.001, q_bias=0.003, r_meas=0.03):
    """1-D angle + gyro-bias Kalman filter (TKJ Electronics form, their default noise values)."""
    th, bias = th0, 0.0
    P = np.zeros((2, 2)); out = np.empty_like(acc); out[0] = th0
    for k in range(1, len(acc)):
        th += DT * (rate[k] - bias)
        P[0, 0] += DT * (DT * P[1, 1] - P[0, 1] - P[1, 0] + q_angle)
        P[0, 1] -= DT * P[1, 1]; P[1, 0] -= DT * P[1, 1]; P[1, 1] += q_bias * DT
        S = P[0, 0] + r_meas; K0, K1 = P[0, 0] / S, P[1, 0] / S
        y = acc[k] - th; th += K0 * y; bias += K1 * y
        P00, P01 = P[0, 0], P[0, 1]
        P[0, 0] -= K0 * P00; P[0, 1] -= K0 * P01; P[1, 0] -= K1 * P00; P[1, 1] -= K1 * P01
        out[k] = th
    return out


def filters(g):
    rate = raw_rate(g['rate']); th0 = g['pitch'][0]
    return dict(acc=g['acc'], gyro=gyro_only(rate, th0), cf=comp(g['acc'], rate, th0),
                kf=kalman(g['acc'], rate, th0))


def settle_time(t, e, band):
    """first time after which |e| stays inside band; nan if never."""
    out = np.flatnonzero(np.abs(e) > band)
    return np.nan if out.size and out[-1] == len(e) - 1 else (t[out[-1] + 1] if out.size else t[0])


plt.rcParams.update({'font.size': 11, 'axes.grid': True, 'grid.alpha': 0.3})
on, p = load('start_pid')
off, _ = load('fall_nopid2')
sp = p['setpoint_deg']
e_on, e_off = on['pitch'] - sp, off['pitch'] - sp
t_on = on['t']
k_rel = np.flatnonzero(np.abs(e_off) > 1)[0]            # release: error first leaves +-1 deg
t_off = off['t'] - off['t'][k_rel]

# ---- numbers: controller on ----
print('== controller ON (start_pid, t = 0 at the first logged sample, ~0.3 s after arming)')
print(f'error at t=0 {e_on[0]:+.2f} deg; max |err| 0-1.5 s {np.abs(e_on[t_on < 1.5]).max():.2f} deg')
for band in (2, 1.5, 1):
    print(f'settles inside +-{band} deg (until 3.4 s) at t = {settle_time(t_on[t_on < 3.4], e_on[t_on < 3.4], band):.2f} s')
w = (t_on >= 2) & (t_on < 3.4)
print(f'2.0-3.4 s: mean err {e_on[w].mean():+.2f}, sd {e_on[w].std():.2f} deg; |duty| max all {np.abs(on["duty"]).max():.0f} '
      f'of {p["duty_limit"]}; |speed| max {np.abs(on["speed"]).max():.0f} counts/s; travel span '
      f'{np.ptp(on["pos"]):.0f} counts (~{np.ptp(on["pos"]) / 100:.1f} cm)')
w2 = t_on >= 3.4
print(f'3.4-5.0 s: sd {e_on[w2].std():.2f} deg, peak-peak {np.ptp(e_on[w2]):.2f} deg (backlash limit cycle)')

# ---- numbers: controller off ----
print('== controller OFF (fall_nopid2, t = 0 when |err| first > 1 deg)')
for lim in (5, 10, 25, 45, 70):
    k = np.flatnonzero(np.abs(e_off) > lim)[0]
    print(f'|err| > {lim:2d} deg at t = {t_off[k]:.3f} s')
fit = (np.abs(e_off) > 2) & (np.abs(e_off) < 15) & (t_off > 0)
lam = np.polyfit(t_off[fit], np.log(np.abs(e_off[fit])), 1)[0]
print(f'exponential fit 2-15 deg: |err| ~ e^(t/{1 / lam:.3f} s), lambda {lam:.2f} 1/s, '
      f'doubling time {np.log(2) / lam:.3f} s, effective pendulum length g/lambda^2 = {9.81 / lam ** 2 * 100:.1f} cm')
print(f'final angle {e_off[-1]:+.1f} deg (lying on the floor)')

# ---- figure 1: on vs off ----
f, ax = plt.subplots(2, 1, figsize=(10, 7.5), sharex=True, gridspec_kw={'height_ratios': [3, 2]})
ax[0].plot(t_off, e_off, color='#d64545', lw=2, label='Không điều khiển (thả tay, motor tắt)')
ax[0].plot(t_on, e_on, color='#2f7cf6', lw=2, label='Có điều khiển PD + vòng tốc độ PI')
ax[0].axhline(0, color='k', lw=0.8)
ax[0].set_ylabel('Sai số góc nghiêng (°)'); ax[0].legend(loc='lower right')
ax[0].set_title('Khởi động: có và không có bộ điều khiển (dữ liệu đo trên xe)')
ax[0].set_ylim(-95, 15)
axz = ax[0].inset_axes([0.42, 0.42, 0.55, 0.38])
axz.plot(t_on, e_on, color='#2f7cf6', lw=1.4); axz.axhline(0, color='k', lw=0.6)
axz.axhspan(-1, 1, color='#2f7cf6', alpha=0.08)
axz.set_xlim(0, 5); axz.set_ylim(-5, 3); axz.set_title('Phóng to: có điều khiển (dải ±1°)', fontsize=9)
axz.tick_params(labelsize=8)
ax[1].plot(t_on, on['duty'], color='#2f7cf6', lw=1.2, label='duty motor (có điều khiển)')
ax[1].plot(t_off, off['duty'], color='#d64545', lw=1.2, label='duty motor (không điều khiển)')
ax[1].axhline(p['duty_limit'], color='gray', ls=':'); ax[1].axhline(-p['duty_limit'], color='gray', ls=':')
ax[1].set_ylabel('Duty (0..3600)'); ax[1].set_xlabel('Thời gian (s)'); ax[1].legend(loc='upper right')
ax[1].set_xlim(-0.2, 5)
f.tight_layout(); f.savefig(os.path.join(HERE, 'fig1_pid_khoi_dong.png'), dpi=150)

# ---- filters ----
F_off, F_on = filters(off), filters(on)
print('== filter replay check: CF replay vs firmware pitch, max |diff| '
      f'fall {np.abs(F_off["cf"] - off["pitch"]).max():.3f}, start {np.abs(F_on["cf"] - on["pitch"]).max():.3f} deg')
names = dict(acc='Chỉ gia tốc kế (không lọc)', gyro='Chỉ gyro (tích phân)', cf='Bộ lọc bù α=0,997 (đang dùng)',
             kf='Kalman 1-D (góc + bias)')
cols = dict(acc='#f0a050', gyro='#7a7a7a', cf='#2f7cf6', kf='#1f9d55')
fw = (t_off >= -0.05) & (t_off <= 0.6)       # fall: gyro integral is the short-term reference
print('fall 0-0.6 s, RMS vs gyro-only reference / max |diff|:')
for n in ('acc', 'cf', 'kf'):
    d = F_off[n][fw] - F_off['gyro'][fw]
    print(f'  {n:4s} RMS {np.sqrt(np.mean(d ** 2)):5.2f} deg, max {np.abs(d).max():5.2f} deg')
# with control: the gyro integral shows the real body motion over a few seconds (residual bias
# ~0.01-0.03 deg/s), but not the absolute angle; remove a linear trend from (filter - gyro) and
# what is left is error the filter adds on top of the real motion (accel noise, wheel acceleration).
print('with control, RMS of (filter - gyro integral) after removing a linear trend:')
for lo, hi in ((0, 5), (2, 3.4)):
    ww = (t_on >= lo) & (t_on < hi)
    for n in ('acc', 'cf', 'kf'):
        d = F_on[n][ww] - F_on['gyro'][ww]
        r = d - np.polyval(np.polyfit(t_on[ww], d, 1), t_on[ww])
        print(f'  {lo}-{hi} s {n:4s} {np.sqrt(np.mean(r ** 2)):.3f} deg')
print(f'Kalman vs CF over start_pid: RMS {np.sqrt(np.mean((F_on["kf"] - F_on["cf"]) ** 2)):.3f} deg, max '
      f'{np.abs(F_on["kf"] - F_on["cf"]).max():.3f} deg')
print('cost per 5 ms step (float ops): CF 2 mul + 3 add; Kalman ~20 mul/add + 2 div, 4 state P + bias')

f, ax = plt.subplots(1, 2, figsize=(13, 5))
for n in ('acc', 'gyro', 'cf', 'kf'):
    ax[0].plot(t_off, F_off[n] - sp, color=cols[n], lw=0.9 if n == 'acc' else 1.8, label=names[n],
               ls='--' if n == 'gyro' else '-')
ax[0].set_xlim(-0.1, 1.2); ax[0].set_ylim(-125, 10)
ax[0].set_title('(a) Xe ngã tự do: chuyển động nhanh'); ax[0].set_xlabel('Thời gian từ lúc thả (s)')
ax[0].set_ylabel('Góc nghiêng (°)'); ax[0].legend(loc='lower left', fontsize=9)
for n in ('acc', 'gyro', 'cf', 'kf'):
    ax[1].plot(t_on, F_on[n] - sp, color=cols[n], lw=0.7 if n == 'acc' else 1.6, label=names[n],
               ls='--' if n == 'gyro' else '-')
ax[1].set_xlim(1.9, 3.5); ax[1].set_ylim(-6, 5)
ax[1].set_title('(b) Đang cân bằng, gần đứng yên'); ax[1].set_xlabel('Thời gian (s)')
f.suptitle('So sánh bộ lọc trên cùng dữ liệu cảm biến đo trên xe', fontsize=13)
f.tight_layout(); f.savefig(os.path.join(HERE, 'fig2_bo_loc.png'), dpi=150)

# fig 3: CF vs Kalman difference, whole start-up run
f, ax = plt.subplots(figsize=(10, 4))
ax.plot(t_on, F_on['acc'] - sp, color=cols['acc'], lw=0.6, label=names['acc'])
ax.plot(t_on, F_on['kf'] - sp, color=cols['kf'], lw=1.4, label=names['kf'])
ax.plot(t_on, F_on['cf'] - sp, color=cols['cf'], lw=1.8, label=names['cf'])
ax.set_ylim(-12, 8); ax.set_xlabel('Thời gian (s)'); ax.set_ylabel('Góc nghiêng (°)')
ax.set_title('Khởi động có điều khiển: bộ lọc bù và Kalman trên cùng dữ liệu'); ax.legend(loc='lower right', fontsize=9)
f.tight_layout(); f.savefig(os.path.join(HERE, 'fig3_bu_vs_kalman.png'), dpi=150)
print('wrote fig1_pid_khoi_dong.png, fig2_bo_loc.png, fig3_bu_vs_kalman.png')
