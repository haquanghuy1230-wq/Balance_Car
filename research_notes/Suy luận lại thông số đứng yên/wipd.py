# Discrete-time (200 Hz) linear closed loop that mirrors Src/balance.c + main.c step by step.
# Plant = wip.plant4 (continuous, ZOH) + first-order MPU DLPF on gyro (42 Hz) and accel angle (44 Hz).
# Controller states in firmware units: CF pitch [deg], rate_f [deg/s], speed [counts/s], travel [counts],
# previous encoder angle [counts]. Linearised about the balance point (setpoint = true balance).
import os, sys
import numpy as np, scipy.linalg as sl
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Thông số đứng yên xe cân bằng', 'data'))
from wip import params, plant4, mech, D2R  # noqa: E402

R2D = 1 / D2R
CPR = 2050
CNT = CPR / (2 * np.pi)   # counts per rad of wheel (relative to body)
DT = 0.005

def plant_aug(p, f_gyro=42.0, f_acc=44.0, h_imu=0.08, accel=True):
    """xc = [phi, th, phid, thd, gyro_f(rad/s), acc_f(rad)], input d = duty fraction."""
    A4, B4 = plant4(p)
    A = np.zeros((6, 6)); B = np.zeros((6, 1))
    A[:4, :4] = A4; B[:4] = B4
    wg, wa = 2 * np.pi * f_gyro, 2 * np.pi * f_acc
    A[4, 3] += wg; A[4, 4] -= wg
    # accel angle = th - (r*phidd + h*thdd)/g ; phidd, thdd = rows 2,3 of A4 x + B4 d
    a_row = np.zeros(4); a_row[1] = 1; b_acc = 0.0
    if accel:
        a_row -= (p['r'] * A4[2] + h_imu * A4[3]) / p['g']
        b_acc = -(p['r'] * B4[2, 0] + h_imu * B4[3, 0]) / p['g']
    A[5, :4] += wa * a_row; A[5, 5] -= wa; B[5, 0] += wa * b_acc
    return A, B

def closed_d(p, kp, kd, kv=0.0, ki=0.0, kff=0.0, cf_alpha=0.997, rate_alpha=0.44, speed_alpha=0.2,
             speed_div=1, gain=1.0, f_gyro=42.0, f_acc=44.0, accel=True, h_imu=0.08):
    """Closed-loop transition matrix F (11x11). gain scales the actuator (battery voltage / ts error).
    speed_div>1: speed loop (speed filter, travel, sp_off) evaluated every speed_div samples is NOT
    linear time-invariant; here it is approximated by an equivalent slower filter (alpha/speed_div)."""
    Ac, Bc = plant_aug(p, f_gyro, f_acc, h_imu, accel)
    n = 6
    M = sl.expm(np.block([[Ac, Bc], [np.zeros((1, n + 1))]]) * DT)
    Ad, Bd = M[:n, :n], M[:n, n:]
    N = 11  # [xc(6), cf, rf, vf, trav, aprev]
    I = np.eye(N)
    gyro = I[4] * R2D                      # deg/s
    acc = I[5] * R2D                       # deg
    alpha_cnt = (I[0] - I[1]) * CNT        # encoder counts (wheel relative to body)
    rf = I[7] + rate_alpha * (gyro - I[7])
    cf = cf_alpha * (I[6] + gyro * DT) + (1 - cf_alpha) * acc
    v = (alpha_cnt - I[10]) / DT
    sa = speed_alpha / speed_div
    vf = I[8] + sa * (v - I[8])
    trav = I[9] + vf * DT
    sp_off = -(kv * vf + ki * trav)
    u = kp * (cf - sp_off) + kd * rf + kff * vf          # duty counts (no deadband: linear)
    d = gain * u / 3600.0
    F = np.zeros((N, N))
    F[:n, :n] = Ad
    F[:n] += Bd @ d[None, :]
    F[6], F[7], F[8], F[9], F[10] = cf, rf, vf, trav, alpha_cnt
    return F

def poles(F):
    """Discrete eigenvalues -> continuous-equivalent s = ln(z)/DT (drops the exact-zero ones)."""
    z = np.linalg.eigvals(F)
    z = z[np.abs(z) > 1e-9]
    return np.log(z.astype(complex)) / DT

def summary(s, fmin=0.2):
    """Return (max real part, list of oscillatory modes (T, zeta) with f > fmin Hz, slowest real pole)."""
    osc = sorted({(round(2 * np.pi / abs(x.imag), 3), round(-x.real / abs(x), 3)) for x in s
                  if abs(x.imag) > 2 * np.pi * fmin and abs(x.imag) < np.pi / DT * 0.9})
    return max(s.real), osc

def fmt(s, wmax=120):
    out = []
    for x in sorted(s, key=abs):
        if abs(x) > wmax or x.imag < -1e-6:
            continue
        if abs(x.imag) > 1e-6:
            out.append(f"{x.real:7.2f}{x.imag:+7.2f}j(T={2*np.pi/abs(x.imag):.2f}s,z={-x.real/abs(x):.2f})")
        else:
            out.append(f"{x.real:7.2f}")
    return "; ".join(out)

if __name__ == "__main__":
    import wip
    p = params()
    # self-check: with ideal filters the discrete model must agree with the continuous wip.closed
    s_c = wip.closed(p, 200, 14, kv=0.0053, tau_cf=1.67, fD=25, tau_v=0.022)
    s_d = poles(closed_d(p, 200, 14, kv=0.0053, f_gyro=2000, f_acc=2000))
    print("continuous wip.closed :", wip.show(s_c))
    print("discrete, no DLPF     :", fmt(s_d))
    print("discrete, DLPF 42/44Hz:", fmt(poles(closed_d(p, 200, 14, kv=0.0053))))
