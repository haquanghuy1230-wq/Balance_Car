# Initial drift from a setpoint error (lean_off, deg) on plant N: ki on travel vs slow setpoint auto-trim vs pitch-error integral.
import numpy as np
from nlsim_comp import run, DT
N = dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4)
CUR = dict(kp=200, kd=14, kv=0.0022, kff=0.8, ki=0.0015)
MM = 2 * np.pi * 32.5 / 2050          # mm per count (wheel r 32.5 mm)
C = {"D0 ki.0015 (current), err +0.5": dict(lean_off=0.5),
     "D1 ki.0008, err +0.5": dict(lean_off=0.5, ki=0.0008),
     "D2 ki.003, err +0.5": dict(lean_off=0.5, ki=0.003),
     "D3 ki 0, err +0.5": dict(lean_off=0.5, ki=0),
     "D4 ki.0015 + trim tau10, err +0.5": dict(lean_off=0.5, trim_tau=10),
     "D5 ki.0015 + trim tau30, err +0.5": dict(lean_off=0.5, trim_tau=30),
     "D6 ki.0008 + trim tau20, err +0.5": dict(lean_off=0.5, ki=0.0008, trim_tau=20),
     "D7 ki.0015 + kip 20, err +0.5": dict(lean_off=0.5, kip=20),
     "D8 ki 0 + kip 20, err +0.5": dict(lean_off=0.5, ki=0, kip=20),
     "D9 ki.0015 + trim tau3, err +0.5": dict(lean_off=0.5, trim_tau=3),
     "D10 ki.0015, err +0.1 (pre-trimmed)": dict(lean_off=0.1),
     "D11 ki.0015, err 0": dict(lean_off=0.0),
     "D12 kd16 Kv1.16 ki.0008 + tau20, err +0.5": dict(lean_off=0.5, kd=16, kv=0.0018, ki=0.0008, trim_tau=20)}
log, alive = run([{**N, **CUR, **v} for v in C.values()], T=40)
pos = log['pos'] * MM / 10          # cm
tt = [2, 5, 10, 20, 40]
print("travel in cm at t = " + ", ".join(f"{t}s" for t in tt) + " | max|travel| cm | trim end deg | pitch p-p 30-40 s | alive")
for i, n in enumerate(C):
    at = [pos[min(int(t / DT), pos.shape[0] - 1), i] for t in tt]
    pp = np.ptp(log['pitch'][int(30 / DT):, i])
    print(f" {n:44s} " + " ".join(f"{a:+6.1f}" for a in at) + f" | {np.abs(pos[:, i]).max():5.1f} | {log['trim'][-1, i]:+.2f} | {pp:.2f} | {int(alive[i])}")
