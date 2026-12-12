# Nonlinear check of candidate gain sets: limit cycle (plant N), setpoint error +0.3 deg (drift),
# no-backlash overcompensation plant (H1), and large initial tilt (sp_lim saturation / kff split).
from nlsim import table
N = dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4)
H1 = dict(fs=100, fc=70)
C = {
 "C0 run40 kp200 kd14 kv.0053":        dict(kd=14, kv=0.0053),
 "C1 kp200 kd18 kv.0056 ki.0003":      dict(kd=18, kv=0.0056, ki=0.0003),
 "C2 kp200 kd22 kv.0058 ki.0003":      dict(kd=22, kv=0.0058, ki=0.0003),
 "C3 kp250 kd26 kv.0048 ki.0003":      dict(kp=250, kd=26, kv=0.0048, ki=0.0003),
 "C4 = C2 split kff.8 kv.0018":        dict(kd=22, kv=0.0018, kff=0.8, ki=0.0003),
 "C5 = C2 + speed alpha .1":           dict(kd=22, kv=0.0058, ki=0.0003, speed_alpha=0.1),
 "C6 kp200 kd18 kv.0056 ki.0003 a.1":  dict(kd=18, kv=0.0056, ki=0.0003, speed_alpha=0.1),
}
for title, plant in [("plant N (backlash 3, fric 140/110)", N), ("plant N + setpoint error +0.3 deg", dict(N, lean_off=0.3)),
                     ("H1 no backlash, db100 > fc70", H1)]:
    print("\n=====", title); table([dict(plant, **c) for c in C.values()], list(C), T=14, t0=6)
for th0 in (8, 12, 15):
    print(f"\n===== plant N, initial tilt {th0} deg (push recovery, sp_lim 5)")
    table([dict(N, th0=th0, **c) for c in C.values()], list(C), T=8, t0=4)
