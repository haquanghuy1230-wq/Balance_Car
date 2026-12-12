# Plant N = best nonlinear match to run 40 (exp3): Jr 6e-4/motor, backlash 3 deg (wheel), Coulomb 140/110 duty.
# (a) does plant N also reproduce the kv validation runs?  (b) remedies for the 0.3 s limit cycle.
import sys
from nlsim import table
N = dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4)
A = {
 "kd12 kv.003 (meas: runaway fwd)":  dict(kd=12, kv=0.003),
 "kd12 kv.006 (meas: drift+some osc)": dict(kd=12, kv=0.006),
 "kd12 kv.007 (meas: osc T.36-.40)": dict(kd=12, kv=0.007),
 "kd12 kv.008 (meas: osc T.36-.40)": dict(kd=12, kv=0.008),
 "kd14 kv.007 (meas: osc, slightly better)": dict(kd=14, kv=0.007),
 "kd14 kv.0053 (run 40)":            dict(kd=14, kv=0.0053),
}
B = {
 "base kp200 kd14 kv.0053":   {},
 "kd 10":                     dict(kd=10),
 "kd 18":                     dict(kd=18),
 "kd 22":                     dict(kd=22),
 "kv .0045":                  dict(kv=0.0045),
 "kv .0060":                  dict(kv=0.006),
 "kp150 kd11 kv.0071":        dict(kp=150, kd=11, kv=0.0071),
 "kp250 kd18 kv.0042":        dict(kp=250, kd=18, kv=0.0042),
 "speed alpha .1":            dict(speed_alpha=0.1),
 "speed alpha .05":           dict(speed_alpha=0.05),
 "db 80":                     dict(deadband=80),
 "db 120":                    dict(deadband=120),
 "ki .0005":                  dict(ki=0.0005),
 "rate alpha .25 (12 Hz D)":  dict(rate_alpha=0.25),
 "kv.0048 a.1 ki.0005":       dict(kv=0.0048, speed_alpha=0.1, ki=0.0005),
 "kv.0048 a.1 ki.0005 kd12":  dict(kv=0.0048, speed_alpha=0.1, ki=0.0005, kd=12),
}
w = sys.argv[1] if len(sys.argv) > 1 else "AB"
if "A" in w:
    print("== (a) validation on plant N"); table([dict(N, **c) for c in A.values()], list(A), T=12, t0=5)
if "B" in w:
    print("\n== (b) remedies on plant N"); table([dict(N, **c) for c in B.values()], list(B), T=14, t0=6)
