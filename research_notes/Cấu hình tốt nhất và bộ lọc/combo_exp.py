# Combined remedies vs plant variants (robustness of the ranking). argv[1] = plant key.
import sys
from nlsim_comp import table
PL = {"N": dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4),
      "N_seed2": dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4, seed=2),
      "N_seed3": dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4, seed=3),
      "backlash1.5": dict(fs=140, fc=110, backlash_deg=1.5, Jr=6e-4),
      "backlash5": dict(fs=140, fc=110, backlash_deg=5, Jr=6e-4),
      "overcomp_noBL": dict(fs=100, fc=70, backlash_deg=0, Jr=6e-4),
      "stickslip_noBL": dict(fs=220, fc=100, backlash_deg=0, Jr=6e-4),
      "N_gain0.85": dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4, ts=0.425, w0=13.8*0.85)}  # weak battery: torque and speed -15 %
CUR = dict(kp=200, kd=14, kv=0.0022, kff=0.8, ki=0.0015)
C = {"C0 CURRENT": {},
     "C1 kd18": dict(kd=18),
     "C2 kd16 Kv1.10": dict(kd=16, kv=0.0015),
     "C3 kd16 Kv1.10 db80": dict(kd=16, kv=0.0015, deadband=80),
     "C4 kd16 Kv1.10 db80 tanh100": dict(kd=16, kv=0.0015, deadband=80, db_mode=2, db_ramp=100),
     "C5 kd16 Kv1.16 db80 alpha.1": dict(kd=16, kv=0.0018, deadband=80, speed_alpha=0.1),
     "C6 kd18 Kv1.16 db80": dict(kd=18, kv=0.0018, deadband=80),
     "C7 kd16 Kv1.16 db80 play4": dict(kd=16, kv=0.0018, deadband=80, play_cnt=4),
     "C8 kd18 Kv1.16 db80 gap9 kick300": dict(kd=18, kv=0.0018, deadband=80, gap_cnt=9, kick=300)}
k = sys.argv[1]
print(f"=== plant {k}: {PL[k]}")
table([{**PL[k], **CUR, **v} for v in C.values()], list(C), T=14, t0=6)
