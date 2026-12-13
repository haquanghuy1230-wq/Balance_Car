# Candidate gain sets (no new firmware features, db 100) across plant variants. argv[1] = plant key.
import sys
from nlsim_comp import table
B = dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4)
PL = {"N": B, "N_gain0.85": dict(B, ts=0.425, w0=13.8 * 0.85), "N_gain1.15": dict(B, ts=0.575, w0=13.8 * 1.15),
      "backlash5": dict(B, backlash_deg=5), "stickslip_noBL": dict(fs=220, fc=100, backlash_deg=0, Jr=6e-4)}
CUR = dict(kp=200, kd=14, kv=0.0022, kff=0.8, ki=0.0015)
C = {"CURRENT kd14 Kv1.24 ki.0015": {},
     "R1 kd16 Kv1.20 ki.0015": dict(kd=16, kv=0.0020),
     "R2 kd18 Kv1.20 ki.0015": dict(kd=18, kv=0.0020),
     "R3 kd16 Kv1.16 ki.0008": dict(kd=16, kv=0.0018, ki=0.0008),
     "R4 kd18 Kv1.16 ki.0015": dict(kd=18, kv=0.0018),
     "R5 kd16 Kv1.20 ki.0015 alpha.1": dict(kd=16, kv=0.0020, speed_alpha=0.1)}
k = sys.argv[1]
print(f"=== plant {k}")
table([{**PL[k], **CUR, **v} for v in C.values()], list(C), T=14, t0=6)
