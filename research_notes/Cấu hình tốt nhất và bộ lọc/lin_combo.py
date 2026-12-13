# Linear (discrete, filters, refit model) margins of the candidate gain sets.
from lqr_map import lin_report, P
p = P()
S = {"C0 CURRENT kd14 Kv1.24 ki.0015": dict(kp=200, kd=14, kv=0.0022, kff=0.8, ki=0.0015),
     "kd14 Kv1.24 ki.0005": dict(kp=200, kd=14, kv=0.0022, kff=0.8, ki=0.0005),
     "kd16 Kv1.24 ki.0015": dict(kp=200, kd=16, kv=0.0022, kff=0.8, ki=0.0015),
     "C1 kd18 Kv1.24 ki.0015": dict(kp=200, kd=18, kv=0.0022, kff=0.8, ki=0.0015),
     "kd18 Kv1.24 ki.0008": dict(kp=200, kd=18, kv=0.0022, kff=0.8, ki=0.0008),
     "C2 kd16 Kv1.10 ki.0015": dict(kp=200, kd=16, kv=0.0015, kff=0.8, ki=0.0015),
     "C6 kd18 Kv1.16 ki.0015": dict(kp=200, kd=18, kv=0.0018, kff=0.8, ki=0.0015),
     "kd16 Kv1.16 ki.0008": dict(kp=200, kd=16, kv=0.0018, kff=0.8, ki=0.0008),
     "kd18 Kv1.20 ki.0008": dict(kp=200, kd=18, kv=0.0020, kff=0.8, ki=0.0008)}
for n, g in S.items():
    lin_report(n, g, p)
