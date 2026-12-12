# Mechanism hypotheses that give a ~0.2-0.4 s limit cycle at run-40 gains, and the effect of remedies.
import sys
from nlsim import table
H = {
 "H1 overcomp(db100>fc70)": dict(fs=100, fc=70),
 "H2 backlash 3deg, fc110": dict(fs=140, fc=110, backlash_deg=3),
 "H3 backlash 2deg, fc90 ": dict(fs=120, fc=90, backlash_deg=2),
}
R = {
 "run40 kp200 kd14 kv.0053": {},
 "kd 18":                    dict(kd=18),
 "kd 22":                    dict(kd=22),
 "kv .0045":                 dict(kv=0.0045),
 "kv .0060":                 dict(kv=0.006),
 "ki .0005":                 dict(ki=0.0005),
 "ki .001":                  dict(ki=0.001),
 "db 50":                    dict(deadband=50),
 "db 80":                    dict(deadband=80),
 "speed alpha .1":           dict(speed_alpha=0.1),
 "speed alpha .4":           dict(speed_alpha=0.4),
 "speed 20ms (div4, a.5)":   dict(speed_div=4, speed_alpha=0.5),
 "speed 40ms (div8, a.7)":   dict(speed_div=8, speed_alpha=0.7),
 "kd22 ki.0005 db80":        dict(kd=22, ki=0.0005, deadband=80),
 "kd22 ki.0005 db80 20ms":   dict(kd=22, ki=0.0005, deadband=80, speed_div=4, speed_alpha=0.5),
}
which = sys.argv[1:] or list(H)
for h in H:
    if not any(h.startswith(w) for w in which):
        continue
    print("\n=====", h)
    table([dict(H[h], **r) for r in R.values()], list(R.keys()), T=12, t0=5)
