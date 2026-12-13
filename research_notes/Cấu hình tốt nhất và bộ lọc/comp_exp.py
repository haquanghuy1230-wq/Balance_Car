# Jitter remedies on plant N (backlash 3 deg wheel side = 17 counts, Jr 6e-4, Coulomb 140/110) with the CURRENT gains.
import sys
from nlsim_comp import table
N = dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4)
CUR = dict(kp=200, kd=14, kv=0.0022, kff=0.8, ki=0.0015)
which = sys.argv[1] if len(sys.argv) > 1 else "A"
G = {
 "A": {  # gains
  "baseline CURRENT": {}, "ki 0": dict(ki=0), "ki .0005": dict(ki=0.0005), "ki .001": dict(ki=0.001),
  "kd 16": dict(kd=16), "kd 18": dict(kd=18), "kd 16 ki .0008": dict(kd=16, ki=0.0008), "kd 18 ki .0005": dict(kd=18, ki=0.0005),
  "kd 16 ki .0008 speed_alpha .1": dict(kd=16, ki=0.0008, speed_alpha=0.1), "speed_alpha .1": dict(speed_alpha=0.1),
  "Kv_tot 1.10 (kv .0015)": dict(kv=0.0015), "Kv_tot 1.40 (kv .003)": dict(kv=0.003),
  "duty cap 3600": dict(duty_lim=3600), "brake at duty 0 (no coast)": dict(coast0=0)},
 "B": {  # deadband shape / size
  "db 100 step (baseline)": {}, "db 0": dict(deadband=0), "db 50": dict(deadband=50), "db 80": dict(deadband=80),
  "db 120": dict(deadband=120), "db 140": dict(deadband=140),
  "db 100 linear ramp 50": dict(db_mode=1, db_ramp=50), "db 100 linear ramp 150": dict(db_mode=1, db_ramp=150),
  "db 100 linear ramp 300": dict(db_mode=1, db_ramp=300), "db 100 tanh 50": dict(db_mode=2, db_ramp=50),
  "db 100 tanh 150": dict(db_mode=2, db_ramp=150), "db 140 linear ramp 150": dict(deadband=140, db_mode=1, db_ramp=150)},
 "C": {  # dither, gap traversal, measurement play operator
  "baseline": {}, "dither 50": dict(dither=50), "dither 100": dict(dither=100), "dither 150": dict(dither=150),
  "dither 100 db 50": dict(dither=100, deadband=50),
  "gap 17c kick 300": dict(gap_cnt=17, kick=300), "gap 17c kick 600": dict(gap_cnt=17, kick=600),
  "gap 9c kick 400": dict(gap_cnt=9, kick=400), "gap 17c kick 1000": dict(gap_cnt=17, kick=1000),
  "play 4c": dict(play_cnt=4), "play 8c": dict(play_cnt=8), "play 12c": dict(play_cnt=12),
  "play 8c + kd 16": dict(play_cnt=8, kd=16), "play 8c + db ramp 150": dict(play_cnt=8, db_mode=1, db_ramp=150)},
}[which]
print(f"=== group {which}: plant N, current gains kp200 kd14 kv.0022 kff.8 ki.0015 db100, 14 s, metrics after 6 s")
table([{**N, **CUR, **v} for v in G.values()], list(G), T=14, t0=6)
