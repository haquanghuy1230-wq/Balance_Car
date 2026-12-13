# Jitter remedies at the CURRENT firmware gains (runs 54-58). argv[1] = group, argv[2] = plant key (default N).
import sys
from nlsim_v2 import table
B = dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4)
PL = {"N": B, "N_seed2": dict(B, seed=2), "gain0.85": dict(B, ts=0.425, w0=13.8 * 0.85), "gain1.15": dict(B, ts=0.575, w0=13.8 * 1.15),
      "backlash5": dict(B, backlash_deg=5), "backlash1.5": dict(B, backlash_deg=1.5), "stickslip_noBL": dict(fs=220, fc=100, backlash_deg=0, Jr=6e-4)}
CUR = dict(kp=200, kd=16, kv=0.0020, kff=0.8, ki=0.0015)
F1kd = 16 - 200 * 0.0020 * 5.69  # kd that makes F1 (speed-loop only) equivalent in D to the current set
G = {
 "db": {"baseline step db100": {}, "tanh w50": dict(db_mode=2, db_ramp=50), "tanh w100": dict(db_mode=2, db_ramp=100),
        "tanh w150": dict(db_mode=2, db_ramp=150), "tanh w200": dict(db_mode=2, db_ramp=200), "tanh w300": dict(db_mode=2, db_ramp=300),
        "ramp w100": dict(db_mode=1, db_ramp=100), "ramp w200": dict(db_mode=1, db_ramp=200),
        "step db80": dict(deadband=80), "step db60": dict(deadband=60), "db80 tanh w150": dict(deadband=80, db_mode=2, db_ramp=150),
        "vel-sign vth30": dict(db_mode=3, fc_vth=30), "vel-sign vth60": dict(db_mode=3, fc_vth=60), "vel-sign vth120": dict(db_mode=3, fc_vth=120)},
 "path": {"baseline": {}, "F1 sp-only 2.85": dict(rate2sp=2.85), "F1 sp-only 5.69": dict(rate2sp=5.69),
        f"F1 sp-only 5.69 kd {F1kd:.1f} (equiv?)": dict(rate2sp=5.69, kd=F1kd), "kd 18.3 (equiv of F1 5.69)": dict(kd=16 + 200 * 0.002 * 5.69),
        "F1 all (incl kff) 5.69": dict(rate2spd=5.69), "F1 all 5.69 kd 11": dict(rate2spd=5.69, kd=11),
        "rate raw (alpha 1)": dict(rate_alpha=1.0), "rate 15 Hz (a.32)": dict(rate_alpha=0.32), "rate 8 Hz (a.2)": dict(rate_alpha=0.2),
        "speed_alpha .1": dict(speed_alpha=0.1), "spd MA4 + a.2": dict(spd_win=4), "spd MA8 no IIR": dict(spd_win=8, speed_alpha=1.0),
        "play 4c": dict(play_cnt=4)},
 "combo": {"baseline": {}, "tanh w150": dict(db_mode=2, db_ramp=150), "tanh w200": dict(db_mode=2, db_ramp=200),
        "speed_alpha .1": dict(speed_alpha=0.1), "tanh w150 + a.1": dict(db_mode=2, db_ramp=150, speed_alpha=0.1),
        "play 4c": dict(play_cnt=4), "tanh w150 + play 4c": dict(db_mode=2, db_ramp=150, play_cnt=4),
        "kv .0018": dict(kv=0.0018), "kd 18": dict(kd=18)},
}.get(sys.argv[1] if __name__ == "__main__" else "", {})
if __name__ == "__main__":
  k = sys.argv[2] if len(sys.argv) > 2 else "N"
  print(f"=== group {sys.argv[1]} plant {k}: kp200 kd16 kv.0020 kff.8 ki.0015 db100, 14 s, metrics after 6 s")
  table([{**PL[k], **CUR, **v} for v in G.values()], list(G), T=14, t0=6)
