# Which nonlinearity reproduces run 40 (kp200 kd14 kv0.0053 ki0 db100): CF pitch p-p ~1.0-1.2 deg,
# duty ~-430..+500, period ~0.30-0.33 s, 3-4 duty sign flips per 0.5 s, sp_off ~-1.9..+1.6.
from nlsim import table
F = dict(fs=140, fc=110)
cases = {
 "linear (no fric/backlash/quant/noise)": dict(fs=0, fc=0, quant=0, noise=0, coast0=0, deadband=0),
 "quant+noise only, db0":                 dict(fs=0, fc=0, deadband=0),
 "quant+noise, db100, no friction":       dict(fs=0, fc=0),
 "friction 140/110, db100":               dict(F),
 "friction, db100, no quant/noise":       dict(F, quant=0, noise=0),
 "friction, db50":                        dict(F, deadband=50),
 "friction, db140":                       dict(F, deadband=140),
 "friction, db100, no coast at 0":        dict(F, coast0=0),
 "friction, db100, backlash 1 deg":       dict(F, backlash_deg=1),
 "friction, db100, backlash 2 deg":       dict(F, backlash_deg=2),
 "friction, db100, backlash 4 deg":       dict(F, backlash_deg=4),
 "no friction, db0, backlash 2 deg":      dict(fs=0, fc=0, deadband=0, backlash_deg=2),
 "friction, db100, lean_off +0.3":        dict(F, lean_off=0.3),
 "friction, db100, Jr 1e-4":              dict(F, Jr=1e-4),
 "friction 160/140, db100":               dict(fs=160, fc=140),
 "friction 100/80, db100":                dict(fs=100, fc=80),
}
table(list(cases.values()), list(cases.keys()), T=10, t0=4)
