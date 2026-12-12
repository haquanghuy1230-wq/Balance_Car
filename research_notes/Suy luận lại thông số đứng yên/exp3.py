# Period/amplitude matching for run 40 (target: CF pitch p-p ~1.0-1.2 deg, T ~0.30-0.33 s, duty ~+-450,
# sp_off ~+-1.7). Vary rotor inertia, gear/tyre stiffness, backlash size, deadband-vs-friction.
from nlsim import table
C = {
 "bl3 fc110 Jr3e-4 K60 (H2)":     dict(fs=140, fc=110, backlash_deg=3),
 "bl3 fc110 Jr6e-4":              dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4),
 "bl3 fc110 Jr1e-3":              dict(fs=140, fc=110, backlash_deg=3, Jr=1e-3),
 "bl3 fc110 K20 (soft tyre)":     dict(fs=140, fc=110, backlash_deg=3, K_gear=20),
 "bl3 fc110 Jr6e-4 K20":          dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4, K_gear=20),
 "bl5 fc110 Jr6e-4":              dict(fs=140, fc=110, backlash_deg=5, Jr=6e-4),
 "bl3 fc80 (overcomp20) Jr6e-4":  dict(fs=110, fc=80, backlash_deg=3, Jr=6e-4),
 "bl2 fc60 (overcomp40) Jr6e-4":  dict(fs=90, fc=60, backlash_deg=2, Jr=6e-4),
 "no bl, fc50 (overcomp50)":      dict(fs=80, fc=50),
 "no bl, fc30 (overcomp70)":      dict(fs=60, fc=30),
 "bl3 fc110 Jr6e-4 l .10":        dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4, l=0.10),
 "bl3 fc110 Jr6e-4 ts .35":       dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4, ts=0.35),
}
table(list(C.values()), list(C.keys()), T=12, t0=5)
