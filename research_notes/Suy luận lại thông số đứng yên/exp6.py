# Discriminator from run 40: jitter absent during the steady -150..-230 c/s drift (duty -340..-170, 0 flips),
# present at zero mean speed. Which plant variant shows a cycle at v~0 but none while drifting?
from nlsim import table
V = {
 "N bl3 f140/110":            dict(fs=140, fc=110, backlash_deg=3, Jr=6e-4),
 "bl3 f160/90 (big stiction)": dict(fs=160, fc=90, backlash_deg=3, Jr=6e-4),
 "bl1.5 f140/110":            dict(fs=140, fc=110, backlash_deg=1.5, Jr=6e-4),
 "stick-slip f220/100 no bl": dict(fs=220, fc=100),
 "stick-slip f220/100 bl1.5": dict(fs=220, fc=100, backlash_deg=1.5, Jr=6e-4),
}
cases, names = [], []
for n, v in V.items():
    for lo in (0.0, 0.2):
        cases.append(dict(v, kd=14, kv=0.0053, lean_off=lo)); names.append(f"{n}, sp err {lo}")
table(cases, names, T=12, t0=5)
