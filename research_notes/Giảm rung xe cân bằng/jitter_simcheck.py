# Does plant N (3 deg backlash) show the same motor->wheel lag signature as the logs?  python jitter_simcheck.py > out_jitter_simcheck.txt
# Same method as jitter_backlash.py, applied to simulated true pitch (log 'th') and motor-side counts (log 'pos').
import numpy as np
from jitter_model import CUR
_src = open('jitter_backlash.py', encoding='utf-8').read()  # reuse helpers without running its analysis
exec(_src.split('\nA_DLPF')[0]); exec('def play' + _src.split('\ndef play')[1].split('\nassert')[0])
from jitter_common import band, DT
from nlsim_comp import run

PLS = [('backlash 3 deg (plant N)', 3.0), ('backlash 1.5 deg', 1.5), ('no backlash', 0.0)]
log, alive = run([{**CUR, 'fs': 140, 'fc': 110, 'Jr': 6e-4, 'backlash_deg': b, 'seed': 1} for _, b in PLS], T=10.0)
kg, kt = coefs(0.085); k0 = int(3 / DT)
for i, (name, _) in enumerate(PLS):
    th = np.radians(log['th'][k0:, i]); thdd = np.gradient(np.gradient(th, DT), DT)
    aw = integ2(kg * (th - th.mean()) - kt * thdd) * CNT
    enc = log['pos'][k0:, i]
    def r2(x):
        x = band(x, 1.5, 20); k = np.sum(x * aw) / np.sum(x * x); return 1 - np.var(aw - k * x) / np.var(aw)
    bd = max((r2(np.roll(enc, L)), L * 5) for L in range(0, 11))
    bp = max((r2(play(enc, h)), h) for h in np.arange(0, 21, 1.0))
    print(f'{name:26s}: pitch sd {np.degrees(th).std():.3f}; zero-lag R2 {r2(enc):.3f}; best delay {bd[1]} ms R2 {bd[0]:.3f}; best play half-width {bp[1]:.0f} cnt R2 {bp[0]:.3f}')
