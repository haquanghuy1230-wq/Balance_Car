# Max wheel speed in a wheels-up test log (log16 format): 100 ms moving average of dl, dr.
import sys, numpy as np, log16 as L
b, p, k = L.load_saved(sys.argv[1]); g = L.decode(b, p, k)
on = g['duty'] != 0
w = 20  # 20 x 5 ms = 100 ms
ma = lambda x: np.convolve(x, np.ones(w) / w, 'valid') / L.DT
print(f"{sys.argv[1]}: duty {int(g['duty'][on].max()) if on.any() else 0}, on {on.sum() * L.DT:.2f} s, "
      f"max left {ma(g['dl']).max():.0f}, right {ma(g['dr']).max():.0f}, "
      f"mean (both) over last 0.5 s on {((g['dl'] + g['dr']) / 2)[np.flatnonzero(on)[-100:]].mean() / L.DT:.0f} counts/s")
