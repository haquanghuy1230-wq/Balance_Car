# 16-byte logs (2026-12-19), decode with `python log16.py NAME.hex`

| Log | Firmware / duty | What |
|---|---|---|
| runA | c474709, 60 % | standing + lay-down only, the push fell outside the 5 s window |
| runA2 | c474709, 60 % | one push (79 deg/s), recovered in ~1.05 s |
| runB | c474709, 60 % | push 1 (54 deg/s) recovered; push 2 3.1 s later (~140 deg/s) fell: duty at 2160, wheels stuck at ~2510 counts/s |
| runB70 | c474709, **really 60 %** | duty_limit 2520 written, but motor_set still clamped at MOTOR_DUTY_MAX 2160 and the log stored the request (2520). Fixed in 8744146 / abe8e19 |
| runB70b | abe8e19, 70 % | one strong backward push (188 deg/s) fell; wheels reached 2941 counts/s, ~2x the acceleration of 60 % |
| wheels60/70/80 | wheels lifted, test_left/right | max wheel speed 2580 / 3030 / 3470 counts/s (`wheels_up.sh <duty> <name>`) |

Comparison plot of runB push 1, push 2 and runA2: `plot_runB_pushes.py` -> `plot_runB_pushes.png`.
Stand-alone (no log) after making 70 % the default: light single pushes recover, a slightly stronger one falls.
