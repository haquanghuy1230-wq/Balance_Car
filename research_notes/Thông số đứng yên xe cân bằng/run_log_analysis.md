# Run-log analysis: which controller parameters give the best standstill (runs 12-27)

Data base: 16 ground runs, one text log each. Each log holds the **last ~8 s of the run** (logger mode 3: the trigger is the moment the run ends, i.e. TRIPPED at |err| > 25 deg, stall trip, or disarm), as 16 windows of 500 ms (max|err|, duty min..max, duty sign flips, mean wheel L/R counts/s, sp_off range, and from run 22 a position = cumulative mean wheel counts since log start), plus 50 ms rows for the last 1.4 s. Raw 5 ms samples are not in the text files, so everything below has 500 ms (windows) or 50 ms (rows) resolution. The last window (-400..+100 ms) always contains the trip/lay-down and is excluded from all stats.

Metrics script: `standstill_stats.py` (stdlib, `python -I standstill_stats.py`), in the scratchpad folder next to the logs. Note: that scratchpad is a temp folder and can be wiped; copy the logs + script elsewhere if they matter. Abbreviations: S = `file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/`. Links below use that folder.

Sample size warning that applies to every section: each parameter set was run 1-2 times (most only once), the cable confound was present in every run, and the logs only cover the last 8 s. No claim below is statistically established; they are "N of M runs" observations.

## Q1. Standstill quality and oscillation, per run

### Takeaway
Only 5 of 16 runs contain a still phase of >= 2 s in the logged 8 s (r13, r17, r19, r23, r25). In a still phase max|err| per 500 ms is 0.3-0.9 deg, wheels average < 40 counts/s, and duty sits one-sided at about 100-160 (just inside the breakaway zone). Oscillating runs show two modes: a small fast one (~0.75-1.5 s period, 2-5 deg) and a large slow one (~2-3 s period, 6-21 deg) that is usually **sustained or irregular rather than cleanly exponentially growing**.

### Cited Findings
Per-run metrics (windows excluding the final one; "calm" = window max|err| <= 1.0 deg; wheel rms = RMS over windows of mean L/R speed; "sign ch." = sign changes of window wheel speed among windows with |speed| > 150 counts/s; "in-db win" = windows with all |duty| < 250; "clamp win" = windows touching |duty| = 2160) — computed by [standstill_stats.py](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/standstill_stats.py) from the run logs in the same folder:

| run | kp/kd/sp/kv/ki/kff/db | calm win /15 | longest calm | median / peak max|err| | calm-win mean max|err| | calm-win duty half-range | wheel rms (cnt/s) | sign ch. | in-db win | clamp win | pos range (cnt) | osc. character (from windows) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 12 | 150/11/2.9/.001/.0005/0/100 | 3 | 0.5 s | 1.8 / 9.1 | 0.90 | 187 | 430 | 6 | 1 | 0 | - | small ~1 s rocking (0.8-1.8 deg) then one 9 deg swing |
| 13 | 150/11/3.2/.001/.0005/0/100 | 7 | 3.5 s | 1.5 / 18.4 | 0.41 | 102 | 467 | 2 | 6 | 2 | - | still, then push (user) 18 deg, recovered to ~3.5 deg, ~0.75 s period in rows |
| 14 | 150/11/3.2/.0015/.0003/0/100 | 0 | 0 | 3.5 / 13.6 | - | - | 729 | 5 | 0 | 3 | - | ~2 s back-and-forth, sp_off hits +-3.0 |
| 15 | 150/11/3.2/.001/.0005/0/100 (+D filter) | 0 | 0 | 6.5 / 23.1 | - | - | 1022 | 7 | 0 | 3 | - | ~2 s, 5-23 deg, after push |
| 16 | 150/12/3.2/.001/.0005/0/100 | 3 | 1.5 s | 3.6 / 16.0 | 0.70 | 180 | 675 | 3 | 0 | 2 | - | still 1.5 s, push 16 deg, then 2-5 deg drift back |
| 17 | 150/12/3.2/.001/.0005/0.3/100 | **10** | **4.5 s** | **0.9** / 7.4 | 0.86 | 243 | 438 | 1 | 3 | 0 | - | still 6.5 s (user), push at -1.4 s |
| 18 | 150/12/3.6/.001/.0005/0.5/100 | 2 | 1.0 s | 1.9 / 13.9 | 0.70 | 261 | 749 | 4 | 0 | 3 | - | ~1 s rocking at 1.6-2 deg for 3.5 s, then growth to 14 deg in 2 s |
| 19 | 150/12/3.6/.001/.0005/0.3/100 | 7 | 3.0 s | 1.5 / 21.1 | 0.67 | 179 | 795 | 3 | 0 | 2 | - | growth 1 -> 2 -> 6 -> 16 -> 21 deg over ~3 s |
| 20 | 150/12/3.6/.001/.0005/0.2/100 | 3 | 0.5 s | 2.0 / 23.2 | 0.50 | 267 | 843 | 4 | 0 | 3 | - | 2 deg for 4 s, then 4 -> 13 -> 23 deg |
| 21 | 150/12/3.2/.001/.0005/0.3/100 (= r17) | 0 | 0 | 5.7 / 11.8 | - | - | 1087 | 5 | 0 | 4 | - | ~2-3 s period, 6-12 deg, sustained |
| 22 | 150/12/3.2/.001/.0005/0/100 | 0 | 0 | 4.6 / 16.8 | - | - | 694 | 10 | 0 | 2 | -64..+1068 | ~1-1.5 s period, steady 3.2-5.3 deg for 5 s (limit cycle) |
| 23 | 150/12/3.2/0/0/0/100 (PD) | 4 | 2.0 s | 2.5 / 5.3 | **0.35** | **47** | **336** | 4 | 4 | 0 | +82..+474 | decaying 5 -> 3 -> 1.3 -> 0.3 deg, then fully stopped |
| 24 | 150/12/3.2/.0003/0/0/100 | 1 | 0.5 s | 9.2 / 21.4 | 1.00 | 282 | 999 | 6 | 0 | 4 | -868..+646 | ~2-2.5 s period, irregular 3 -> 16 -> 11 -> 21 deg |
| 25 | 150/12/3.2/0/0/0/100 (PD) | 6 | 3.0 s | 1.8 / 21.5 | 0.72 | 240 | 827 | 2 | 2 | 3 | +59..+2919 | decaying 3 -> 0.5 deg over 4.5 s, then 1.5 s at 16-21 deg forward, +2800 cnt travel |
| 26 | 150/13/3.2/0/0/0/100 (PD) | 1 | 0.5 s | 2.3 / 16.7 | 0.60 | 184 | 643 | 4 | 2 | 1 | -664..+627 | 1.5 deg for 2.5 s, then 4 -> 7 -> 11 -> 17 deg |
| 27 | 150/12/3.2/0/0/0/130 (PD) | 0 | 0 | 7.7 / 11.5 | - | - | 895 | 5 | 0 | 0 | -828..+332 | ~2-3 s period, 8-11.5 deg, sustained (limit cycle) |

- Run 23 last still phase (50 ms rows, -1400..-850 ms): pitch 3.45-3.50 deg, duty +141..+151, dL = dR = 0, i.e. motor holding at constant duty without turning — [run23.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run23.txt)
- Run 23 decay sequence of window max|err|: 5.3, 4.1, 3.3, 5.3, 5.0, 3.4, 2.5, 3.1, 1.3, 1.3, 0.5, 0.3, 0.3, 0.3 deg — the only clearly decaying-to-zero run in the set — [run23.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run23.txt)
- Run 22 window max|err| stays 3.2-5.3 deg from -5900 to -400 ms (11 windows) with wheel speed alternating sign almost every window (10 sign changes over 14 moving windows) — a constant-amplitude cycle, not a growing one — [run22.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run22.txt)
- Run 27 per-half-cycle peak max|err|: 8.7, 8.2, 8.8, 9.1, 11.5 deg; wheel-speed sign changes at windows 2, 4, 7, 9, 13 -> half periods 1.0-2.0 s (period ~2-3 s); no window touches the 2160 clamp — [run27.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run27.txt)
- Run 12/13 50 ms rows show a faster small-amplitude mode: run 13 err peaks at -1250 ms (+1.83) and -500 ms (+0.71), troughs at -950 (-3.45) -> period ~0.75 s; zero-crossing estimate run 12 ~0.85 s — [run13.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run13.txt), [run12.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run12.txt)
- Growth example run 19: window max|err| 0.7, 0.4, 0.9, 0.5, 1.0, 1.0, 1.5, 1.9, 3.8, 6.1, 6.0, 16.0, 21.1 deg (roughly x1.5-2.5 per 0.5-1 s once > 1.5 deg) — [run19.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run19.txt)

### Inferences
- Two behaviours exist: (a) fast ~0.75-1.5 s small rocking (r12, r13 after push, r18 early, r22), (b) slow ~2-3 s large swings (r14, r15, r21, r24, r26, r27). Constant amplitude in r22 and r27 points to a nonlinear limit cycle (friction/deadband, backlash, motor back-EMF, or an external spring such as the cable), not to a linear instability, which would grow until the fall.
- Period numbers from 500 ms windows are Nyquist-limited: anything below ~1 s is under-resolved; treat the 1-1.5 s r22 figure as approximate.

### Gaps
- No raw 5 ms data in the logs, so no true RMS of err/duty in calm phases, no spectral period, no exponential growth rate fit. Re-dumping the raw ring (or logging all 1600 samples as CSV) would allow this.
- The logs hold only the last 8 s; the beginning of each run (e.g. most of r17's 6.5 s still phase) is not visible.

## Q2. Is the slow oscillation tied to a parameter, to drift/cable, or random?

### Takeaway
No single parameter separates good from bad runs: the **same config gave opposite outcomes** (r17 still 4.5 s vs r21 oscillating; r16 vs r22; r23/r25 still vs nothing else identical). The strongest single piece of evidence is a set of "held" states (car leaning 4-7 deg with duty 400-800 and wheels stopped for 0.5-1 s) that a free inverted pendulum cannot do, which points to an external force (cable or contact) in at least 2 runs.

### Cited Findings
- Same parameters, opposite outcome: r17 (kp150 kd12 sp3.2 kv.001 ki.0005 kff0.3) 10/15 calm windows, median max|err| 0.9; r21 identical config 0/15 calm, median 5.7, sustained 6-12 deg — [run17.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run17.txt), [run21.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run21.txt)
- r16 and r22 share kd12 kv.001 ki.0005 kff0: r16 still 1.5 s at start then push; r22 never calm (limit cycle 3-5 deg) — [run16.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run16.txt), [run22.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run22.txt)
- Held state, run 26, -900..-200 ms: pitch 6.7-8.1 deg (err +3.5..+4.9), duty +506..+836, dL = dR = 0 for ~700 ms; position at the time +553..+627 counts, the most forward value in that log. Duty is far above the 120-160 breakaway, yet wheels do not turn and the car does not fall — [run26.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run26.txt)
- Held state, run 14, -3400..-2400 ms: duty +405..+432 / +142..+406, wheels 0-2 counts/s, sp_off 0, max|err| 2.1 for 1 s (implied pitch ~5.3 deg from duty) — [run14.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run14.txt)
- Stall trip is >= 1080 duty with <= 1 count/5 ms for 0.5 s, so these holds (400-840 duty) never trip — [main.c line 113-114](file:///C:/Fresher_BV/Balance_Car/Src/main.c)
- Run 25 ends with 1.5 s at err 16-21 deg, duty 1630-2160, both wheels 1200-2440 counts/s, +2800 counts of travel, without falling — not possible for a free car leaning 20 deg; consistent with a hand/cable/obstacle holding it (user's note doesn't mention a push) — [run25.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run25.txt)
- Run 19 at -550..-450 ms: err 0.70 -> 2.56 -> 5.50 deg in 100 ms while wheels move only +1..+2 counts/5 ms — [run19.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run19.txt)
- corr(|position|, window max|err|) in runs 22-27: +0.16, -0.10, +0.70, +0.80, +0.65, +0.52 — [standstill_stats.py](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/standstill_stats.py)
- Position is the cumulative wheel count since log start, not since arming — [log_analyse.py](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/log_analyse.py)

Parameter tally (counting "still phase >= 2 s in log" as good):
- Speed loop on (kv/ki != 0): 3 of 12 good (r13, r17, r19). PD only: 2 of 4 good (r23, r25); the 2 bad PD runs each changed one thing (kd 13 in r26, deadband 130 in r27), 1 run each.
- kff > 0: 1 of 5 good (r17; r19 had 3 s calm before growing). kff 0: 4 of 11.
- setpoint 3.6: 0 of 3 fully good (r18, r19, r20 all grew without a push), but every one of them also had kff > 0, so the two cannot be separated.
- kv 0.0003 alone (r24): 1 run, the worst growth (to 21 deg).
- kd 11 vs 12 vs 13: 4 / 11 / 1 runs, with the D filter added between them (r15); no usable contrast.
- deadband 130: 1 run (r27), sustained 8-11 deg cycle.

### Inferences
- The same-config pairs (r17/r21, r16/r22) show that run-to-run conditions (start position, cable slack, floor spot) matter at least as much as the parameter changes being tested. Single-run comparisons cannot rank parameters.
- The r19 jump (about 1.9 deg in 50 ms at ~1-2 deg lean) is far faster than gravity alone should give. Rough estimate, assuming a 5-10 cm CoM height (not measured): gravity gives ~0.1-0.2 deg extra in 50 ms. Forward wheel drive would tilt the body backward, not forward. So an external tug is a plausible cause, but this rests on an assumed CoM height.
- Weakly supported: setpoint 3.6 is worse (3/3 grew), but confounded with kff.
- Weakly supported: any speed-loop term with kp150/kd12 makes standstill worse (r24 kv only grew; r22 limit cycle). But r17 and r19 had long calm phases with the speed loop on.
- The position correlation is positive in 4 of 6 runs, but bigger swings mechanically make bigger excursions. Because position resets at log start, a fixed "cable reach" position cannot be compared across runs. So this neither proves nor rules out the cable.

### Gaps
- No direct measurement of cable tension or of the car's absolute position relative to the laptop; the cable hypothesis rests on indirect "held state" evidence in r14, r26 (and r25), plus user notes (r17 "hit laptop/cable", r19 "reached cable limit").
- With only 1-2 runs per config, no claim of the type "kff makes it worse" is statistically supported.

## Q3. Phase relationship, saturation, clamp, deadband dwelling

### Takeaway
Duty leads pitch error by ~100-150 ms (the D term). Wheel speed follows duty within <= 50 ms and runs close to the free-running speed for that duty, so it is roughly in phase with pitch error. Little torque is left to accelerate the wheels under the car, and recovery from 5-9 deg takes 0.5-1 s. Before a swing starts, duty sits **one-sided at ~+100..+160 with zero flips** (stuck, not chattering). The swing then starts as a slow creep that has to pass the breakaway before the wheels move: a stick-slip signature. The 2160 clamp is hit in big swings but is not needed for the sustained cycle (r27: 0 clamp windows).

### Cited Findings
- Run 22 rows: duty peaks +1253 at -1200 ms, err peaks +5.29 at -1050 ms (duty leads ~150 ms); wheels +6 counts/5 ms (1200 counts/s) from -1200 to -1050 ms, i.e. wheel-speed peak before or at the pitch peak — [run22.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run22.txt)
- Run 13 rows: duty peak +594 at -1350 ms vs err peak +1.83 at -1250 ms; duty min -631 at -1000 ms vs err min -3.45 at -900 ms (duty leads ~100 ms) — [run13.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run13.txt)
- Run 27 rows -1400..-550 ms: err +4.3..+9.5 deg for ~850 ms with duty +820..+1598 and wheels +4..+9 counts/5 ms (800-1800 counts/s). Ground rule ~1.35 counts/s per duty above ~200 gives ~1500-1900 counts/s at duty 1300-1600, so the wheels run near their free speed for the applied duty (user's ground measurement) — [run27.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run27.txt)
- Run 27 rows -500..-350 ms: err still +1.5..+2.8 deg but duty drops to +226..+302 (D term from the falling-back rate) and wheels 0..+1 counts/5 ms; err then crosses to -2.8 deg by -150 ms (overshoot) — [run27.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run27.txt)
- Pre-swing dwell, one-sided duty, 0 flips: r13 windows -5400..-3900 duty -158..-103 (wheels 0..-12 counts/s); r23 rows -1400..-850 duty +141..+151; r19 rows -1400..-650 duty +102..+154 (one sample -102). r13 window -6400..-5900 is the one exception with 37 flips (chatter -112..+109) — [run13.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run13.txt), [run23.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run23.txt), [run19.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run19.txt)
- Breakaway creep, r23 rows -850..-350 ms: pitch 3.50 -> 3.59 -> 3.97 ... 6.35 deg while duty climbs 165 -> 352 -> 594 -> 840. Wheels only +1..+2 counts/5 ms (200-400 counts/s) during that time, then the run ends with duty at the 2160 clamp at err 10-14 deg — [run23.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run23.txt)
- Clamp-touching windows (excl. final): r13 2, r14 3, r15 3, r16 2, r18 3, r19 2, r20 3, r21 4, r22 2, r24 4, r25 3, r26 1; r12, r17, r23, r27 0 — [standstill_stats.py](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/standstill_stats.py)
- At the 2160 clamp, wheel speed reaches 1900-2440 counts/s (r19 2278/2208, r20 1888/1852, r25 1986/2442), close to 60 % of the ~4500 counts/s wheels-up full-duty speed. In r25 the right wheel is 23 % faster than the left at the same duty — [run25.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run25.txt), [run19.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run19.txt)
- Controller: u = kp*err + kd*rate_f + kff*speed; +-deadband added when |u| >= 1; clamp duty_limit — [balance.c](file:///C:/Fresher_BV/Balance_Car/Src/balance.c)

### Inferences
- Static dead zone in pitch: with kp 150 and deadband 100, the wheels only start (breakaway 120-160 duty) when |kp*err + kd*rate| > ~20-60, i.e. |err| > ~0.15-0.4 deg at rest. That matches the calm-window max|err| of 0.3-0.4 deg (r13, r23) and the rest pitches 0.2-0.26 deg off the setpoint. With deadband 130 (r27) the step at err = 0 already sits at the breakaway, which makes the near-zero region relay-like. That is consistent with r27's sustained cycle (1 run).
- The limit-cycle mechanism the rows support: a stuck phase, then a creep past breakaway, then the wheels chase at close to their free speed (little torque, which is why the error stays 5-9 deg for ~1 s). The D term then pulls duty back into the 200-300 friction zone while err is still +1.5-2.8, the wheels stall, and the body falls through to the other side (r27, r22). Backlash in the GA25 gearbox would act the same way and cannot be told apart from this data.
- Wheel speed saturation (~2200-2400 counts/s at the 60 % clamp) matters only in the large (> 10 deg) swings, not for the small-amplitude standstill problem.

### Gaps
- 50 ms rows exist only for the final 1.4 s, which is mostly the fall, so phase was read by eye from 3-4 runs (r13, r22, r23, r27), not fitted. Cross-correlation over those rows was dominated by the final fall and gave lag 0 (inconclusive).
- No current or torque measurement, so "near free-running speed, little torque" is inferred from the ground speed-per-duty rule, not measured.

## Q4. Effective balance point (pitch at rest, wheels stopped)

### Takeaway
Rest observations bracket the true zero-torque balance point at **~3.0-3.46 deg, most likely ~3.2-3.3 deg**. At 3.0 the car is held with duty about -130, at 3.46-3.5 with duty about +140, so the true point lies between, close to the current setpoint 3.2. The setpoint 3.6 used in runs 18-20 was likely ~0.3-0.4 deg too far forward. Apparent "rest" at 5-8 deg (r14, r26) is an externally held state, not a balance point.

### Cited Findings
- r13 windows -5400..-3900 ms: wheels 0..-12 counts/s, duty -158..-103, sp_off 0. Implied err = (-130 + 100)/150 = -0.2, so pitch ~3.0 deg (calculated by the script: 2.92-3.00) — [run13.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run13.txt)
- r23 rows -1400..-850 ms: measured pitch 3.45-3.50 deg, duty +141..+151, wheels 0, sp_off 0 (windows give 3.46-3.50) — [run23.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run23.txt)
- r19 rows -1400..-700 ms (setpoint 3.6): pitch 3.38-3.57 (median 3.51 over 17 stopped rows), duty mostly +102..+154, wheels 0, sp_off -0.1..-0.3 (speed-loop integral offset makes the effective err positive) — [run19.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run19.txt)
- r17 rows at -1400/-1350 ms: pitch 3.99/3.76 with duty +157/+107, wheels 0 — [run17.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run17.txt)
- Held-not-balanced: r14 implied 5.3 deg at duty ~+418 with wheels stopped; r26 6.7-8.1 deg at duty +500..+840 with wheels stopped — [run14.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run14.txt), [run26.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run26.txt)
- Current firmware default is setpoint 3.2, kp 150, kd 12, kv = ki = kff = 0, deadband 100 (= r23/r25 config) — [main.c line 108-112](file:///C:/Fresher_BV/Balance_Car/Src/main.c)

### Inferences
- Positive duty (forward wheel drive, backward reaction on the body) holding the car at 3.46-3.99 means gravity pulls forward there. Negative duty holding it at 3.0 means gravity pulls backward there. So the zero-torque point lies between 3.0 and 3.46. Assuming the stall torque is about symmetric in duty, it is near 3.2-3.25. This holds only if the cable exerted no force during those rest moments, which is unknown.
- The setpoint error matters little next to the static dead zone (~+-0.3 deg): the car can rest anywhere in roughly 3.0-3.5 deg.

### Gaps
- Stall torque per duty below breakaway is unknown, so the midpoint estimate is approximate.
- The complementary-filter pitch offset (accelerometer mounting) is not cross-checked against an external level reference.

## Q5. Best-supported parameter set and the single most discriminating next experiment

### Takeaway
Best supported for standstill: **kp 150, kd 12, setpoint 3.2, deadband 100, kv = ki = kff = 0 (PD only)**. This is runs 23 and 25: 2 of 2 reached a still phase, with the lowest calm-window error (0.35 deg) and duty (+-47) in the whole set. It is also the current main.c default. r17 (same plus kv .001, ki .0005, kff 0.3) had the longest calm stretch (4.5 s in log, 6.5 s by the user), but its identical repeat r21 oscillated, so it is 1 of 2. The best single next experiment is to **remove the cable confound and repeat this exact PD config 3+ times**. For example, power the board from the car's battery via a regulator, start with the ST-Link unplugged (or the cable hung slack overhead), and plug it in only after the run to read the RAM log.

### Cited Findings
- r23: calm-window mean max|err| 0.35 deg, duty half-range 47, wheel rms 336 counts/s overall, peak 5.3 deg, 0 clamp windows, position range ~390 counts — [run23.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run23.txt)
- r25: 6 calm windows, longest 3.0 s, max|err| decaying 2.9 -> 0.5 deg over 4.5 s, position steady at ~+115..+140 counts during calm; ends with a 1.5 s held/driven event (see Q2) — [run25.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run25.txt)
- r17: 10 calm windows, longest 4.5 s, calm-window duty half-range 243; r21 (same config) 0 calm windows — [run17.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run17.txt), [run21.txt](file:///C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/run21.txt)
- Logger is RAM-resident and is read over SWD after the run ends (mode 3 keeps the last ~8 s of an armed run), so reading can happen after reconnecting — [main.c line 117-124](file:///C:/Fresher_BV/Balance_Car/Src/main.c)

### Inferences
- How the repeat-without-cable experiment separates the hypotheses:
  - (1) Cable: the "held" states (wheels stopped at duty 400-800) and the slow 2-3 s cycles disappear when the cable is gone.
  - (2) Deadband/backlash limit cycle: a constant-amplitude cycle (like r22/r27) persists without the cable. The stick-dwell, creep and overshoot pattern in the 50 ms rows stays.
  - (3) kd/kp too low: swings that grow exponentially without any stuck phase persist.
  - (4) Speed-loop interaction: this is already excluded in a PD-only repeat. If PD-only is still cleanly, the speed loop can be added back alone (kv only, then ki) as a follow-up.
- Repeats are the key part: the r17/r21 pair shows that one run per config cannot rank configs. 3 repeats per config is the minimum to see a 2-vs-1 pattern.
- To get more out of each repeat at no hardware cost, dump the whole ring at 5 ms (1600 samples) instead of the 500 ms summary. That gives RMS, period and growth-rate fits. This is a script change in the scratchpad only, not a firmware change.
- How to power the board without the ST-Link (regulator on the 3S pack, slack overhead cable, etc.) is a hardware decision for the user. The data alone does not pick the option.

### Gaps
- Whether the Blue Pill can be powered from the car's battery with the current wiring was not checked (out of scope, no hardware inspection).
- No run tested kd 12 vs 13 or deadband 100 vs 130 more than once, so those directions stay open.
