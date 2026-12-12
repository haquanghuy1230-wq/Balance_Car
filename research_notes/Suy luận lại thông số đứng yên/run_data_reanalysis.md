# Re-deriving the standstill parameters from run logs 31-41 (free car, ST-Link cable no longer carrying it)

Data: the `log_analyse.py` text output per run, with 500 ms windows over the last ~8 s plus 50 ms rows over the last 1.4 s. Links below are relative to this folder: D = `../Thông số đứng yên xe cân bằng/data/`. Analysis scripts (stdlib + numpy, `python -I an.py <D>`) are in the session scratchpad `C:/Users/QUANGH~1/AppData/Local/Temp/claude/e88109b89e623f85/6201cf00-2d9b-45cf-be42-5b990589d49b/scratchpad/re/` (an.py, an2.py, an3.py, mdl.py). That folder is temporary and can be wiped.

Parameters assumed per run (from the task brief; the logged setpoint and the sp_off/speed ratio confirm sp and kv in every run): r31 sp3.2 kp150 kd12 PD; r32 sp2.4 PD; r33 sp2.4 kv.003; r34 sp1.9 kv.003; r35 kp200 kv.003; r36 kv.006; r37 kv.008; r38 kv.007; r39 kd14 kv.007; r40 kd14 kv.0053; r41 = r40 with deadband 50. kp200 from r35 on, deadband 100 unless stated, ki = kff = 0, sp_lim 5.

Sanity check on these assumptions (an2.py). In the 50 ms rows, the residual `duty - kp*(pitch - sp - sp_off) - sign*db` regresses on the pitch rate (central difference) with slope 12.8-17.8 duty/(deg/s), against kd 12-14, and with offset |≤17| duty in r32-r41. The logs therefore match the controller as described: kp, deadband and sp_off as listed, kff = 0. The slope comes out a little above kd because the coarse 50 ms difference is not the 25 Hz filtered rate. — [balance.c](<../../Src/balance.c>), [run40.txt](<../Thông số đứng yên xe cân bằng/data/run40.txt>)

## Q1. Best estimates of balance pitch, duty-vs-speed, friction, kv window and oscillation periods

### Takeaway
- **Balance pitch** is about **1.9 deg (±0.1)** in the CF frame of runs 36-41.
- **Duty to hold a steady ground speed** is **≈ 120-140 duty + 0.74 duty per count/s**. The earlier "0.9 per count/s" was the ratio duty/speed at ~500-600 counts/s, so it included the friction offset.
- **Kinetic friction** ≈ 115-140 duty. **Static breakaway on the ground** is ≥ 130-155 duty. Both are above deadband 100.
- **Usable kv at kp 200** runs from about 0.004 (kp·kv > 0.74) to about 0.0055-0.006 (at kd 12-14). That window is narrow.
- The **fast oscillation period is 0.31-0.375 s in every speed-loop run**.

### Cited Findings
**Balance pitch.** Over any stretch where the speed is bounded (it starts and ends near the same value), the average ground force is zero. So the time-mean of the true pitch must equal the balance pitch, whatever friction does. The mean of the 50 ms row pitch over the bounded, pre-fall part of each run (an3.py) gives:

| run | rows | mean pitch (deg) |
|---|---|---|
| r36 | -1400..-350 ms | 1.91 |
| r37 | -1400..-150 ms | 1.93 |
| r38 | -1400..-200 ms | 1.78 |
| r39 | -1400..-250 ms | 1.91 |
| r40 | -1400..-450 ms | 1.88 |
| r41 | -1400..-550 ms | 1.93 |

Mean of the six: 1.89, spread ±0.08. — [run36](<../Thông số đứng yên xe cân bằng/data/run36.txt>), [run37](<../Thông số đứng yên xe cân bằng/data/run37.txt>), [run38](<../Thông số đứng yên xe cân bằng/data/run38.txt>), [run39](<../Thông số đứng yên xe cân bằng/data/run39.txt>), [run40](<../Thông số đứng yên xe cân bằng/data/run40.txt>), [run41](<../Thông số đứng yên xe cân bằng/data/run41.txt>)

Other estimates of the balance pitch:
- **r40 slow backward creep**, windows -7400..-5400 ms: speed -142..-224 counts/s, one-sided duty -216..-272, 0 flips. Pitch implied by the controller equation: 2.01-2.09 deg. — [run40](<../Thông số đứng yên xe cân bằng/data/run40.txt>)
- **Cruise windows** in r36 and r39 (the halves of the slow cycle), with the implied pitch depending on direction:

  | run | forward cruises (pitch, deg) | backward cruises (pitch, deg) | midpoint (deg) |
  |---|---|---|---|
  | r36 | 0.85-1.44 at +342..+569 c/s | 2.70-3.53 at -578..-674 c/s | ≈ 2.05 |
  | r39 | 0.52 at +856 c/s | 2.97-3.72 at -581..-767 c/s | ≈ 1.9 |

  — [run36](<../Thông số đứng yên xe cân bằng/data/run36.txt>), [run39](<../Thông số đứng yên xe cân bằng/data/run39.txt>)
- **Consistency with the setpoint history.** At sp 3.2 (r31, PD) the car "ran forward immediately". At sp 2.4 (r32 PD, r33) it crept forward. Both setpoints sit 1.3 and 0.5 deg ahead of a ~1.9 balance point. — [run31](<../Thông số đứng yên xe cân bằng/data/run31.txt>), [run32](<../Thông số đứng yên xe cân bằng/data/run32.txt>), [run33](<../Thông số đứng yên xe cân bằng/data/run33.txt>)

**Duty vs speed.** 24 steady windows from 10 runs were used (0 flips, |v| ≥ 80 counts/s, no clamp, duty range ≤ 600). Fit: **duty = 123·sign(v) + 0.741·v**, residual sd 36 duty. With only the |v| ≥ 300 windows: 142·sign + 0.711·v. The mean |duty|/|v| ratio is 0.95 at |v| 400-2000 and 1.42 at |v| 80-400. — an2.py over [run31](<../Thông số đứng yên xe cân bằng/data/run31.txt>)…[run40](<../Thông số đứng yên xe cân bằng/data/run40.txt>). This matches the earlier ground rule "~1.35 counts/s per duty above ~200" (duty ≈ 200 + 0.74·v). — [run_log_analysis.md](<../Thông số đứng yên xe cân bằng/run_log_analysis.md>)

**Static friction.**
- r31, windows -5400..-3900 ms: duty +121..+131, wheels 0 for 1.5 s, max|err| 0.2. The car is held by stiction at duty ~130. — [run31](<../Thông số đứng yên xe cân bằng/data/run31.txt>)
- Earlier cable-era runs held still at +141..+151 (r23) and +102..+154 (r19). The wheels-up test showed no motion below |100|. — [run_log_analysis.md](<../Thông số đứng yên xe cân bằng/run_log_analysis.md>), [main.c](<../../Src/main.c>)

**Runaway threshold** (kp·kv + kff, with kff = 0):

| runs | kp·kv | result |
|---|---|---|
| r33, r34 | 0.45 | crept forward, then runaway |
| r35 | 0.60 | runaway, lean grows with speed |
| r40, r41 | 1.06 | held |
| r36 | 1.20 | held, slow cycle |
| r38, r39 | 1.40 | held, large fast oscillation |
| r37 | 1.60 | held, large fast oscillation |

— [run33](<../Thông số đứng yên xe cân bằng/data/run33.txt>), [run35](<../Thông số đứng yên xe cân bằng/data/run35.txt>), [run40](<../Thông số đứng yên xe cân bằng/data/run40.txt>)

**Fast oscillation, per run.** Sine fit to the 50 ms rows before the fall (an3.py); amplitude is the pitch sine amplitude; median max|err| is over the oscillating 500 ms windows (an.py):

| run | kp | kd | kv | db | kd_eff = kd − 5.69·kp·kv | period (s) | amplitude (deg) | fit R² | median max\|err\| (deg) |
|---|---|---|---|---|---|---|---|---|---|
| r33 | 150 | 12 | .003 | 100 | 9.4 | 0.330 | 0.78 | 0.60 | 0.95 |
| r34 | 150 | 12 | .003 | 100 | 9.4 | 0.345 | 0.47 | 0.46 | 1.70 |
| r36 | 200 | 12 | .006 | 100 | 5.2 | 0.335 | 1.55 | 0.71 | 2.40 |
| r37 | 200 | 12 | .008 | 100 | 2.9 | 0.370 | 2.18 | 0.84 | 3.30 |
| r38 | 200 | 12 | .007 | 100 | 4.0 | 0.375 | 2.23 | 0.80 | 3.00 |
| r39 | 200 | 14 | .007 | 100 | 6.0 | 0.340 | 1.76 | 0.88 | 2.60 |
| r40 | 200 | 14 | .0053 | 100 | 8.0 | 0.310 | 0.47 | 0.74 | 0.70 |
| r41 | 200 | 14 | .0053 | 50 | 8.0 | 0.495 | 0.32 | 0.41 | 0.70 |

r41's sine fit is poor; its autocorrelation peak is at 0.30 s, the same as r40.

- The two PD-only runs (r31, r32) show no 0.3 s oscillation. r31 sits stuck at constant duty; r32 swings with a period of ~1.2 s. — [run31](<../Thông số đứng yên xe cân bằng/data/run31.txt>), [run32](<../Thông số đứng yên xe cân bằng/data/run32.txt>)
- Slow cycle in r36: forward and backward cruises at ±520-570 counts/s with reversals about every 1.5 s (windows -7400..-1900), i.e. a ~3 s period. — [run36](<../Thông số đứng yên xe cân bằng/data/run36.txt>)

### Inferences
- **Balance pitch.** Best estimate: **1.9 deg, uncertainty ~±0.1-0.15**. Error sources: the mean covers only 3-4 cycles, sampled every 50 ms; the speed is not exactly equal at the ends of the stretch, which is worth ±0.15 deg. This rests on 6 runs (36-41), but they probably came from one or two power-ups, so they share one gyro calibration. The CF offset equals gyro bias × τ, with τ = 0.005·0.997/0.003 ≈ 1.66 s. The 30 LSB = 0.45 deg/s bias error noted in main.c is therefore worth ≈ 0.75 deg of pitch offset. The balance pitch in CF coordinates can move by that much between boots until the GYRO_SETTLE_MS fix is in and verified.
- **The 0.9 vs 0.74 split matters.** The runaway/hold condition comes from the incremental slope c ≈ 0.74 duty per count/s. The ~120-140 offset is Coulomb friction, which deadband is meant to cancel. The data bracket agrees: the threshold kp·kv lies between 0.60 (r35, runaway) and 1.06 (r40, held), and c = 0.74 falls inside. So **kv_min ≈ 0.74/kp ≈ 0.0037 at kp 200**, plus margin.
- **Friction.** Kinetic offset 113-142 duty (fit and r40 creep). Stiction ≥ 130-155. Deadband 100 under-compensates by ~15-40 duty, deadband 50 by ~65-90. The remaining dead zone at kp 200 is ~±0.1-0.3 deg of error.
- **Upper bound on kv.** At kd 12-14 the fast mode is sustained (amplitude capped by sp_lim) from kv ≈ 0.006-0.007. At 0.0053 it is small, ±0.5 deg. So the usable window at kp 200 / kd 14 is roughly **kv 0.004-0.0055**. That spans less than a factor of 1.5, which is why every 0.001 step in kv changed the behaviour a lot.
- **The direction-dependent cruise pitch can't be a physical lean.** In the r36/r39 cruises the implied pitch is ~1 deg behind balance going forward and ~1.3 deg ahead going backward. A free car leaning 1.2 deg off balance would accelerate at ~0.2 m/s² (≈ 2000 counts/s²). The windows show constant speed (±80 counts/s). So the CF pitch must be biased during cruises, in the direction that opposes the motion. Accelerometer leakage of the speed reversals through the CF predicts −Δv/(g·τ) ≈ 0.4-0.55 deg for Δv ≈ 1100-1600 counts/s. That has the right sign and explains about half. The rest is unexplained.

### Gaps
- No raw 5 ms data. The periods and means come from 50 ms rows covering only the last 1.0-1.25 s of each run (3-4 cycles).
- It is unknown whether runs 31-41 were before or after the GYRO_SETTLE_MS calibration fix (uncommitted in main.c), and whether they shared one power-up. Both decide whether "1.9 deg" carries over to the next boot.
- Stiction was not measured directly on the ground; it is only bounded by stuck phases.
- The residual ~0.7 deg of cruise-pitch bias is unexplained. Candidates: accelerometer vibration rectification, or CF effects. Not testable from these logs.

## Q2. Does the ~0.32 s jitter scale with kv, kd, deadband? Linear mode or limit cycle?

### Takeaway
- **Scales with kv: yes, strongly.** Amplitude goes 0.47 → 1.55 → 2.2 deg as kv goes 0.0053 → 0.006 → 0.007-0.008.
- **Scales with kd: weakly.** Only one pair, both points on the unstable side.
- **Scales with deadband: no.** One pair, r40 vs r41.
- **The period hardly moves (0.31-0.375 s) across all of these.**
- It appears **only when the speed loop is on**: 9 of 9 kv > 0 runs, 0 of 2 PD runs.

Best explanation: a speed-loop/pitch mode whose damping falls as kv rises. The main reason is that the encoder measures wheel rotation relative to the body, so pitch rate leaks into "speed" and cancels part of kd: kd_eff = kd − 5.69·kp·kv. At kv ≥ 0.006-0.007 this mode is linearly unstable and limited by the sp_lim saturation. At kv 0.0053 it is damped but kept alive as a small limit cycle by friction or backlash. Deadband and encoder quantization are not the driver.

### Cited Findings
- **Amplitude vs kv** at kp 200, from the Q1 table: kv .0053/kd14 → 0.47 deg, median window max|err| 0.70; .006/kd12 → 1.55 / 2.40; .007/kd12 → 2.23 / 3.00; .007/kd14 → 1.76 / 2.60; .008/kd12 → 2.18 / 3.30. In r36-r39, sp_off fills ±4.2-5.0 in the oscillating windows, i.e. it sits at sp_lim. — an.py, an3.py, [run37](<../Thông số đứng yên xe cân bằng/data/run37.txt>), [run38](<../Thông số đứng yên xe cân bằng/data/run38.txt>), [run39](<../Thông số đứng yên xe cân bằng/data/run39.txt>)
- **kd 12 → 14 at kv .007 (r38 → r39):** amplitude 2.23 → 1.76 deg, window max|err| 3.0 → 2.6, period 0.375 → 0.340 s. — [run38](<../Thông số đứng yên xe cân bằng/data/run38.txt>), [run39](<../Thông số đứng yên xe cân bằng/data/run39.txt>)
- **Deadband 100 → 50 (r40 → r41):**

  | metric (oscillating windows) | r40 (db 100) | r41 (db 50) |
  |---|---|---|
  | median max\|err\| (deg) | 0.70 | 0.70 |
  | median duty half-range | 463 | 434 |
  | median sp_off half-range (deg) | 1.75 | 1.55 |
  | median duty sign flips per 500 ms | 3 | 1 |
  | row pitch sd (deg) | 0.38 | 0.36 |
  | autocorrelation period (s) | 0.30 | 0.30 |

  In r41 the rows show stick phases: wheels 0 for 200-300 ms with duty drifting through ±130 (e.g. -1250..-1050 ms). — [run40](<../Thông số đứng yên xe cân bằng/data/run40.txt>), [run41](<../Thông số đứng yên xe cân bằng/data/run41.txt>)
- **The motor drives the oscillation.** 95 of 118 pitch steps of ≥ 0.5 deg per 50 ms (80 %) are opposite in sign to the preceding duty sample: negative duty is followed by a forward kick of the body, and the reverse. This holds across r32-r41 (an2.py). Kicks reach 1-2.9 deg in 50 ms in r36-r39 and 0.5-1.1 deg in r40/r41.
- **Size of the swing in r40.** sp_off ±1.75 deg at kv .0053 means a filtered encoder-speed swing of ±330 counts/s at ~3.2 Hz, i.e. about ±16 counts (≈ ±2.9 deg of wheel-vs-body rotation, ≈ ±1.6 mm of travel) per cycle. Pitch ±0.47 deg accounts for only ±2.7 counts of that. The speed resolution is 100 counts/s per count per 5 ms (20 counts/s after SPEED_ALPHA). — derived from [run40](<../Thông số đứng yên xe cân bằng/data/run40.txt>), [balance.c](<../../Src/balance.c>)
- **Linear model** (wip.py with the existing guessed plant parameters, extended in mdl.py with the current filters: τ_v 20 ms, τ_cf 1.67 s, 7.5 ms output delay). The model already treats encoder speed as wheel-relative-to-body. It predicts a ~0.47-0.55 s oscillatory mode with damping ratio:

  | config | ζ |
  |---|---|
  | kv .0053 / kd14 | +0.42 |
  | kv .006 / kd12 | +0.09 |
  | kv .007 / kd12 | −0.18 |
  | kv .007 / kd14 | −0.11 |
  | kv .008 / kd12 | −0.39 |

  It also predicts an unstable slow real pole for PD-only and for kv .003 (+1.7 to +4.1 1/s), i.e. runaway. — [wip.py](<../Thông số đứng yên xe cân bằng/data/wip.py>), mdl.py

### Inferences
- **kd_eff.** The encoder sits on the motor shaft and counts wheel rotation relative to the body: 2050/360 = 5.69 counts per degree. Measured speed = true rolling speed − 5.69·pitch rate. Through sp_off = −kv·speed this adds −5.69·kp·kv·rate to the duty. In effect it subtracts 6.0 (r40), 6.8 (r36), 8.0 (r38/r39) and 9.1 (r37) duty/(deg/s) from kd. Ordering by kd_eff (2.9, 4.0, 5.2, 6.0, 8.0) matches the amplitude ordering (3.3, 3.0, 2.4, 2.6, 0.7 deg window max|err|), with one swap between r36 and r39. The model agrees: removing the coupling in software lifts ζ from 0.42 to 0.72 at r40 gains, about the same as kd 20.
- **Linear part vs nonlinear part.** For kv ≥ 0.007 at kd 12-14 the mode is linearly unstable: the model gives ζ < 0, and the data show large sustained cycles saturated at sp_lim. That saturation is why the amplitude levels off near 2-3 deg and the period stretches a little with amplitude (0.31 → 0.375 s), which is a limit-cycle signature. At kv 0.0053 the model says the mode is fairly well damped, yet r40/r41 hold a steady ±0.3-0.5 deg cycle for 4-6 s. A damped linear mode does not keep a regular amplitude by itself, so something nonlinear (stiction or gearbox backlash, which the motor-shaft encoder can't see) keeps feeding it. The 80 % kick-after-duty-reversal pattern fits both.
- **Deadband is not the cause.** Halving it cut the duty sign flips (3 → 1 per window) but left amplitude and period unchanged (1 pair). The run40 note "deadband adds a ~200 duty step at every flip" is true, but that step is not what sets the amplitude.
- **Quantization is not the driver.** One count gives a 20 counts/s step in the filtered speed, i.e. ~21 duty at kp·kv 1.06. That is small next to the ±450 duty swing, and the measured ±330 counts/s swing is real motion of the motor shaft.
- **The model's absolute period is off.** It gives 0.47-0.55 s against 0.31-0.375 s measured, about 1.5× too slow, because the plant parameters are guessed. Use it only for trends (ζ vs kv, kd, filter), not for numbers.

### Gaps
- Single pairs only for kd (r38/r39) and for deadband (r40/r41). Neither has been repeated.
- With the encoder on the motor shaft, backlash and stiction can't be told apart without a wheel-side angle or raw 5 ms data.
- The model's ζ values depend on guessed plant parameters (l, stall torque, inertia). Its period mismatch shows they are not exact.

## Q3. The forward drift at the start: setpoint error or missing position integral?

### Takeaway
Mostly the **missing position term (ki = 0)**. With speed-only feedback the car has steady creep solutions at v* = imbalance / (kp·kv − c). At r40 gains, 1/(kp·kv − c) ≈ 3 counts/s per duty of imbalance, or **≈ 600 counts/s per degree of setpoint error**. A setpoint error too small to measure (0.1 deg) or the 15-90 duty friction mismatch is enough to give drifts of 60-300 counts/s. The best setpoint estimate is 1.9-2.0 deg: the current 1.9 is already within the resolution, so a setpoint tweak (≤ +0.1 deg) can't remove the drift.

### Cited Findings
- **r40's log starts with a steady backward creep.** Windows -7400..-5400 ms: speed -186, -224, -162, -142 counts/s; duty -216..-272; 0 flips; sp_off +0.5..+1.4; about -380 counts of travel. Then the speed decays (-52, then about ±50) and the car switches to the jitter with position held at -300 ±30 counts for 4.5 s. — [run40](<../Thông số đứng yên xe cân bằng/data/run40.txt>)
- **r41's log has no drift.** Position stays 0..+34 counts for 6.5 s. The forward drift the user saw happened before the 8 s window. — [run41](<../Thông số đứng yên xe cân bằng/data/run41.txt>)
- Motor need ≈ 113-142 duty + 0.74·v (Q1); kp·kv = 1.06 in r40/r41; deadband 100 / 50. — an2.py
- The logger's mode 1 records LOG_N samples from the moment of the command (the first 8 s). Mode 3 keeps the last 8 s. — [main.c](<../../Src/main.c>)
- **Model with ki.** At r40 gains, ki 0.0003-0.001 deg/count adds a slow mode with T 4.8-9.8 s and ζ 0.59-0.86, removes the zero (position) eigenvalue, and leaves the 0.5 s model mode unchanged (ζ 0.42-0.43). — mdl.py

### Inferences
- **Steady creep algebra.** At constant speed, pitch ≈ balance. Then kp·(Δ + kv·v) ± db = ±d0 + c·v, which gives v* = (±(d0 − db) − kp·Δ)/(kp·kv − c). Here Δ = balance − setpoint. At r40 the denominator is 1.06 − 0.74 = 0.32.
  - The observed -190 counts/s needs an imbalance of about −60 duty: for example d0 − db ≈ 15-25 plus Δ ≈ +0.15-0.2 deg.
  - The direct pitch estimates (2.0-2.1 in the creep, 1.88 in the later jitter) agree with that only to ~±0.2 deg, which is the resolution limit of this data.
  - The equilibrium is stable when kp·kv > c, which explains why the creep held for ~2.5 s instead of growing (in r35, with kp·kv < c, it grew).
- **Two directions of creep.** With friction under-compensated (d0 > db), there is one creep solution in each direction, |v| ≈ (d0 − db ∓ kp·Δ)/0.32.
  - db 100: the forward solution barely exists; the backward one is ~-70 to -190 counts/s. That matches r40.
  - db 50: the forward solution appears at about +130 to +230 counts/s. That is consistent with the forward drift the user reported in r41, but this rests on one unlogged run and is weak.
  - Near v = 0 there is a third attractor: stuck/jitter, where stiction absorbs the imbalance. Which one the car lands in depends on the release. That fits "drifts some distance, then settles" without any setpoint change.
- **Setpoint correction.** Best estimate +0.0 to +0.1 deg (to 1.9-2.0). The r40 creep alone would suggest +0.15-0.2 (to 2.05-2.1), but the six-run bounded-mean estimate says 1.89. Either way the change is ≤ 0.2 deg. Given the 600 counts/s per degree sensitivity, no setpoint value can hold the car still across boots and battery states. The CF offset alone (gyro bias × 1.66 s) can move by ~0.75 deg per boot.
- **ki size.** Steady offset travel = imbalance/(kp·ki). With ~50 duty of imbalance at kp 200: ki 0.0005 gives 500 counts (≈ 5 cm), ki 0.001 gives ≈ 2.5 cm. Earlier evidence against ki (run 22, kp150 kv .001 ki .0005) came from the cable-supported car with kp·kv = 0.15 < c, a regime that runs away anyway. It does not argue against ki in the current regime.
- **Raising kv** to ~0.006 after damping is fixed (kp·kv − c = 0.46) would cut the drift speed by ~30 % for a given imbalance. Lowering kv (e.g. 0.0045, denominator 0.16) would double it.

### Gaps
- The user-reported forward drift is not in any log. Use `log_start = 1` right after arming to record the first 8 s, and save the raw hex dump that log_analyse.py already reads.
- Why the r40 creep ended at ~-5400 ms is unknown. Candidates: stiction capture, CF/gyro drift, floor.
- A floor slope or the still-attached cable could add a constant force that looks like Δ. It can't be separated from the logs.

## Q4. Ranking of candidate next changes, by evidence

### Takeaway
1. **kd 14 → 18**, then 20-22 if needed. This fixes the 0.32 s jitter.
2. **Add a small ki (0.0003-0.0005 deg/count)**, and maybe reset the travel to 0 at arming. This fixes the drift.
3. **Deadband back to 100** (or ~110-120). 50 is worse for drift and no better for jitter.
4. **Keep the setpoint at 1.9** (at most 2.0).
5. **Keep kv 0.0053** for now. After kd is raised, kv can move up toward 0.006 to shrink the drift. Don't lower it.
6. **Speed filter: don't make it slower.**
7. **Speed-loop sample rate / quantization: low priority.**

An option that is cleaner than raising kd: feed the speed loop with **v_meas + 5.69·rate_f** (true rolling speed). That makes kv and kd independent and acts like kd ≈ 20 at the current kv. It needs a one-line firmware change.

### Cited Findings
- **kd and the coupling** (model, ζ of the speed-loop mode at r40 gains): kd 14 → 0.42, kd 18 → 0.62, kd 22 → 0.82, pitch-rate-compensated speed → 0.72, kd18 + compensation → 0.93. The fast D-filter mode moves 0.70 → 0.59 at kd 22. — mdl.py
- Data on kd: one pair, r38 → r39 (kd 12 → 14 at kv .007), amplitude −21 %. kd_eff ordering vs amplitude across r36-r40 is in Q2. — [run38](<../Thông số đứng yên xe cân bằng/data/run38.txt>), [run39](<../Thông số đứng yên xe cân bằng/data/run39.txt>)
- **ki** (model): ki .0003 adds a T 9.8 s mode with ζ 0.86; ki .001 → T 4.8 s, ζ 0.59. Neither touches the jitter mode. — mdl.py
- **Deadband**: r40 vs r41, no change in amplitude or period (Q2). Kinetic friction 113-142 (Q1). — [run40](<../Thông số đứng yên xe cân bằng/data/run40.txt>), [run41](<../Thông số đứng yên xe cân bằng/data/run41.txt>)
- **Speed filter** (model): τ_v 50 ms leaves ζ about the same (0.41) but moves the mode to ~1.0 s. τ_v 100 ms → ζ 0.11 at ~1.9 s. The firmware comment on SPEED_ALPHA records that a ~100 ms speed lag was bad in earlier runs. — mdl.py, [balance.c](<../../Src/balance.c>)
- **kv down to 0.0045** (model): fast-mode ζ rises to 0.66 and a 10.7 s mode appears. kp·kv − c falls from 0.32 to 0.16, which doubles the drift speed per duty of imbalance (Q3). — mdl.py

### Inferences
Each item: what it addresses, then the evidence behind it.

1. **kd 18 (then 20-22)** addresses the jitter.
   - Evidence: the analytic kd_eff argument; the multi-run kd_eff vs amplitude ordering (r36-r40, with one inversion); the model trend; one direct pair (r38/r39) in the right direction.
   - Risk: more high-frequency chatter. The model shows only a small loss of damping on the 16 Hz mode at kd 22. Step to 18 first, and repeat each setting at least twice: single-run conclusions have flipped before in this project.
2. **ki 0.0003-0.0005** addresses the drift.
   - Evidence: the creep algebra plus r40's logged steady creep, and the model.
   - No free-car test yet. Watch for a slow 5-10 s back-and-forth; if it shows, halve ki. Optionally reset the travel at arming (it already resets via reset_speed_loop).
3. **Deadband 100-120**: one pair says 50 gives no jitter benefit. The friction fit says 50 under-compensates by ~70-90 duty and so enlarges the creep solutions. Don't go above ~140 (the kinetic offset); relay-like switching was suspected in r27 with deadband 130 (single run, cable era).
4. **Setpoint 1.9-2.0**: 6-run estimate 1.89 ±0.1. A change below 0.1 deg is below what the logs resolve. Re-check after each re-boot or gyro calibration change.
5. **kv**: keep 0.0053 until kd is raised. After that, 0.006 lowers drift sensitivity. Lowering kv trades jitter for drift and moves toward the runaway bound (0.0037).
6. **Speed filter**: do not slow it. The model and the history agree that it costs slow-mode damping.
7. **Speed-loop rate / 20 ms differencing**: it would improve the speed resolution from 100 to 25 counts/s per count. Quantization is not what drives the jitter (the ±330 counts/s swing is real), so this is low priority and adds lag like the filter does.

### Gaps
- None of the ranked changes has been run yet on the free car (no cable support). The ranking rests on the model, on the analytic coupling, and on single pairs for kd and deadband.
- Single-run conclusions in this file:
  - deadband has no effect on the jitter (r40/r41);
  - kd 12 → 14 helps a little (r38/r39);
  - the forward drift in r41 is linked to deadband 50 (unlogged, inferred).
- Multi-run conclusions:
  - balance ≈ 1.9 (6 runs);
  - motor slope 0.74 and offset ~120-140 (24 windows, 10 runs);
  - the 0.3 s mode appears only with kv > 0 (9 vs 2 runs);
  - amplitude rises with kv / falls with kd_eff (r36-r40, 5 runs, one inversion);
  - runaway below kp·kv ≈ 0.6 (r33-r35).
