# Model-based re-derivation of the standstill gains (kp, kd, kv, ki, kff, sp_lim, filters)

Scope: a two-wheel balance car (STM32F103, Src/balance.c) at standstill, kp 200 operating point. I used and checked the existing linear model (`wip.py`) and added three things: a discrete 200 Hz version, a parameter refit, and a nonlinear time-domain simulation.

**Scripts** (all in this folder; run with `python <script>`, numpy 1.26 / scipy 1.11). The saved outputs are `out_*.txt`.
- <wipd.py> — the discrete-time 200 Hz closed loop.
  - Plant: wip.plant4 with ZOH, plus first-order MPU DLPF stages (gyro 42 Hz, accel 44 Hz; the firmware sets CONFIG = 0x03).
  - Controller: mirrors balance.c line by line (rate_f, CF 0.997, speed alpha 0.2, travel, sp_off, kff).
  - Self-check against the continuous `wip.closed` at kp200 kd14 kv.0053: continuous gives T 0.55 s, ζ 0.49. The discrete model without DLPF gives T 0.57 s, ζ 0.47, and with DLPF T 0.55 s, ζ 0.47.
- <refit.py>, <sens_opt.py>, <lin_table.py>, <robust_opt.py> — the refit grid, parameter sensitivity, linear gain tables and the robust scan.
- <nlsim.py> — nonlinear simulation, vectorised over cases.
  - Plant parts: body + wheel, plus the reflected rotor inertia Jr coupled through a gear with backlash (dead zone + stiff spring); Karnopp stick/slip Coulomb friction on the rotor side; coast (no back-EMF braking) at duty 0, as the DRV8871 does.
  - Sensors and controller: integer encoder counts per wheel, gyro LSB and noise, accel angle polluted by wheel acceleration, and the exact firmware controller (deadband, clamp, int truncation, sp_lim, anti-windup).
  - Self-check: with nonlinearities off it reproduces the linear verdicts (kv.0053 decays, kv.003 runs away, kv.0075 oscillates).
  - Bug fixed during the work: an early version read the ki, quant, noise and speed_div flags from case 0 only. Every number below comes from the re-run after the fix (`out_*.txt`).
- <exp1.py> … <exp6.py>, <final_check.py> — the experiments quoted below.

**Unit identity used throughout.** In balance.c, `u = kp·(e0 + kv·speed + ki·travel) + kd·rate_f + kff·speed`, so the speed path carries the gain **Kv_tot = kp·kv + kff** [duty per count/s]. kff and kp·kv are the *same* signal. The only difference is that kp·kv·speed passes through the sp_lim clamp and kff·speed does not. The linear check confirms it: at Kv_tot = 1.06, kff 0 / 0.4 / 0.8 all give max Re s = −0.330 ([out_lin_table.txt](out_lin_table.txt)).

---

## Q1. Refit / check of the model parameters (l, ts, w0, Jr) against the measured runs

### Takeaway
The lower kv limit is a pure back-EMF condition, **kp·kv + kff > b_d**, where b_d = 3600/(w0·326.3) ≈ 0.80 duty per count/s (≈ 0.9 with a sagging battery or friction slope). It does not depend on l, ts or Jr, and it matches the measured runaway at kv 0.003 and stability at 0.006.

The upper limit (kp·kv ≈ 1.25–1.40 at kd 12–14) is matched by almost every parameter set. The oscillation period is not matched: the linear model gives 0.40–0.49 s against the measured 0.36–0.40 s, and only by pushing Jr → 0, l ≈ 0.06–0.09 m and ts ≈ 0.45–0.6 N·m does it get down to 0.40–0.43 s.

Best linear set: **l 0.085, ts 0.5, w0 13.8, Jr 1e-4**. Best nonlinear set ("plant N"): **the same plus Jr 6e-4 per motor, gear backlash 3° at the wheel, and Coulomb friction 140 static / 110 kinetic duty**.

### Cited Findings
- **Back-EMF slope from the logs.**
  - Wheels-up: 20 % duty gives ~800 counts/s and 100 % gives ~4500 counts/s. That is 0.78 duty per count/s with a ~96-duty intercept, and w0 ≈ 4500/326.3 = 13.8 rad/s — [project hardware notes](<../Thông số đứng yên xe cân bằng/run_log_analysis.md>) (line 99: "~4500 counts/s wheels-up full-duty speed").
  - On the ground: 2160 duty gives ~2450 counts/s, i.e. 0.88 duty per count/s on average ([run33.txt](<../Thông số đứng yên xe cân bằng/data/run33.txt>): +2484/+2449 counts/s at the 2160 clamp).
  - The model's b_d is 3600/(13.8·326.3) = 0.80. With w0 12.5 it is 0.88.
- **Lower kv threshold.** In the discrete model, kv_lo = 0.0040 (w0 13.8) or 0.0045 (w0 12.5) for every l, ts, Jr and Jb in the grid. It is exactly b_d/kp. kp·kv_lo stays at 0.80–0.81 for kp 200, 250 and 300 — [out_refit.txt](out_refit.txt), [out_lin_table.txt](out_lin_table.txt).
  - Measured: runaway at kv 0.003 (kp·kv 0.6) and stable at 0.006 (1.2). That fits any b_d between 0.6 and 1.2.
- **Upper kv threshold and period.** The 240-point grid covers l 0.06–0.14, ts 0.25–0.6, w0 12.5/13.8 and Jr 0–1.5e-3. Over it, kv_hi at kd 12 is 0.00625–0.0070 and the period at onset is 0.40–0.49 s. Best-scoring sets ([out_refit.txt](out_refit.txt)):

  | l | ts | Jr | kv_hi | T at onset |
  |---|---|---|---|---|
  | 0.09 | 0.60 | 0 | 0.00675 | 0.42 s |
  | 0.09 | 0.45 | 0 | 0.00675 | 0.43 s |
  | 0.075 | 0.35 | 0 | 0.00675 | 0.44 s |

  Nominal `params()` gives kv_hi 0.0065 and T 0.45 s.
- **Sensitivity at kd 12** (±30 % per parameter; base l .085, ts .5, Jr 1e-4) — [out_sens.txt](out_sens.txt):
  - l ×0.7 / ×1.3 moves the onset period to 0.42 / 0.48 s.
  - ts ×0.7 / ×1.3: 0.48 / 0.43 s.
  - Jr ×5 (5e-4): 0.52 s.
  - w0 ×0.7: kv window 0.0058–0.0083 and 0.52 s. w0 ×1.3: kv window 0.0033–0.0058 and 0.41 s.
  - **The speed filter dominates the period** while leaving the kv window almost unchanged: alpha 0.1 gives T 0.69 s, alpha 0.2 gives 0.44 s, alpha 0.5 gives 0.27 s.
  - Jb, M, the DLPF, the accel contamination height and the CF 0.99 vs 0.997 choice each change T by ≤ 0.03 s.
- **Plant N (nonlinear) vs the measured kv runs** at kp200 kd12 — [out_exp4.txt](out_exp4.txt):

  | kv | Simulated | Measured | Match |
  |---|---|---|---|
  | 0.003 | falls forward | runaway | ✓ |
  | 0.006 | bounded cycle, 2.0° p-p, T 0.39 s | "slow drift + some oscillation" | ✓ |
  | 0.007 | 4.5° p-p, T 0.47 s, sp_off pinned at ±5° | oscillation T 0.36–0.40 s | ✗ (period ~25 % long) |
  | 0.008 | 5.2° p-p, T 0.54 s, sp_off pinned at ±5° | oscillation T 0.36–0.40 s | ✗ |

- Describing-function theory: a limit cycle sits where the linear Nyquist curve meets −1/N(A), and the predicted amplitude and frequency "can be far from the true values" — [Lund FRTN05 Lecture 6](http://archive.control.lth.se/media/Education/EngineeringProgram/FRTN05/2015/lec06_2015.pdf). So a period error of 10–25 % in the nonlinear regime is within what the method normally delivers.

### Inferences
- The three measured facts (the runaway threshold, the 0.9 duty/(count/s) slope and the 2450 counts/s top speed) all pin **b_d**, i.e. w0, not l, ts or Jr. They are mutually consistent: b_d = 0.78–0.9 gives kv_lo = 0.0039–0.0045 at kp 200.
- The ~10–20 % shorter measured period cannot be fixed with physically plausible l, ts and Jr alone. Likely causes:
  - (a) The measured oscillations are already nonlinear (friction and backlash shorten the cycle).
  - (b) Rotor inertia is below my estimate.
  - (c) An unmodelled stiffness, such as tyre or floor.
  - Treat the model's fast-mode periods as ±20 %, and its kv window as ±0.0005.
- A physically reasonable rotor inertia (my estimate, unsourced: 370-size rotor ~2–5e-7 kg·m² × gear ratio² ≈ 2200 → 4–11e-4 kg·m² per motor) worsens the linear period fit (0.47–0.52 s). It is, however, what the nonlinear jitter needs (Q3). Plant N uses 6e-4.

### Gaps
- No wheels-up step response was logged, so Jr (the mechanical time constant) is not identified. A wheels-up duty step of 0→720 logged at 5 ms would give τ_m = Jr/b directly (model: 20–50 ms).
- Exact gains for runs 31–39 (kd per run, sp_lim) were taken from the task summary; I did not re-derive them.
- Stall torque and gear ratio of the GA25-370 130 rpm motor are still unsourced (as in the earlier notes).

---

## Q2. Optimal standstill gain set and robustness region

### Takeaway
**Kv_tot = kp·kv + kff is the invariant.**
- At kp 200 the stable window is about **0.80 to 1.36 (kd 14), 1.48 (kd 18), 1.60 (kd 22)**.
- The fastest slow-pole decay is always near Kv_tot ≈ 1.06 (kv 0.0053), as found before.
- The binding robustness edge is the *lower* one. A 15 % drop in actuator gain (battery 12.6 → 11 V) or b_d = 0.9 makes Kv_tot 1.06 marginal. So aim Kv_tot ≈ **1.15**, and raise kd to **18** to keep upper margin.

Recommended set:
- **kp 200, kd 18, kff 0.8, kv 0.0018 (Kv_tot 1.16), ki 0.0005, sp_lim 5, speed alpha 0.2 (optionally 0.1), rate alpha 0.44, CF 0.997, deadband 100.**
- Put the back-EMF part in **kff, not kv**. It is linearly identical, but it stops the sp_lim clamp from killing push recovery.

### Cited Findings
- **Stable Kv_tot window at kp 200** (linear, discrete, ki 0; [out_lin_table.txt](out_lin_table.txt)). The upper edge rises with kd:

  | kd | 10 | 12 | 14 | 18 | 22 | 26 |
  |---|---|---|---|---|---|---|
  | Upper edge, refit model | 1.24 | 1.30 | 1.36 | 1.48 | 1.60 | 1.72 |
  | Upper edge, plant N linear | 1.18 | 1.22 | 1.28 | 1.40 | 1.52 | 1.62 |

  The lower edge is 0.80 throughout.
- **Damping of the balance mode at kv 0.0053** (refit; plant N in brackets):

  | kd | ζ | T |
  |---|---|---|
  | 14 | 0.47 (0.36) | 0.54 s |
  | 18 | 0.67 (0.56) | 0.68 s |
  | 22 | 0.86 (0.79) | 1.05 s |

  The slowest pole is at −1.1 to −1.24 s⁻¹ for every kd. The kv that maximises decay is 0.0053–0.0054 for every kd at kp 200; it is 0.0046 at kp 250 and 0.0041 at kp 300, i.e. Kv_tot ≈ 1.15–1.23.
- **Actuator-gain margin** (multiplier on the duty→torque gain):

  | Gains | Refit model | Plant N |
  |---|---|---|
  | kp200 kd14 kv.0053 ki0 | 0.76–1.91 | 0.77–1.61 |
  | kp200 kd18 kv.0053 ki.0005 | 0.81–>3 | 0.82–2.63 |

  The lower bound always equals b_d/Kv_tot — [out_lin_table.txt](out_lin_table.txt).
- **Robust scan** over 108 models (l 0.065/0.085/0.11, ts 0.3/0.5/0.65, w0 12.5/13.8, Jr 0/4e-4/1e-3, Jb ×0.7/×1.4), each with actuator gain 0.85/1/1.15 — [robust_opt.py](robust_opt.py):
  - Every unstable member at kd 18, Kv 1.06 is a w0 12.5 / gain 0.85 case, i.e. the lower Kv edge.
  - Most robust sets with ki 0:

    | kp | kd | Kv_tot | Worst-case max Re |
    |---|---|---|---|
    | 250 | 30 | 1.30 | −0.72 s⁻¹ |
    | 200 | 30 | 1.20 | −0.64 s⁻¹ |
    | 200 | 26 | 1.15 | −0.43 s⁻¹ |

  - With ki 0.0005, the best worst case is ≈ −0.23 (kp 250, kd 22–30, Kv 1.2–1.25).
  - By contrast, kp200 kd14 Kv1.05 gives a worst case of +0.36 (95 % of the box stable).
- **Effect of ki** at kp200 kd18 kv.0053:

  | ki | 0 | 0.00025 | 0.0005 | 0.001 | 0.002 | 0.003 |
  |---|---|---|---|---|---|---|
  | Slowest pole (s⁻¹) | −1.19 | −0.19 | −0.33 | −0.46 | −0.53 | −0.56 |
  | Box fraction stable | 0.96 | 0.75 | 0.75 | 0.73 | 0.52 | 0.50 |

  Balance-mode ζ stays 0.67–0.73 throughout — [out_lin_table.txt](out_lin_table.txt).
- **Speed filter** at kp200 kd18 kv.0053 ki.0005. The kv window is ≈ 0.0044–0.0074 for alpha 0.1–0.5 and shrinks to 0.0047–0.0060 at alpha 0.05.

  | alpha | Balance-mode ζ | T | Box fraction stable |
  |---|---|---|---|
  | 0.05 | ~1 (non-oscillatory) | — | 0.34 |
  | 0.1 | 0.63 | 1.19 s | 0.72 |
  | 0.2 | 0.68 | 0.69 s | 0.75 |
  | 0.3 | 0.77 | 0.58 s | 0.75 |
  | 0.5 | 0.94 | 0.33 s | 0.75 |

- **Final check of the proposed sets** ([out_final.txt](out_final.txt), refit model):

  | Set | Gains | Slowest pole | ζ | T | Kv_tot window | Box fraction stable |
  |---|---|---|---|---|---|---|
  | T0 | kd14 kv.0053 | −1.14 | 0.47 | 0.54 s | 0.80–1.36 | 0.95 |
  | T1 | kd18 kv.0018 kff.8 ki.0005 | −0.26 | 0.52 | 0.61 s | 0.88–1.48 | **0.98** |
  | T2 | T1 + speed alpha 0.1 | — | 0.41 | 1.03 s | — | 0.92 |
  | T3 | kd18 kv.0055 ki.0005, no kff | — | — | — | — | 0.75 |

  T3 has Kv_tot 1.10. The 0.98 vs 0.75 difference comes from Kv_tot 1.16 vs 1.10, i.e. the lower-edge margin.
- **sp_lim saturation and push recovery** (nonlinear plant N, initial tilt) — [out_final.txt](out_final.txt), [out_exp5.txt](out_exp5.txt):
  - All-in-kv sets fall:
    - T0 (kd14 kv.0053) survives 8° and falls at 12°.
    - kd18 kv.0055 ki.0005 (T3) and kd18–22 kv.0056–.0058 already fall at 8°.
    - In every fall, sp_off is pinned at ±5°.
  - The split sets kff 0.8 + kv 0.0018 (T1, C4) survive both 8° and 12°. All sets fall at 15°.
  - Mechanism: sp_off = −kv·speed saturates at |speed| > sp_lim/kv ≈ 940 counts/s. Above that, the incremental speed gain drops to kff (= 0) < b_d, so the slow mode turns unstable exactly when the car is moving fast.
  - Run 40 ends this way: sp_off sits at +5.0 from t = −250 ms, with wheels at −1200 to −2400 counts/s, until the trip ([run40.txt](<../Thông số đứng yên xe cân bằng/data/run40.txt>)).
- **Drift equilibrium from friction (verified in the simulation).**
  - With static friction, deadband < kinetic friction, or a setpoint error Δθ, there is a constant-speed solution at v* ≈ (kp·Δθ + (f_c − db)·sgn v)/(Kv_tot − b_d):
    - fc 110, db 100: 10/0.26 ≈ 38 counts/s (simulated +37 to +40).
    - db 50: 60/0.26 ≈ 230 (simulated +232).
    - Δθ +0.3°: (60+10)/0.26 ≈ 270 (simulated −274) — [out_exp1.txt](out_exp1.txt).
  - Run 40's first 3 s show exactly this: steady −150 to −230 counts/s, duty −170 to −340, 0 duty sign flips, sp_off +0.5 to +1.4 ([run40.txt](<../Thông số đứng yên xe cân bằng/data/run40.txt>)).
  - With ki 0.0005 the drift stops after ≈ Δθ/ki counts. For Δθ 0.2° that is 400 counts ≈ 4 cm (simulated −406 to −414 counts, then drift ≈ 0). Without ki the drift continues at −205 counts/s — [out_final.txt](out_final.txt).
- **Prior analyses** that mixed kv ≈ 0.001 (kp·kv 0.15) with kff 0.2–0.5 gave Kv_tot 0.35–0.65, which is below b_d. They produced "slow 1-2 s back-and-forth swings" ([main.c comment, runs 18–22](../../Src/main.c)), consistent with the lower-edge instability rather than with the speed-filter lag the comment blames.

### Inferences
- **Recommended standstill set and robustness region:**
  - kp 200 (window kp 180–250 if Kv_tot is scaled to stay 1.1–1.2).
  - kd 18 (16–22).
  - Kv_tot 1.15 (1.05–1.30), made of kff 0.8 + kv 0.0018.
  - ki 0.0005 (0.0003–0.001).
  - sp_lim 5 (with the split it rarely binds: kv·speed reaches 5° only at 2800 counts/s).
  - speed alpha 0.2, rate alpha 0.44, CF 0.997, deadband 100 (90–110).
  - Model-expected kv range at kd 18 if kff stays 0.8: 0.0004–0.0034, i.e. Kv_tot 0.88–1.48.
- **kp 250–300** buys slightly more worst-case decay, but it does not help the jitter (Q3) and it raises the duty used by any limit cycle. Stay at 200 until the jitter is understood.
- **kd above ~22** is favoured by the linear robust optimum (kd 26–30), but the backlash simulation shows kd 22 shortens the cycle to 0.12–0.16 s and raises the duty swing to ±550–600. That is the classic "backlash chatter caps kd" limit. 18 is the compromise.
- **ki is a cost, not a free gain.** It slows the slowest pole from −1.2 to −0.3 s⁻¹ and shrinks the robust region, but it is the only term that removes the friction/setpoint drift. Keep it small, and **trim the setpoint instead**: with ki on, the steady sp_off after settling ≈ the setpoint error, so add it to setpoint_deg.
- **Duty budget at sp_lim 5**: kp·sp_lim = 1000 of the 2160 budget. With the kff split, sp_off normally stays within ±0.4° (simulated), so ~2000 duty stays available for pitch.

### Gaps
- The robust box is my judgement of plausible error (±25 % l, ±30 % ts, w0 12.5–13.8, Jr 0–1e-3, Jb ×0.7–1.4, gain ±15 %). It is not a statistically derived uncertainty.
- The kff/kv split was verified only in simulation. A real kff path is unclamped, so at ~2700 counts/s it alone would ask for 2160 duty. This is not expected at standstill, but it is untested.

---

## Q3. Is the ~0.32 s jitter (±0.5° pitch, ±450 duty) a linear mode?

### Takeaway
**No.** At kp200 kd14 kv0.0053 the only oscillatory balance mode is T 0.54 s, ζ 0.47 (refit) or T 0.61 s, ζ 0.36 (plant N linear). It decays with a time constant under 0.3 s, so it cannot sustain a constant ±0.5° cycle at 0.32 s.

Run 40 itself discriminates: the jitter is **absent during the 3 s constant-speed drift** and present only at zero mean speed. That points to a nonlinearity at zero velocity or zero torque.

The simulation reproduces run 40's jitter with **gear backlash ≈ 3° (wheel side) + rotor inertia 6e-4 + Coulomb 140/110 duty + deadband 100**: 1.17° p-p, duty −442 to +450, T 0.30 s, 3.0 flips/0.5 s.
- Deadband over-compensation alone gives the right period (0.33–0.38 s) but only ±150–300 duty.
- Encoder quantization alone gives 0.05° p-p.
- Coulomb friction alone (db ≤ f_c) gives a drift, not a cycle.

No single change removes the backlash cycle. The changes that shrink it are a slower speed filter (alpha 0.1: −25 to −35 %) and kd 18 (−15 %, but faster chatter).

### Cited Findings
- **Run 40 measured jitter** ([run40.txt](<../Thông số đứng yên xe cân bằng/data/run40.txt>), last 4.9 s, 500 ms windows):
  - max |err| 0.6–0.8°, duty −410…−439 to +454…+620, 2–4 sign flips per 0.5 s, sp_off −1.7…−2.3 to +1.5…+1.6.
  - The 50 ms rows show a saw-tooth: ~150 ms plateau at err +0.3 with wheels nearly stopped (dL 0 to +1), then a +2…+3 count/5 ms burst, then a 1° pitch drop within 50 ms. Duty peaks at −1250, −900 and −650 ms (period ≈ 0.25–0.35 s).
  - During the earlier drift (−7400 to −4900 ms): max |err| 0.2–0.4°, duty band only 80–140 wide, **0 flips**.
- **Linear modes** at the run-40 gains: T 0.54 s, ζ 0.47 (refit) and T 0.61 s, ζ 0.36 (plant N linear). There is no complex mode near 0.3 s with ζ < 0.3 — [out_lin_table.txt](out_lin_table.txt).
- **Simulation results at kp200 kd14 kv.0053 db100** ([out_exp1.txt](out_exp1.txt), [out_exp3.txt](out_exp3.txt)):

  | Plant variant | Pitch p-p | Duty | T | Flips/0.5 s | Notes |
  |---|---|---|---|---|---|
  | Linear (no friction, backlash, quantization or noise) | 0.01° | — | — | — | decays |
  | Encoder quantization + gyro/accel noise, db 0 | 0.05° | ±25 | — | — | |
  | Quantization + noise, db 100, no friction (pure over-compensation) | 1.63° | ±300 | 0.38 s | — | |
  | Coulomb 140/110, db 100 | no cycle | — | — | — | drift +37 counts/s |
  | Coulomb 100/80 (over-compensation 20) | 0.22° | ±135 | 0.35 s | — | |
  | db 140 vs f_c 110 | 0.40° | ±195 | 0.33 s | — | |
  | Backlash 1° / 2° / 4° (fc 110, Jr 3e-4) | 0.36 / 0.58 / 1.21° | to ±550 | 0.21–0.23 s | — | period too short |
  | **Backlash 3°, Jr 6e-4 (plant N)** | **1.17°** | **−442…+450** | **0.30 s** | **3.0** | sp_off ±1.1 |
  | Backlash 3°, Jr 1e-3 | 1.36° | — | 0.37 s | — | |
  | Backlash 3°, Jr 6e-4, soft gear/tyre K = 20 | 1.01° | — | 0.27 s | — | |
  | Backlash 5° | 1.98° | ±705 | — | — | |

- **Drift discriminator** (setpoint error 0.2°; [out_exp6.txt](out_exp6.txt)):
  - Pure stick-slip (static 220 / kinetic 100, no backlash) gives a smooth drift of −154 counts/s with duty −251 to −193 and 0 flips. This matches run 40's drift phase, but at zero setpoint error it gives a 0.7 s one-sided cycle, not 0.3 s.
  - The backlash variants keep jittering during the drift (duty still crosses zero). So no single simulated plant reproduces *both* the quiet drift and the 0.3 s jitter.
- **Remedies on plant N** at kp200 kd14 kv.0053 ([out_exp4.txt](out_exp4.txt), [out_final.txt](out_final.txt), [out_exp2_H2.txt](out_exp2_H2.txt)). Baseline: 1.13° p-p, ±450 duty, T 0.31 s.

  | Change | Pitch p-p | Duty | T | Notes |
  |---|---|---|---|---|
  | kd 10 | 1.65° | — | 0.38 s | worse |
  | kd 18 | 0.90° | ±470 | 0.21 s | |
  | kd 22 | 0.86° | −558…+522 | 0.16 s | |
  | kv 0.0045 | 0.92° | — | — | drifts (travel +681) |
  | kv 0.006 | 1.69° | — | — | |
  | Speed alpha 0.1 | 1.08° | ±365 | 0.50 s | |
  | Speed alpha 0.05 | 0.83° | ±230 | 1.0 s | 1 s rocking |
  | db 80 | 0.95° | — | — | |
  | db 120 | 1.41° | — | — | |
  | ki 0.0005 | 1.14° | — | — | jitter unchanged |
  | 12 Hz D filter | 1.32° | — | — | |
  | kp250 kd18 kv.0042 | 0.93° | ±510 | 0.20 s | |
  | kp150 kd11 kv.0071 | 1.45° | — | 0.42 s | |
  | **T1** (kd18, kff.8 + kv.0018, ki.0005) | 0.99° | ±485 | 0.22 s | sp_off only ±0.4 |
  | **T2** (T1 + speed alpha 0.1) | **0.78°** | **±354** | 0.29 s | |

- **Slower speed-loop update** (counts accumulated over 20/40 ms, H2 backlash plant; [out_exp2_H2.txt](out_exp2_H2.txt)):
  - 20 ms, alpha 0.5: 0.95° p-p, ±375 duty, T 0.35 s.
  - 40 ms, alpha 0.7: 1.09° p-p, ±383 duty, T 0.54 s.
  - Baseline on that plant: 0.92° p-p, ±457 duty.
  - Verdict: it does not reduce the cycle; it only trades duty amplitude for period.
- **Theory.** Backlash produces an amplitude-dependent phase lag of 0° to −90°, and "higher b leads naturally to greater phase shifting, which may cause a stability problem" — [Úředníček, WSEAS Trans. Control 2018](https://www.wseas.org/multimedia/journals/control/2018/b005103-792.pdf). A backlash limit cycle exists where G(iω) intersects −1/N(A), and is stable if N(A) falls with amplitude — [TU/e DCT 2006.075](https://pure.tue.nl/ws/files/4295876/633392.pdf). A dead-zone relay has N(A) = 4D/(πA)·√(1−D²/A²) — [Lund FRTN05 L6](http://archive.control.lth.se/media/Education/EngineeringProgram/FRTN05/2015/lec06_2015.pdf).
- **WIP practice** (as cited in the earlier project notes): "slight oscillations [that] can be attributed to the gearbox backlash which is not included in the simulation model" (EduBal, [arXiv 2005.09304](https://arxiv.org/pdf/2005.09304)); backlash chattering "limits the maximum achievable stable gain" ([Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)).

### Inferences
- **Mechanism, as I read it:**
  - Around zero speed, the motor shaft (which carries the encoder) rattles across the gear gap.
  - The speed path is positive feedback with gain Kv_tot = 1.06 > b_d = 0.8, so the encoder "sees" the motor-side motion and amplifies it into ±1–2° of sp_off. That is ±200–400 duty, the largest single term in run 40's duty.
  - The pitch and D terms then reverse it.
  - That is why a slower speed filter, and the kff split (which shrinks the sp_off swing from ±1.1 to ±0.4 in the sim, though duty is unchanged), are the levers. kd mostly converts the cycle into faster chatter.
- **Backlash is the best single explanation** for the duty amplitude (±450). Over-compensation explains the period. Real friction (stick-slip, static > kinetic) explains the quiet drift. The real car probably has all three, so the predicted percentages are indicative (±30 %).
- **The jitter is small** (±0.5°, ~1 mm of travel per half-cycle: ±13–17 counts at 0.1 mm/count). It is consistent with rigid rolling of the wheel under a 0.5° pitch swing at 3 Hz (a ≈ θ·(g + l_eff·ω²) ≈ 0.5 m/s² → ±1.3 mm). The only full cure is mechanical (less backlash, or a lower-backlash gearbox). The controller can at best reduce it by ~30 %.

### Gaps
- Backlash, static/kinetic friction and Jr were not measured. A wheels-up slow back-and-forth test logging duty vs counts would measure backlash: rotate one wheel by hand with the motor shorted, or log the counts at which wheel motion starts after a duty reversal.
- The 50 ms log rows resolve a 0.3 s period with only ~6 points, so the measured period is ±0.05 s.
- No describing-function calculation with the actual G(iω) was done. The simulation replaces it.

---

## Q4. Concrete next test runs (ordered) with predicted outcomes

### Takeaway
Three runs, each changing one idea. All use kp 200, sp_lim 5, deadband 100, CF 0.997 and rate alpha 0.44, with the setpoint trimmed by the mean sp_off from the previous calm run.
1. **Split + kd 18 + small ki**: kd 18, kff 0.8, kv 0.0018, ki 0.0005, speed alpha 0.2.
2. **Same + speed alpha 0.1.** Needs a SPEED_ALPHA firmware change (0.2 → 0.1), which is the user's decision.
3. **Push test** of run 1's set (8–12° nudge) vs run 40's set, to confirm the sp_lim saturation finding.

If run 1 already oscillates at 0.4–0.45 s with growing amplitude, Kv_tot is too high for the real b_d. Step kv down to 0.0013 (Kv_tot 1.06). If it drifts and runs away, raise kv to 0.0023 (Kv_tot 1.26).

### Cited Findings (model predictions, [out_final.txt](out_final.txt))
- **Run 1 (T1)**, plant N:
  - 0.99° p-p pitch (≈ ±0.5°, similar to or ~15 % below run 40's 1.17° in the same model), duty ±485, cycle ~0.22 s (faster, more flips: 4 per 0.5 s), sp_off within ±0.4°.
  - With a 0.2° setpoint error it travels ≈ 400 counts (4 cm) and then stops, vs a continuous −205 counts/s drift for the run-40 set.
  - Linear: balance mode ζ 0.52, T 0.61 s; Kv_tot window 0.88–1.48 (kv 0.0004–0.0034); 98 % of the robustness box stable (run-40 set: 95 %).
- **Run 2 (T2)**, plant N: 0.78° p-p (−33 % vs run 40 in the model), duty ±354, T 0.29 s; same drift stop (≈ −413 counts). Linear: ζ 0.41, T 1.03 s, 92 % of the box stable. A slower ~1 s sway is possible if the real damping is lower.
- **Run 3** (initial tilt 8° / 12°): T1 recovers from both (travel +20 / −4 counts in the sim); the run-40 set recovers from 8° but falls at 12° with sp_off pinned at +5°. Both fall at 15°.

### Inferences
- **What to log in each run:** the standard 8 s logger (log_mode 3), plus the 50 ms rows. Compare max |err| per 500 ms, duty range, flips, sp_off range and travel against the predictions above.
- **Success criteria for run 1:** no drift beyond ~5 cm after arming, with sp_off settling to a constant (= the setpoint error, then trim it). Jitter ≤ run 40.
- **If run 1's jitter is clearly worse than run 40** (more chatter at ~0.2 s, ±600 duty), that confirms backlash dominance and the kd chatter limit. Then return to kd 14–16 with the split kept.
- **If run 2 shows a slow 1 s rocking**, return to alpha 0.2. The speed filter is then not the right lever, and the jitter must be accepted or fixed mechanically.
- **Further options, after these three:**
  - kp 250 with kd 22, kff 0.8, kv 0.0014 (Kv_tot 1.15): more decay, similar jitter.
  - Measure backlash and friction wheels-up to settle the Q3 mechanism.

### Gaps
- The predictions inherit the model uncertainty: fast-mode period ±20 %, kv edges ±0.0005, nonlinear amplitudes ±30 %. The jitter-reduction ranking (alpha 0.1 > kd 18 ≈ split > db 80) is more trustworthy than the absolute numbers.
- Battery voltage was not logged. b_d grows ~12 % from a full to a sagging 3S pack, which moves the lower Kv edge from 0.80 to ~0.9.
