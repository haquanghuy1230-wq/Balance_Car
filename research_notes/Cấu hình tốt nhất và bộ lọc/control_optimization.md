# Control-structure and tuning improvements for the standstill jitter (±1.2°, ~0.3–0.6 s) and initial drift (a few cm)

Scope: the two-wheel balance car (STM32F103, 200 Hz loop, MPU6050, 20 kHz slow-decay PWM, ~2050 counts/rev, 1 count ≈ 0.1 mm of travel, so 100 counts ≈ 1 cm). Current firmware law (Src/balance.c): u = kp·(pitch − setpoint + kv·speed + ki·travel) + kd·rate_f + kff·speed, then ±deadband by sign. Current gains: **kp 200, kd 14, kv 0.0022, kff 0.8 (Kv_tot = kp·kv + kff = 1.24 duty per count/s), ki 0.0015 (kp·ki = 0.30 duty/count), sp_lim 5°, deadband 100, duty cap 2160 (60 %)**.

**Scripts and outputs.** All are in this folder; run them with `python <script>`. They import the existing models from `../Suy luận lại thông số đứng yên/`.
- <lqr_map.py> → [out_lqr.txt](out_lqr.txt): Bryson LQR on the refit model, mapped to firmware gains, and checked in the discrete model.
- <lqr_kp200.py> → [out_lqr_kp200.txt](out_lqr_kp200.txt): LQR scaled to a realistic stiffness, checked in the linear model and the nonlinear plant N.
- <nlsim_comp.py>: a copy of `nlsim.py` with new controller options:
  - deadband shapes (ramp, tanh);
  - dither;
  - Durdevic–Yang-style gap traversal;
  - a backlash-inverse "play operator" on the encoder;
  - slow setpoint auto-trim;
  - pitch-error integral.

  Its self-check reproduces nlsim's linear verdicts, and with the new options off it gives the same results as nlsim (baseline 1.83° vs 1.83°).
- <comp_exp.py> → [out_comp_A.txt](out_comp_A.txt) (gains), [out_comp_B.txt](out_comp_B.txt) (deadband), [out_comp_C.txt](out_comp_C.txt) (dither, gap traversal, play operator).
- <combo_exp.py> → `out_combo_*.txt`: combinations × 8 plant variants.
- <final_cand.py> → `out_final_*.txt`: candidate gain sets × 5 plants.
- <lin_combo.py> → [out_lin_combo.txt](out_lin_combo.txt): linear margins.
- <drift_exp.py> → [out_drift.txt](out_drift.txt): drift and trim.

**Plant N** (the earlier nonlinear refit; see [model_gain_rederivation.md](<../Suy luận lại thông số đứng yên/model_gain_rederivation.md>)): l 0.085 m, ts 0.5 N·m, w0 13.8 rad/s, Jr 6e-4, gear backlash 3° at the wheel (≈17 counts), Coulomb friction 140 static / 110 kinetic duty, coast at duty 0. Each case is simulated for 14 s and measured after 6 s. Seed-to-seed scatter of the pitch peak-to-peak (p-p) is ±0.03° (baseline 1.82 / 1.85 / 1.83° for seeds 1–3).

**Model uncertainty, applying to every number below.** Fast-mode period ±20 %, Kv window edges ±0.05 in Kv_tot, nonlinear amplitudes ±30 %. Backlash, friction and Jr were never measured; they were fitted to reproduce run 40. **The rankings are more trustworthy than the absolute values.**

**Reality check of the baseline.** Plant N with the current gains gives 1.83° p-p (±0.9°), duty ±515, period 0.36 s and 2.7 duty sign flips per 0.5 s. The measured values are ±1.2°, ±750 duty and 0.3–0.6 s. The model reproduces the character of the jitter but under-predicts its amplitude by about 30 %.

---

## Q1. LQR on the refit model vs the hand-tuned set: does LQR suggest a materially better point?

### Takeaway
**No.** On this model, every LQR solution needs much more derivative gain (kd ≥ 42) than the car tolerates.
- **Even the minimum-energy LQR** (control weight → ∞) is already kp ≈ 306, kd ≈ 42, Kv_tot ≈ 1.60. So kp 200 sits below the whole LQR family.
- **Textbook Bryson weights** give kp 450–2240 and kd 55–223, with poles at −180 to −890 s⁻¹. These cannot be realised with a 200 Hz loop and a 42 Hz DLPF.
- **In the backlash simulation, LQR sets** (kp 320–410, kd 43–52) reach the same ~1.0–1.1° p-p as simple kd 18. The cost is a 12–14 Hz chatter at ±1400–1900 duty, 3–4× the duty swing.

What LQR does usefully reveal:
- **The current set is lightly damped.** Its least-damped linear mode is T 0.50 s with ζ 0.19, and the actuator-gain margin is only 0.71–1.23×. It sits close to the oscillatory edge.
- **LQR's direction is more damping**: a larger kd/kp. Moving that way (kd 16–18) is the model's best single lever.

### Cited Findings
- **Current set, linear check** (local model, [out_lin_combo.txt](out_lin_combo.txt)):
  - Ideal-sensor continuous poles: −9.1 ± 33j (ζ 0.27), −1.0, −2.2.
  - Discrete 200 Hz model with the real filters (DLPF, D filter α 0.44, speed filter α 0.2, complementary filter, CF, 0.997):
    - least-damped mode T 0.50 s, ζ 0.19;
    - stable for actuator-gain multipliers 0.71–1.23;
    - 75 % of the 108-model × ±15 %-gain robustness box is stable (worst-case max Re +2.65 s⁻¹).
- **LQR, Bryson weights**, with control weight d_max = 0.3 (duty fraction) and Q on ground position, pitch, speed and pitch rate ([out_lqr.txt](out_lqr.txt)):

  | Weights (θ°, θ̇ °/s, x m, v m/s) | kp | kd | Kv_tot | kp·ki |
  |---|---|---|---|---|
  | (2, 30, 0.05, 0.2) | 819 | 93 | 2.73 | 2.15 |
  | (2, 30, 0.20, 0.3) | 713 | 73 | 1.98 | 0.54 |
  | (3, 50, 0.10, 0.3), d_max 0.2 | 452 | 55 | 1.90 | 0.72 |
  | (1, 15, 0.05, 0.15), d_max 0.5 | 2239 | 223 | 4.69 | 3.59 |

  - Each set has a fast pole at −180 to −890 s⁻¹.
  - With the real filters, all of them are linearly stable across the whole robustness box (ζ 0.86–1.0, gain range 0.3–0.5 up to >3).
- **Minimum-energy limit** (d_max → 1e-4): kp 306, kd 42.0, Kv_tot 1.60, kp·ki ≈ 0 ([lqr_kp200.py](lqr_kp200.py) probe).
  - LQR therefore cannot return kp 200 on this model.
  - kp 200 is ≈ 0.65× the minimum-energy kp. That is consistent with the current set's lower gain margin of 0.71.
- **LQR scaled to kp 320** across six state-weight shapes (position weight 5–50 cm, speed 0.1–0.6 m/s, pitch rate 15–60 °/s):
  - kd 43.1–44.0, Kv_tot 1.62–1.66, ki 0.00009–0.00057 (smaller as the position weight is loosened).
  - The gains hardly depend on the state weights. The pitch dynamics dominate.
  - At kp 410: kd 48–56, Kv_tot 1.70–1.86, ki 0.0002–0.0017 ([out_lqr_kp200.txt](out_lqr_kp200.txt)).
- **Nonlinear plant N** ([out_lqr_kp200.txt](out_lqr_kp200.txt)):

  | Set | Pitch p-p | Duty | Period | Flips per 0.5 s |
  |---|---|---|---|---|
  | Current | 1.83° | ±513 | 0.36 s | 2.7 |
  | T1 (kd 18, Kv 1.16, ki 0.0005) | 1.01° | ±490 | 0.22 s | 4.1 |
  | LQR320 sets | 0.97–1.08° | ±1350–1420 | 0.08 s | 12.2–12.5 |
  | LQR410 | 1.14° | ±1910 | 0.07 s | 14.2 |
  | kp 200 with LQR ratios (kd 27, Kv_tot 1.6) | 1.06° | ±700 | 0.15 s | 6.1 |

  - The kd 27 / Kv_tot 1.6 set is also linearly worse: ζ 0.18 and only 69 % of the box stable, because Kv 1.6 is too close to the upper Kv edge at kd 27.
- **Hardware evidence:** on the real car, kd 18 already gave an 8 Hz chatter (task summary). LQR's kd ≥ 42 is therefore far beyond what the hardware tolerates.
- **Literature agreement:**
  - On a two-wheeled balancing robot with 1:18 gearmotors (backlash measured as 1.3° on the gear side and 22° on the motor side), a "standard LQR controller developed based on the linear model" showed "violent oscillations", up to 0.4 rad peak-to-peak. A PID performed similarly ("a lot of oscillations around 35 Hz… mainly due to the backlash effect") — [Durdevic & Yang, IEEE SSRR 2013](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf).
  - "Even if gains are chosen to be LQR stable, the robot exhibits limit cycling in both the wheel position and pendulum angular position. Friction and other non-linearities in the drive train contribute to this limit cycle." — [Vasudevan, Dollar & Morrell, ASME DSCC2013-3843](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf).
  - Backlash chattering "limits the maximum achievable stable gain" — [Vasudevan & Dollar, JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf) (as quoted in the earlier project notes).

### Inferences
- **LQR is the right *language* here, but not a source of new gain values.** The firmware law already is full-state feedback on (θ, θ̇, speed, position).
  - The LQR optimum sits in a region (kd ≥ 40) that the unmodelled high-frequency dynamics exclude: backlash, gyro noise, frame flex, and the ~35 Hz structural mode reported by Durdevic.
  - A useful LQR would need these in the model, or a frequency-shaped cost. That is not worth the effort for this car.
- **What carries over from LQR:**
  - (a) Raise the damping ratio. The current ζ 0.19 is the weakest point of the hand-tuned set.
  - (b) Kv_tot sits naturally at 1.6 for kp ≥ 300, but at kp 200 and kd 14–18 the upper Kv edge is 1.36–1.48. So at kp 200, Kv_tot should be *lowered* toward 1.15–1.20, not raised.
  - (c) The position weight should stay small. Every reasonable xmax (≥ 5 cm) gives ki ≤ 0.0006 at kp 320, i.e. less than the current 0.0015.
- **The current set gets *better* with a weaker actuator.** In plant N:

  | Actuator-gain multiplier | 0.85 (weak battery) | 1.0 | 1.15 |
  |---|---|---|---|
  | Pitch p-p | 1.39° | 1.84° | 2.62° |

  This is the signature of a set near the upper (oscillatory) edge. Prediction to test: **jitter should be largest right after charging the battery.** Logging battery voltage would confirm it.

### Gaps
- The LQR used the continuous 4-state plant without filters, delay, backlash or quantisation. A discrete LQR on the augmented model, or a frequency-weighted LQR, was not attempted.
- kp in duty units depends on the poorly known torque constant ts (0.25–0.6 N·m). The absolute LQR kp values (306 and up) are therefore uncertain, probably by tens of percent. The kd/kp ratio and Kv_tot are less sensitive.
- No published balance-bot LQR weight set with a duty-unit mapping was found to compare against. The EduBal paper (arXiv 2005.09304) could not be read (binary PDF).

---

## Q2. Backlash and dead-zone compensation on cheap gearmotors: which methods reduce the jitter?

### Takeaway
On plant N with the current gains (baseline 1.83°, ±515 duty), none of the backlash-specific tricks beats simply re-tuning kd and Kv_tot.
- **Gap traversal** (Durdevic–Yang style kick across the gap) gives −22 % pitch at best, but **+47 % duty** and a faster cycle. It is very sensitive to the kick size: too big makes it worse (+32 %).
- **Dither** (100 Hz, ±50–150 duty) does **nothing** (+1 to +2 %).
- **A smooth deadband** helps only when it is wide: tanh over 150 duty gives −21 %. A linear ramp gives −1 to −3 %.
- **A backlash inverse on the encoder** ("play operator", half-width 4 counts) cuts **duty by 32 %** and pitch by 22 %. It slows the cycle to ~0.6 s, and wider play makes it worse.
- **Gain changes do better:** kd 16 gives −18 %, kd 18 gives −40 %, and Kv_tot 1.10 gives −27 %. They hold across all plant variants.
- **Vasudevan's adaptive friction-compensation (Vfc) algorithm** is useful as a *measurement* tool for the deadband (Q5). It is not a backlash cure.

### Cited Findings
- **Simulated remedies, plant N, current gains** ([out_comp_A.txt](out_comp_A.txt), [out_comp_B.txt](out_comp_B.txt), [out_comp_C.txt](out_comp_C.txt)):

  | Remedy | Pitch p-p | Duty | T | Flips/0.5 s | Δ pitch |
  |---|---|---|---|---|---|
  | Baseline (sign-step deadband 100) | 1.83° | ±515 | 0.36 s | 2.7 | — |
  | Linear ramp, 50 / 150 duty | 1.81 / 1.77° | ±510 | 0.36 | 2.7 | −1 / −3 % |
  | Linear ramp, 300 duty | 1.79° | ±400 | 1.14 | 0.8 | −2 % (slow sway) |
  | tanh, 50 / 150 duty | 1.84 / 1.44° | ±510 / ±480 | 0.36 / 0.35 | 2.8 | 0 / −21 % |
  | Dither ±50 / ±100 / ±150 (100 Hz square) | 1.84 / 1.87 / 1.86° | up to ±650 | 0.36 | 2.8–7.2 | ≈0 |
  | Gap traversal, 17 counts, kick 300 | 1.69° | ±757 | 0.21 | 4.3 | −8 % |
  | Gap traversal, 9 counts, kick 400 | 1.42° | ±755 | 0.16 | 5.9 | −22 % |
  | Gap traversal, 17 counts, kick 600 / 1000 | 1.81 / 2.41° | ±1010 / ±1405 | 0.15 / 0.12 | 6.3 / 8.1 | −1 / +32 % |
  | Encoder play operator, 4 / 8 / 12 counts | 1.43 / 1.76 / 2.37° | ±350 / ±370 / ±450 | 0.62 / 1.0 / 1.33 | 1.6 / 0.9 / 0.8 | −22 / −4 / +30 % |
  | kd 16 / kd 18 | 1.51 / 1.09° | ±535 / ±490 | 0.33 / 0.24 | 3.0 / 3.9 | −18 / −40 % |
  | Kv_tot 1.10 (kv 0.0015) | 1.33° | ±475 | 0.33 | 2.7 | −27 % |
  | Speed filter α 0.1 | 1.45° | ±390 | 0.53 | 1.8 | −21 % |
  | Kv_tot 1.40 (kv 0.003) | 11.6° | ±2130 | 0.53 | — | oscillation, sp_off pinned at ±5° |

- **Robustness of the ranking across plant variants.** The sets are combinations on top of the current gains ([out_combo_*.txt](out_combo_N.txt)). C1 = kd 18. C2 = kd 16 + Kv_tot 1.10. C6 = kd 18 + Kv_tot 1.16 + deadband 80. C8 = C6 + gap traversal (9 counts, kick 300).

  | Plant | Current | C1 | C2 | C6 | C8 |
  |---|---|---|---|---|---|
  | N | 1.82 | 1.11 | 1.03 | **0.90** | 1.04 (±707 duty, 7.6 flips) |
  | Weak battery (gain 0.85) | 1.42 | **1.00** | 1.65 | 1.69 (1.1 s sway) | 1.20 |
  | Backlash 1.5° | 0.83 | **0.51** | 0.75 | 0.86 | 0.83 |
  | Backlash 5° | 3.24 | 1.86 | 1.80 | **1.62** | 1.75 |
  | Over-compensated, no backlash (fs 100 / fc 70) | 2.46 | 0.72 | 0.42 | **0.23** | 0.68 |
  | Stick-slip, no backlash (fs 220 / fc 100) | 1.37 | 1.08 | 1.12 | 1.22 | **0.96** |

  Pitch p-p in degrees.
  - **C1 (kd 18 alone) is the only change better than baseline on every plant.**
  - Sets that lower Kv_tot to 1.10–1.16 together with deadband 80 lose badly on a weak battery: b_d rises to ≈0.94 there, so the lower Kv edge comes closer.
- **Candidate sets with only gain changes** (deadband stays 100; [out_final_*.txt](out_final_N.txt)). Pitch p-p in degrees:

  | Set | N | Gain 0.85 | Gain 1.15 | Backlash 5° | Stick-slip |
  |---|---|---|---|---|---|
  | Current | 1.84 | 1.39 | 2.62 | 3.23 | 1.39 |
  | R1: kd 16, Kv_tot 1.20 (kv 0.0020), ki 0.0015 | 1.37 | 1.08 | 1.76 | 2.45 | 1.11 |
  | R2: kd 18, Kv_tot 1.20, ki 0.0015 | 1.05 | 0.96 | 1.10 | 1.79 | 1.00 |
  | R3: kd 16, Kv_tot 1.16, ki 0.0008 | 1.17 | 1.06 | 1.36 | 2.01 | 0.98 |
  | R4: kd 18, Kv_tot 1.16, ki 0.0015 | 0.96 | 1.05 | 1.04 | 1.69 | 1.07 |

  - Every R set beats the current set on every plant.
  - The duty swing stays at ±470–550 on plant N.
  - The kd 18 sets cycle faster (0.20–0.27 s, 3.5–4.7 flips per 0.5 s).
- **Linear margins** of these sets ([out_lin_combo.txt](out_lin_combo.txt)):

  | Set | ζ | T | Gain range | Box stable |
  |---|---|---|---|---|
  | Current | 0.19 | 0.50 s | 0.71–1.23 | 75 % |
  | kd 16, Kv 1.24 | 0.29 | — | 0.71–1.41 | 85 % |
  | kd 18, Kv 1.24 | 0.39 | — | 0.71–1.66 | 91 % |
  | R3 (kd 16, Kv 1.16, ki 0.0008) | 0.42 | — | 0.75–1.73 | 96 % |
  | kd 18, Kv 1.20, ki 0.0008 | 0.45 | — | 0.72–1.88 | 96 % |
  | R4 (kd 18, Kv 1.16, ki 0.0015) | 0.53 | — | 0.77–2.14 | 91 % |

- **Durdevic & Yang 2013** ([SSRR paper](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf)):
  - **Method.** A hybrid switching controller. LQR runs in "contact mode". After a direction change, a "backlash mode" applies u = Kp·b(t), where b is the remaining gap and Kp = u_max/b_max. "The motors have more power at the beginning when the backlash effect happens, and decrease as the backlash angle becomes smaller."
  - **Gap measurement.** The gap is estimated from motor-shaft position: the measured motor position is subtracted from the known maximum backlash angle.
  - **Weighting.** The backlash controller is weighted by tilt angle (critical angles 0.17 rad and 0.6 rad), because "it thus interrupted the linear controller from stabilizing the platform" at larger tilts.
  - **Result.** Pitch oscillation fell from up to 0.4 rad p-p to 0.2 rad, "a halving at system's resonance frequency" (about 35 Hz). The platform is described as light, "causing the gearing to suffer badly from backlash effect".
- **Vasudevan, Dollar & Morrell 2013** ([DSCC2013-3843](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf)):
  - **Control law.** V = V_uc + V_fc·sign(V_uc), i.e. exactly the firmware's ±deadband.
  - **Diagnosis.** "Either under or overestimation of this parameter will lead to limit cycles."
    - Under-estimation: the power-equivalent products (V × wheel speed and V × pitch rate) are "either predominantly positive or predominantly negative".
    - Over-estimation: they "cycle with a symmetrical distribution about the zero value line".
  - **Adaptation.** V_fc is incremented until operation leaves quadrants I and II, and decremented when the power samples are symmetric and the mean pendulum power exceeds a threshold. The averaging window is 5–15 natural-frequency cycles ("reducing the value of n below five usually results in the over-estimation"). V_fc is clamped to 0.549–1.569 V.
  - **Result.** Limit cycles fell "from 220 degrees in wheel angle and 15 degrees in pitch to 9.9 degrees and 1.3 degrees" within 10 s. "The algorithm is not based on absolute values of parameters, so the performance is robust and accounts for mechanical reconfiguration and wear."
- **Dither:**
  - Sinusoidal dither was shown to quench a limit cycle in a closed-loop DC motor with both dead zone and backlash (Tung & Chen 1993, [doi 10.1007/BF01968359](https://www.doi.org/10.1007/BF01968359); abstract via search summary, not read in full).
  - A 2025 low-cost robot uses high-frequency dither to keep motors "near-threshold" against stiction. It uses a separate feed-forward "backlash bias" (opposing preload between two motors) for the gap — [AhaRobot, arXiv 2503.10070](https://arxiv.org/pdf/2503.10070) (search summary).
- **Practitioner reports** (earlier project notes): ≈3° gearmotor backlash measured on a Pololu balancer, and a Balboa that stopped balancing until the tighter gear train was swapped — [Pololu forum 14530](https://forum.pololu.com/t/dc-gearmotor-selection-for-balancing-robot/14530); [Pololu forum 18458](https://forum.pololu.com/t/balboa-not-balancing-with-75-1-motors/18458).

### Inferences
- **Why the backlash tricks underperform here:**
  - **Gap traversal** kicks the motor across the gap faster. The wheel then receives the impact earlier and harder, and the loop sees a sharper disturbance. It trades amplitude for frequency and duty. Durdevic's 2× gain was obtained against a much worse baseline (0.4 rad p-p, at a 35 Hz resonance) than this car's ±1.2°.
  - **Dither at 100 Hz** is filtered by the motor's mechanical time constant (tens of ms). It cannot move the rotor across a 17-count gap. Dither addresses stiction, not geometric play.
  - **The play operator** stops the encoder rattle from feeding the positive-feedback speed path. This is the mechanism identified in the earlier notes: Kv_tot 1.24 > b_d 0.8 amplifies the rotor-side rattle into sp_off. It works only if the play width is *smaller* than the true half-gap. A wider play adds a lag and produces a slower ~1 s sway. Without a backlash measurement it is a gamble; the 4-count version is the only safe one.
- **The car's jitter is mostly "a lightly damped loop excited by backlash".** It is not a pure backlash relay cycle. Evidence:
  - The current set's linear ζ is 0.19.
  - Every remedy that adds damping (kd up, Kv_tot down, speed filter α down) shrinks the cycle on every plant variant.
  - Backlash-specific remedies give little.
- **Best path:** first re-tune for damping (kd 16–18, Kv_tot ≈ 1.16–1.20). Then, optionally, a 4-count play operator on the encoder, or tanh-150 deadband shaping, for another ~20 %. Only mechanical work (a lower-backlash gearbox, or shimming the mesh) removes the root cause.
- **Expected real-car gain** from re-tuning alone: the model says −35 to −45 % pitch p-p (1.8° → 1.0–1.2°), with duty about the same (±480). Apply the ±30 % model uncertainty and expect roughly ±0.6–0.9° on the car, from today's ±1.2°.

### Gaps
- Backlash size, Jr and friction were not measured. A wheels-up slow duty reversal, logging the encoder counts that pass before the wheel moves, would fix the gap width for the gap-traversal and play-operator methods.
- The model does not reproduce the measured **8 Hz chatter at kd 18**: it shows a 4 Hz cycle at kd 18. The kd ceiling is set by unmodelled dynamics (gyro noise through the D path, frame or structural resonance, motor electrical lag). kd 18 may therefore be infeasible on the car even though the model favours it.
- The Vasudevan adaptive-V_fc loop itself was not simulated. Only its static equivalent, a deadband sweep, was (Q5).
- The Tung & Chen and AhaRobot findings come from search summaries, not the full texts.

---

## Q3. Disturbance observer / ESO / pitch integral vs ki on travel vs slow automatic setpoint trim, for the shifting balance point

### Takeaway
- **A pitch-channel integrator, DOB or ESO cannot hold a stationary car with a setpoint error.** A balance-point error Δθ is a constant gravity torque M·g·l·Δθ. Cancelling it with motor torque makes the car accelerate. The only stationary equilibrium is the car leaning at the true balance point, and that needs a *position-referenced* correction: ki on travel, or a setpoint trim.
  - Simulated: ki 0 plus a pitch integral drifts 93 cm in 40 s, against 100 cm with ki 0 alone.
- **A slow setpoint auto-trim** (setpoint += sp_off·DT/τ) **on top of** ki brings the car back to where it was armed:
  - τ 10 s: 2.7 cm peak excursion, back to 0.0 cm by 40 s.
  - τ 3 s: 2.3 cm peak, back within 10 s.
  - No jitter penalty.
- **The biggest drift reduction is a persistent trim** that carries the converged trim (or mean sp_off) into the next arming. With a 0.5° error pre-trimmed to 0.1°, the excursion is 1.0 cm, against 3.6 cm untrimmed.
- **Raising ki** to 0.003 halves the drift (2.0 cm), but costs linear robustness.

### Cited Findings
- **Simulation** (plant N, current gains, setpoint error +0.5°, 40 s; [out_drift.txt](out_drift.txt)). Travel in cm:

  | Variant | 2 s | 5 s | 10 s | 20 s | 40 s | Max |
  |---|---|---|---|---|---|---|
  | ki 0.0015 (current) | −2.8 | −3.1 | −3.5 | −3.2 | −3.5 | 3.6 |
  | ki 0.0008 | — | — | — | — | — | 6.7 |
  | ki 0.003 | — | — | — | — | — | 2.0 |
  | ki 0 | −4.2 | −11.5 | −23.6 | −49.2 | −99.6 | 99.7 |
  | ki 0.0015 + trim τ 10 s | −2.7 | −2.2 | −1.6 | −0.6 | −0.0 | 2.7 |
  | ki 0.0015 + trim τ 30 s | — | — | — | — | −1.2 | 3.0 |
  | ki 0.0015 + trim τ 3 s | −2.2 | −1.2 | −0.1 | +0.2 | — | 2.3 |
  | ki 0.0008 + trim τ 20 s | — | — | — | — | −1.0 | 4.8 |
  | ki 0.0015 + pitch integral (kip 20) | — | — | — | — | −3.5 | 3.7 |
  | ki 0 + pitch integral (kip 20) | — | — | — | — | −93.0 | 93.0 |
  | ki 0.0015, residual error 0.1° (pre-trimmed) | — | — | — | — | — | 1.0 |
  | ki 0.0015, no error | — | — | — | — | — | 0.5 |
  | kd 16, Kv_tot 1.16, ki 0.0008 + τ 20 s | — | — | — | — | −0.7 | 5.1 |

  - The trim converged to +0.37 to +0.51°, i.e. the injected 0.5° error.
  - Pitch p-p over 30–40 s was 1.80–1.88° for every current-gain variant, so the trim does not affect the jitter. The kd 16 / Kv_tot 1.16 / ki 0.0008 + τ 20 s variant had 1.16° p-p.
  - Caveat: the pitch-error integral was clipped to ±2 deg·s, i.e. at most ±40 duty. See the analytic argument below for why an unclipped one cannot help either.
- **Analytic check of the ki 0 drift.** With ki 0, steady drift needs sp_off = −kv·v = Δθ, so v = −0.5/0.0022 = −227 counts/s ≈ 2.3 cm/s. The simulation gives ≈2.5 cm/s.
  - A pitch integral forces mean err → 0, which is the same equation. The drift speed cannot go to zero without a travel term.
- **The steady-state travel with ki** is Δθ/ki: 0.5/0.0015 = 333 counts ≈ 3.3 cm. The simulation gives 3.5 cm.
- **Cost of ki** (earlier linear analysis, kp 200, kd 18, kv 0.0053):

  | ki | 0 | 0.0005 | 0.002 |
  |---|---|---|---|
  | Slowest pole (s⁻¹) | −1.19 | −0.33 | −0.53 |
  | Robustness box stable | 96 % | 75 % | 52 % |

  — [model_gain_rederivation.md](<../Suy luận lại thông số đứng yên/model_gain_rederivation.md>).
  - At the current gains, ki 0.0005 vs 0.0015 changes the box fraction only from 76 % to 75 % ([out_lin_combo.txt](out_lin_combo.txt)).
  - ki has no measurable effect on the jitter: ki 0 / 0.0005 / 0.001 / 0.0015 give 1.80 / 1.81 / 1.84 / 1.83° ([out_comp_A.txt](out_comp_A.txt)).
- **Practice:**
  - SimpleFOC's velocity-PI → pitch-setpoint cascade "keeps the balancer still even when the zero angle has an offset" — [simplefoc/arduino-foc-balancer](https://github.com/simplefoc/Arduino-FOC-balancer) (cited in [practice_and_literature.md](<../Suy luận lại thông số đứng yên/practice_and_literature.md>)).
  - No source gave a worked "integrate average duty or sp_off into the setpoint" example (same file, Q3 Gaps).
- **ADRC/ESO on balance robots:**
  - Published designs use an ESO in the pitch loop *plus* a separate speed or displacement loop. Examples: an "ADRC methodology based on the extended state observer" for attitude (IEEE Access 2023, [DOAJ record](https://doaj.org/article/2c1ccf0c7f07404599169e03e634b95d)); two LADRCs, one for body angle and one for displacement ([J. Eng. Baghdad](https://joe.uobaghdad.edu.iq/index.php/main/article/view/3528)); a double loop with PID speed and ADRC pitch ([HIT/CCC 2016](https://scholar.hit.edu.cn/en/publications/study-on-control-design-of-a-two-wheeled-self-balancing-robot-bas/)).
  - The reported gains are robustness to load changes and external disturbances. The Baghdad paper claims ">90 % improvement" over PID.
  - All of this is from abstracts or search summaries. The claims are not verified, and the improvement figures are low-reliability.

### Inferences
- **Mean duty is the wrong signal for the trim.** With ki on, the steady state has mean duty ≈ 0 even when the setpoint is wrong: the car settles displaced by Δθ/ki with sp_off = −Δθ. Mean duty therefore carries no information. **Mean sp_off (or ki·travel) is the right trim signal**, and the simulation confirms trim → Δθ.
- **Safe trim design** (inferred from the simulations and the double-integrator structure):
  - τ ≥ 10 s;
  - clamp |trim| ≤ 2°;
  - update only while |speed| is small and no push is in progress (|err| < ~2°);
  - keep ki, because the trim alone (ki 0) is a pure speed-integral and is slow;
  - save the trim at disarm, so the next arming starts within ~0.1° of balance. The balance point drifts ~1° per hour, which is negligible within one run and corrected run-to-run.
- **A DOB/ESO in the pitch channel is not worth implementing** for this goal. It could estimate the torque offset, but compensating that offset still needs a lean, i.e. the same setpoint/position loop. For noise and push rejection, the existing structure is already a full-state law.
- **Effort ranking for drift:**
  1. Persistent trim saved at disarm (small code change, largest effect).
  2. In-run trim with τ ≈ 10 s.
  3. ki 0.0015 → 0.002–0.003 (one constant, but it reduces robustness).

  A pitch integral or ESO should not be done.

### Gaps
- The simulations start the car at 1° tilt with a perfect complementary filter. Real arming transients (complementary-filter convergence from a hand-held start, gyro bias) were not modelled, and they may dominate the measured 4–7 cm.
- Linear stability of trim + ki (a double integral on position) was only checked in the nonlinear simulation at τ ≥ 3 s, not via eigenvalues.
- No source quantifies how fast the balance point of hobby cars drifts (battery shift, temperature, IMU bias). The ~1°/h figure is from this project.

---

## Q4. Gain-tuning methodology for this car

### Takeaway
- **Ziegler–Nichols does not apply.** The plant is open-loop unstable, and ZN's sustained-oscillation step drives the loop to marginal stability.
- **Use instead:**
  - (1) the practitioners' ordered procedure (mechanical zero → kp → kd → ×0.6–0.8 → speed-loop polarity and gain → position/integral → deadband), with **this car's measured bounds as the stopping rules**;
  - (2) one-change-per-run logging with fixed metrics;
  - (3) model-based optimisation against the logged runs: refit the plant, then choose gains that maximise damping over a robustness box. This project already has this machinery.
- **Relay autotuning** is possible in principle on the stabilised inner loop, but adds little over (3).

### Cited Findings
- **ZN on unstable plants:**
  - ZN settings give "high overshoot and oscillations" on unstable processes, which motivated modified continuous-cycling rules (Chidambaram & Saxena, *Relay Tuning of PID Controllers*, [academia.edu summary](https://www.academia.edu/116227973/Relay_Tuning_of_PID_Controllers)).
  - ZN "forces the process into a condition of marginal stability which may lead to unstable operation" ([US patent 5229699](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/5229699)).
  - Relay feedback avoids this and has been used to auto-tune controllers for unstable processes ([Åström, recent developments](https://people.kth.se/~kallej/papers/Recent_Astrom.pdf)).
  - A forum report of ZN on a linearised inverted pendulum going unstable — [MathWorks Answers 599059](https://au.mathworks.com/matlabcentral/answers/599059-how-can-i-tune-my-pid-controller-using-ziegler-nichols) (informal).
- **Practitioner order** (consensus across Chinese STM32 tutorials, compiled in [hobby_balance_bot_practice.md](<../Thông số đứng yên xe cân bằng/hobby_balance_bot_practice.md>)):
  1. Mechanical zero: tilt to the tipping point both ways and average.
  2. Upright kp until large low-frequency oscillation.
  3. kd until small high-frequency jitter.
  4. Multiply both by 0.6 (0.6–0.9).
  5. Check the speed-loop polarity: "positive feedback".
  6. Speed kp, with Ki = Kp/200.
  7. Re-trim kd if it still sways; then the deadband.

  Sources: [iotword](https://www.iotword.com/10594.html), [cnblogs Red_Point](https://www.cnblogs.com/tureno/articles/19138807), [2048ai](https://2048ai.net/681da907a5baf817cf49f166.html).
  - Symptoms: "slowly swinging back and forth in place means the speed loop is about right" (2048ai). A larger speed kp "weakens the upright loop… wobbling to a stop"; the fix is to lower speed kp and raise upright kd ([WxxGreat](https://github.com/WxxGreat/STM32-Balance-Car)).
  - Run the PD loop first with the speed and turn loops off, at a stable ~200 Hz period ([cnblogs 20143444](https://www.cnblogs.com/yu99999come/p/20143444) via search summary).
- **ArduPilot balance-bot tuning:** "high P causes oscillation, high I slow oscillation, very high D very fast wobble; low D also causes wobbling" — [ArduPilot](https://ardupilot.org/rover/docs/balance_bot-tuning.html).
- **This car's measured bounds** (task summary and earlier notes):
  - runaway if Kv_tot < ~0.77–0.8;
  - ~0.4 s oscillation with kv alone above ~0.0055 at kp 200 (Kv_tot ≈ 1.1 with kff 0, or ≈ 1.36 in the model at kd 14);
  - 8 Hz chatter at kd 18;
  - growing ~3 s swings of ±13° with PD only.
- **Model-predicted windows at kp 200** (refit model):
  - Kv_tot stable over 0.80–1.36 (kd 14), 1.48 (kd 18), 1.60 (kd 22).
  - ζ of the balance mode 0.19 (current) → 0.53 (kd 18, Kv_tot 1.16) ([out_lin_combo.txt](out_lin_combo.txt)).

### Inferences
**Recommended procedure for this car** (my synthesis; each step changes one thing):
0. **Instrument first.**
   - Log battery voltage. With the current gains, the model predicts the jitter nearly doubles (1.39° → 2.62°) from a 0.85× to a 1.15× actuator gain.
   - Do three wheels-up tests:
     - (a) a slow duty triangle ±300 at ~0.2 Hz → friction (breakaway / kinetic) and backlash (counts passing before wheel motion);
     - (b) a 0 → 720 duty step logged at 5 ms → mechanical time constant / Jr;
     - (c) a speed-vs-duty sweep → b_d.

     These four numbers pin the model's uncertain parameters.
1. **Mechanical zero / setpoint.** Use the mean sp_off from the last calm run, or the persistent trim (Q3).
2. **kd at fixed kp 200.** Step kd 14 → 15 → 16 → 17. Stop one step below where the 6–10 Hz chatter appears (it is known to appear at 18). Model: every +2 in kd gives −18 % jitter, and it raises the upper Kv edge by ~0.06.
3. **Kv_tot.** Keep kff 0.8. Step kv 0.0022 → 0.0020 → 0.0018 (Kv_tot 1.24 → 1.16). Stop if the car starts creeping or running away (the lower edge, worse with a weak battery). Target Kv_tot ≈ b_d + 0.35.
4. **ki.** The smallest value that stops the drift within ~5 s, typically 0.0008–0.0015. Then add the persistent trim.
5. **Deadband.** Use the Vasudevan power-sign test on a logged run (Q5). Step it by ±20.
6. Optional extras, each as its own run: speed filter α 0.2 → 0.1; play operator 4 counts; tanh deadband shaping.

**Metrics per 8 s log**, compared with the model predictions: max |err| per 500 ms, duty range, sign flips per 0.5 s, dominant period, travel at 2 / 5 / 10 s, sp_off range.

**Optimisation against logged data.**
- Refit l, ts, Jr, backlash and friction of nlsim by least squares on several logged runs. The runs must have different gains (e.g. runs 40–53), and the fit should cover the time series of pitch, duty and speed.
- Then rerun the robust gain scan (robust_opt.py / final_cand.py) on the refitted model.
- This is the "proper" method. Its weak point is the 50 ms log resolution: a 0.3 s cycle gives only 6 points per period. Faster logging (5–10 ms) of a 2–3 s window would make the fit meaningful.

**Relay autotune** is not recommended: the plant must already be stabilised, and the relay amplitude has to exceed the deadband and backlash, so it would measure the nonlinearity rather than the linear loop.

### Gaps
- No source with a worked relay-autotune or data-driven gain optimisation on a DC-geared balance bot was found.
- The "×0.6" rule and Ki = Kp/200 come from vendor tutorials. They carry no stated rationale and cannot be converted directly to this firmware's units.

---

## Q5. Deadband value, duty cap, PWM frequency / decay mode effects on the jitter; overall ranking

### Takeaway
- **Deadband** has an optimum near the kinetic friction, slightly below it. In plant N (fc 110 duty) the jitter vs deadband is:

  | Deadband | 0 | 50 | 80 | 100 | 120 | 140 |
  |---|---|---|---|---|---|---|
  | Pitch p-p | 2.74° | 2.30° | **1.49°** | 1.83° | 2.25° | 2.72° |

  The best value depends on the plant: 80 is worse with a weak battery, stick-slip or small backlash. **Set it by measurement** (Vasudevan signature, or a wheels-up friction test), not by guess.
- **The duty cap** (2160 → 3600) and **braking instead of coasting at duty 0** have **no effect** at standstill (1.82–1.83° vs 1.83°).
- **PWM** is already 20 kHz slow-decay (drive/brake), which the sources rate as the more linear choice at low speed. Fast decay would enlarge the effective dead zone. No further gain is expected.

### Cited Findings
- **Deadband sweep and shapes**, plant N, current gains ([out_comp_B.txt](out_comp_B.txt)):
  - db 0 also drifts: −209 counts over 8 s.
  - Over-compensation alone (no backlash, fs 100 / fc 70): current set 2.46°, deadband 80 with better damping 0.23° ([out_combo_overcomp_noBL.txt](out_combo_overcomp_noBL.txt)).
  - Weak battery: deadband-80 sets lose (C3 2.11°, C6 1.69° vs 1.42° current) ([out_combo_N_gain0.85.txt](out_combo_N_gain0.85.txt)).
- **Duty cap 3600:** 1.82°, ±511. **Brake at duty 0:** 1.83° ([out_comp_A.txt](out_comp_A.txt)).
  - The cap matters only for push recovery and saturation. The earlier notes showed the sp_lim clamp, not the duty cap, is what fails at 12° tilts.
- **Firmware PWM:** TIM2 and TIM4 Period 3599 with Prescaler 0 at 72 MHz → 20 kHz (Src/main.c lines 558–560 and 670–672).
  - motor_set() drives with one input held high and PWMs the other, so the off-time is brake (slow decay). Duty 0 sets both inputs low (coast) (Src/motor.c).
- **Decay modes:**
  - Slow decay "exhibits the least current ripple", but "on decreasing current steps, slow decay will take a long time to settle" — [TI DRV8436E datasheet](https://www.ti.com/document-viewer/DRV8436E/datasheet/GUID-B74C0E4E-E013-4F3B-A233-9923F4F7FD3B) (stepper current-regulation context).
  - On a TT gearmotor, slow decay lowered the minimum spinning speed from ≈3000 to ≈1200 RPM (a smaller effective dead zone), and PWM frequency mattered mostly below ≈30 % duty — [Adafruit, low-speed brushed DC](https://learn.adafruit.com/improve-low-speed-performance-of-brushed-dc-motors/pwm-and-brushed-dc-motors) (via the earlier notes).
- **Vasudevan's diagnostic** ([DSCC2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf)): under-compensation gives one-signed power products (V × speed, V × pitch rate). Over-compensation gives symmetric ± cycling.

### Inferences
**Deadband procedure:**
- From a logged calm run, compute sign(duty)·speed and sign(err)·rate over 5–15 jitter cycles.
  - Mostly one sign → raise the deadband by 10–20.
  - Symmetric → lower it by 10–20.
- Repeat the check after any gain change, because the optimum moves with the damping.
- The measured friction (93 duty internal, 120–160 breakaway on the ground) brackets the plausible optimum at ~80–110.
- Online adaptation (Vasudevan's algorithm) would automate this. It is worth it only if the friction changes noticeably (temperature, wear).

**PWM:**
- 20 kHz slow decay is already the right choice. Lowering the frequency (e.g. 1–4 kHz) can reduce the effective dead zone of some drivers. This is not quantified for this car, and it adds audible noise.
- The coast-at-zero branch is practically never used, because the deadband jumps |u| ≥ 1 straight to ≥ 101.

### Overall ranking (expected benefit vs implementation effort)
Model-predicted changes on plant N relative to the current set (1.83° p-p, ±515 duty, 3.6 cm drift at a 0.5° setpoint error). Real-car effects are probably ±30 % of these.

| Rank | Change | Effort | Jitter (pitch p-p) | Drift | Risk / notes |
|---|---|---|---|---|---|
| 1 | **kd 14 → 16** (then 17 if no chatter) | 1 constant | −18 % (kd 16), −40 % (kd 18) | — | Known 8 Hz chatter at kd 18 caps it. Linear ζ 0.19 → 0.29 / 0.39. |
| 2 | **Kv_tot 1.24 → 1.16–1.20** (kv 0.0022 → 0.0018–0.0020, kff stays 0.8) | 1 constant | −27 % at Kv_tot 1.10 alone (1.16–1.20 alone not simulated); with kd 16: R1 −26 %, R3 −36 % | — | Lower edge ~0.8–0.94 (weak battery). Do not go below 1.15. |
| 3 | **Persistent setpoint trim** saved at disarm, seeded from mean sp_off | small code | 0 | 3.6 → ~1.0 cm | Clamp ±2°, only update when calm. |
| 4 | **In-run auto-trim** τ ≈ 10 s on sp_off | small code | 0 | returns to 0 within ~30 s (peak 2.7 cm) | Double integral: keep τ ≥ 10 s. |
| 5 | **Deadband set by measurement** (power-sign test), likely 80–100 | 1 constant + log analysis | up to −19 % if over-compensated, + if under | small | Plant-dependent. Re-check after gain changes. |
| 6 | **Speed filter α 0.2 → 0.1** | 1 constant | −21 %, duty −25 % | — | Period lengthens to ~0.5 s; possible slow sway. |
| 7 | **Encoder play operator, 4 counts** | ~5 lines | −22 %, duty −32 % | — | Needs a backlash estimate. 8–12 counts make it worse. |
| 8 | **tanh deadband, ramp 150** | ~2 lines | −21 % (only at width 150) | — | Narrow ramps do nothing. |
| 9 | ki 0.0015 → 0.003 | 1 constant | 0 | 3.6 → 2.0 cm | Lowers the robustness box (52 % at ki 0.002 in the earlier scan). |
| 10 | Gap-traversal kick (9 counts, kick 400) | moderate code, needs gap estimate | −22 % | — | Duty +47 %, faster chatter, very sensitive to kick. |
| — | LQR-derived gains (kd ≥ 42) | — | ≈ −40 % in the model | — | 12 Hz chatter, ±1400 duty: infeasible. |
| — | Dither (100 Hz), duty cap, brake at 0, pitch integral / ESO | — | ≈0 | ≈0 (pitch integral cannot stop drift) | Not recommended. |
| ∞ | **Mechanical:** lower-backlash gearbox or tighter mesh | hardware | jitter scales ~linearly with backlash (1.5° gap: 0.83°; 5° gap: 3.24°) | — | The only root-cause fix. |

**Suggested first test run** (gains only, no new code): kp 200, **kd 16, kv 0.0020 (Kv_tot 1.20), kff 0.8, ki 0.0015**, sp_lim 5, deadband 100.
- Model prediction: 1.37° p-p (−25 %), ±510 duty, T 0.32 s.
- If there is no chatter: next run kd 17–18 and/or kv 0.0018. Model for kd 18 / kv 0.0018: 0.96° p-p (−48 %), T 0.23 s.

### Gaps
- No source quantified jitter vs PWM frequency on hobby balance cars (the earlier notes reported the same gap).
- The real car's effective deadband optimum is unknown until the power-sign test or a friction measurement is done.
- The ranking assumes backlash ≈ 3°. If the real gap is much smaller (≤ 1.5°), the jitter is mostly the lightly damped loop, and ranks 1–2 matter even more. If it is larger (≥ 5°), all controller remedies shrink to ~−45 % at best, and mechanics dominate.
