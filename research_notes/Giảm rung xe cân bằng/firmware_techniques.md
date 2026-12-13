# Firmware / control-algorithm techniques to reduce standstill limit-cycle jitter (geared-DC balance car)

Scope: changes that fit `Src/balance.c` in the 200 Hz loop, each as a RAM-tunable coefficient whose default keeps today's behaviour. Current set: kp 200, kd 16, setpoint −0.58, kv 0.0020, ki 0.0015, kff 0.8, sp_lim 5, deadband 100 (hard step), SPEED_ALPHA 0.2, RATE_ALPHA 0.44 (25 Hz), MPU DLPF 42 Hz.

New simulation work for this note (all in this folder; the plant model is the earlier backlash + Coulomb/stiction model, extended):
- `nlsim_v2.py` copies `../Cấu hình tốt nhất và bộ lọc/nlsim_comp.py` and adds three options: F1 ground-speed correction (`rate2sp` for the speed loop only, `rate2spd` for every path), a moving-average speed window (`spd_win`), and velocity-sign friction compensation (`db_mode 3`). The built-in linear self-check still passes.
- `exp_v2.py` holds deadband shapes and signal-path changes on plant N → `out_db_N.txt`, `out_path_N.txt`.
- `exp_seeds.py` runs 11 candidates × 6 plant variants × 4 seeds and scores **pitch sd** (more robust than p-p) → `out_seeds_*.txt`.
- `exp_diag.py` removes one imperfection at a time → `out_diag_N.txt`.
- `exp_combo2.py` and `exp_rate.py` cover combinations and a RATE_ALPHA sweep → `out_combo2_*.txt`, `out_rate_*.txt`.
- Plant N (backlash 3°, Coulomb 140/110, Jr 6e-4) at the current gains gives pitch sd 0.35°, period 0.31 s, ~6 sign flips/s. The real car shows sd 0.4–0.5°, 0.33 s and ~8 flips/s, so the plant is near but not exact. The variants are gain ±15 %, backlash 1.5° / 5°, and stick-slip with no backlash.

**Ranked result (cheapest × biggest expected effect first):**

| # | Change (RAM coefficient, default = today) | Code | Model effect on pitch sd (6 plants) | Main risk |
|---|---|---|---|---|
| 1 | `rate_alpha` 0.44 → **1.0** (drop the 25 Hz software D filter; MPU DLPF 42 Hz stays) | 1 line | −15 to −43 % on 5 plants, +2 % on stick-slip-only | 8 Hz chatter if the kd-18 chatter was vibration pickup rather than lag |
| 2 | `speed_alpha` 0.2 → **0.1** (= old F3) | 1 line | −12 to −50 % on 5 plants, +18 % on stick-slip-only | slow ~0.5 s sway |
| 1+2 | both | 2 lines | N −44 %, gain1.15 −58 %, backlash5 −50 %, gain0.85 −22 %, backlash1.5 0 %, stick-slip +21 % | as above |
| 3 | deadband shape `db_w` (0 = hard step; linear ramp over \|u\|<db_w) | 3 lines | **strongly plant-dependent**: ramp 200 gives −35 % (N), −43 % (gain1.15), but +58 % (gain0.85), +126 % (backlash1.5) | tune on the car only |
| 4 | encoder play operator 4 counts / gap traversal | 5–10 lines | −19 % (N) but +77 % (backlash1.5), +25 % (stick-slip) | needs a measured backlash |
| — | F1 (rate added to speed) | — | **mathematically equivalent to kd +2.3 (and kp +1.7)**, no new freedom | same ceiling as kd 18 |
| — | velocity-sign friction comp, dither, longer/period speed windows, hold-bias/preload, Kalman, LQR | — | 0 or worse in the model / not physically applicable | — |

## Smooth deadband / friction compensation: why a hard step makes limit cycles, and which smooth variant is standard

### Takeaway
A hard ±deadband step is a relay hidden inside a linear controller. It cancels the plant's dead zone only when its size exactly matches the real Coulomb/stiction level. Any mismatch leaves either a net relay (over-compensation) or a net dead zone (under-compensation), and both give a small self-sustained oscillation in a loop with lag. Smoothing (tanh or a ramp) is the standard fix for chattering in the dead-zone-inverse literature. On this car, though, the model says the shape effect depends strongly on the plant, because backlash, not friction, dominates the jitter.

### Cited Findings
- Vasudevan, Dollar & Morrell use exactly the firmware's law, V = V_uc + V_fc·sign(V_uc), on a wheeled balancing robot. They state that "either under or overestimation of this parameter will lead to limit cycles". Their diagnostic: under-estimation makes V×wheel-speed and V×pitch-rate products predominantly one-signed, while over-estimation makes them cycle symmetrically about zero. An adaptive V_fc cut limit cycles "from 220 degrees in wheel angle and 15 degrees in pitch to 9.9 degrees and 1.3 degrees" — [Vasudevan et al., ASME DSCC2013-3843](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf) (quoted from the earlier project notes in `../Cấu hình tốt nhất và bộ lọc/control_optimization.md`).
- "Even if gains are chosen to be LQR stable, the robot exhibits limit cycling in both the wheel position and pendulum angular position. Friction and other non-linearities in the drive train contribute to this limit cycle." — [Vasudevan et al. 2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf) (via earlier notes).
- Relay-based Coulomb-friction compensation (Ruderman & Fridman 2022):
  - Convergence needs relay gain γ > Cf, and the time-optimal ratio is γ/Cf ≈ 1.119.
  - When actuator dynamics raise the relative degree, the relay causes "harmonic oscillations of the output around equilibrium". The describing-function amplitude is A₁ = (4/π)|G(jω̄)|√(γ²+Cf²).
  - A larger γ (over-compensation) shifts the oscillation to lower frequency and larger amplitude.
  - Adding integral action does not remove the problem.
  - [Ruderman & Fridman, arXiv 2205.09352](https://ar5iv.arxiv.org/html/2205.09352)
- The 1994 friction survey (Armstrong-Hélouvry, Dupont, Canudas de Wit) catalogues model-based (fixed/adaptive feedforward) and non-model compensators (stiff PD, integral, dither, impulsive, dual-mode) — [scilit summary](https://scilit.net/publications/865b7c513fe4c84be37df6e899262950). The limit-cycle stability of dither analyses requires accurate friction models — [BU TAC 2002 paper](https://www.bu.edu/biorobotics/publications/02_TAC_friction.pdf) (search summary, not read in full). Over-compensation limit cycles under Coulomb-based compensation are examined with describing functions in [NTUA IROS 2002](https://nereus.mech.ntua.gr/Documents/pdf_ps/iros02.pdf) (search summary only; the PDF did not load).
- Describing-function analysis does not apply when the system sticks, because the velocity is zero over finite intervals — [Lund (Olsson/Åström) report](https://lup.lub.lu.se/search/files/4768278/8840259.pdf) (search summary).
- The dead-zone inverse (Tao & Kokotović 1994) is discontinuous. Smooth inverses were introduced to avoid the chattering that the non-smooth inverse causes. A later PMSM application reported that the smooth inverse "effectively avoids the chattering" — search summary of [Zhou, Wen & Zhang 2006 (IEEE TAC note)](https://personal.ntu.edu.sg/ecywen/IEEE/deadzone.pdf) and related papers. The PDF returned 404, so the formula is unverified.
- A 2022 passivity-based controller uses a tanh dead-zone inverse u_dz = −G⁻¹(K_Z Σ eᵢ tanh(μᵢ q̃ᵢ) + β). "Selecting μᵢ >> 0 improves the approximation", but a steeper slope or an over-estimated dead-zone width causes transient overshoot/oscillation — [Chan-Zheng, Borja & Scherpen, arXiv 2211.01822](https://ar5iv.labs.arxiv.org/html/2211.01822).
- The sign-of-velocity friction term is ambiguous at v = 0, where sign = 0 but break-away must still be overcome — adaptive friction compensation paper ([typeset.io copy](https://typeset.io/pdf/adaptive-friction-compensation-a-globally-stable-approach-4933pk26cm.pdf), search summary).
- Chinese 平衡小车 practice treats deadband compensation as a fixed module in the motor-output stage (PWM output + 死区补偿) next to the upright/speed/turn loops — [cnblogs 两轮平衡车PID闭环控制系统](https://www.cnblogs.com/yu99999come/p/20143444) (search summary).
- Earlier project simulation at the *old* gains (kd 14, kv 0.0022; `out_comp_B.txt`): tanh w150 gave −21 % p-p, linear ramps −1 to −3 %, db 80 −19 %, db 50 +25 %.

### Inferences
- **Mechanism on this car.** The firmware step has two effects:
  - **Relay.** It contains a relay of size D = 100 duty. Its describing-function gain 4D/(πA) grows without bound as the amplitude A → 0, so a small-amplitude intersection with the loop's −1/G locus always exists unless the plant's own dead zone cancels it. `out_diag_N.txt` shows this directly: removing friction while keeping db 100 raises pitch sd from 0.35° to **1.11°**, a pure over-compensation relay cycle.
  - **Backlash dominates.** With backlash the motor-side Coulomb friction is roughly matched, but the gap remains. Removing backlash alone drops sd from 0.35° to **0.07°**.
- **Smooth shapes at the current gains** (4 seeds, `out_seeds_*.txt`):
  - The shapes change the *local small-signal gain*: 1 + D/w for |u| ≪ w, so a ramp of 200 gives 1.5× near zero. That acts like a gain schedule, which explains the sign flip between plants. They help when the plant is "strong" (gain1.15: ramp200 −43 %, tanh150 −42 %). They hurt when it is weak or the gap is small (gain0.85: +50–58 %; backlash1.5: +87 to +126 %).
  - Step db 80 behaves the same way: −28 % (N), −33 % (gain1.15), but +60 % (backlash1.5) and +30 % (gain0.85).
  - The earlier "tanh 150 −21 %" result does not carry over to kd 16: it gives −7 % on N.
  - **Conclusion:** deadband shaping is a cheap knob, but the model cannot predict its sign. Make it RAM-tunable and sweep it on the car, and only after changes 1–2.
- **Velocity-sign friction compensation** (sign from the wheel speed when |v| > threshold, else from the command) is *worse* on plant N: +5 % to +19 % for thresholds of 30–120 counts/s (`out_db_N.txt`, p-p metric). At standstill the measured wheel motion is mostly the backlash rattle, and sign(v) lags the command. The push therefore stays in the old direction just as the controller reverses, which delays the reversal. It is not recommended.
- **Dither** was already shown to do nothing in the earlier model (`out_comp_C.txt`). A 100 Hz square wave is filtered by the motor's mechanical time constant and cannot cross a geometric gap.
- **Implementation sketch for change 3** (default `db_w = 0` keeps the hard step). A linear ramp is cheaper than `tanhf` on the FPU-less Cortex-M3 and did as well or better in the model:
  ```c
  /* deadband compensation: db_w == 0 -> hard step (current); else linear ramp over |u| < db_w */
  if (p->db_w > 0.0f) u += (float)p->deadband * clampf(u / p->db_w, 1.0f);
  else { if (u >= 1.0f) u += (float)p->deadband; if (u <= -1.0f) u -= (float)p->deadband; }
  ```
  Test plan: run `db_w` 0 → 100 → 200 at the otherwise best set, one run each, and compare pitch sd, sign flips/s and drift. Stop if sd rises more than 15 % or a slow ~1 s sway appears. Also do an offline Vasudevan check on existing logs (`duty` and `dl+dr` are logged): are the duty×wheel-speed products one-signed (under-compensated) or symmetric (over-compensated)? That tells whether to move `deadband` down or up before shaping.
- **Adaptive deadband (Vasudevan).** Increment `deadband` while the power products are one-signed, and decrement it when they are symmetric, averaged over 5–15 oscillation cycles. This is the published self-tuning fix. It is only ~15 lines, but it is not simulated here and backlash, not friction, dominates. It is low priority.

### Gaps
- Not read in full: the Zhou-Wen-Zhang smooth-inverse paper (404) and the NTUA over-compensation paper (PDF did not load). Their exact formulas and guidelines are unverified.
- No source compared tanh and linear ramp shapes on a balancing robot specifically.
- The real car's Coulomb level and backlash are unmeasured, so which plant variant is "right", and hence the sign of the shaping effect, is unknown.

## Backlash compensation in balancing robots / inverted pendulums

### Takeaway
In this model, backlash is the dominant cause of the jitter. No feed-forward can remove it at a standstill because the drive torque must reverse. Published balancing-robot fixes are hybrid "gap traversal" (Durdevic & Yang) and adaptive friction compensation (Vasudevan). Measurement-side play operators help only when the play width is below the true half-gap. Hold-bias and left/right preload are not applicable to a two-wheel balancer.

### Cited Findings
- On a two-wheeled balancer with 1:18 gearmotors (backlash 1.3° gear side, 22° motor side), standard LQR showed "violent oscillations" up to 0.4 rad p-p, and PID gave "a lot of oscillations around 35 Hz… mainly due to the backlash effect" — [Durdevic & Yang, IEEE SSRR 2013](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf) (via earlier notes).
- Durdevic & Yang's hybrid controller runs LQR in contact mode and, after a direction change, u = Kp·b(t) with b the remaining gap and Kp = u_max/b_max. It is weighted by tilt angle because it "interrupted the linear controller" at larger tilts. Result: oscillation was halved, from 0.4 to 0.2 rad — [Durdevic & Yang 2013](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf) (via earlier notes).
- Backlash chattering "limits the maximum achievable stable gain" — [Vasudevan & Dollar, JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf) (via earlier notes).
- Builder reports: a balancer that "oscillates a lot… due to gearmotor shaft backlash", and ≈3° of backlash on a 26:1 gearbox — [Pololu forum 14530](https://forum.pololu.com/t/dc-gearmotor-selection-for-balancing-robot/14530). A Balboa stopped balancing until the gear train was changed — [Pololu forum 18458](https://forum.pololu.com/t/balboa-not-balancing-with-75-1-motors/18458) (via earlier notes).
- Backlash preload in a low-cost robot uses an opposing "backlash bias" between **two motors on the same joint**, plus dither for stiction — [AhaRobot, arXiv 2503.10070](https://arxiv.org/pdf/2503.10070) (search summary in earlier notes).
- Sinusoidal dither quenched a limit cycle in a DC servo with dead zone and backlash — [Tung & Chen 1993](https://www.doi.org/10.1007/BF01968359) (abstract only, via earlier notes).
- Earlier project model (`out_comp_C.txt`, old gains):
  - Gap traversal (9 counts, kick 400) gave −22 % p-p but +47 % duty and a faster cycle. It is very kick-sensitive: kick 1000 gave +32 %.
  - A play operator of 4 counts gave −22 % p-p and −32 % duty. At 8 and 12 counts it was worse.
- This note's model at the current gains (`out_seeds_*.txt`), play operator 4 counts: −19 % (N), −18 % (backlash5), −9 % (gain1.15), −4 % (gain0.85), **+77 % (backlash1.5)**, **+25 % (stick-slip)**.
- Diagnostic (`out_diag_N.txt`), pitch sd: baseline 0.351°; no backlash 0.072°; ideal encoder 0.366°; no sensor noise 0.356°.

### Inferences
- **Hold-bias torque is not possible at standstill.** A constant net wheel torque on a wheeled inverted pendulum means constant acceleration, so the mean torque must be ~0 and the gears must reverse.
- **Opposing left/right preload is not applicable.** The two wheels are separate outputs, so opposite torques produce a yaw moment and the car spins. The AhaRobot preload works only because both motors drive *one* joint.
- **Gap traversal** trades amplitude for frequency and duty here. Durdevic's 2× was against a 0.4 rad, 35 Hz baseline, far worse than ±0.7° on this car.
- **The play operator** removes the encoder rattle from the speed path, which acts as positive feedback through Kv_tot > kff. It is safe only when the width is below the true half-gap.
- **Next steps before any backlash-specific code:**
  1. Measure the gap. With the wheels up, do a slow duty reversal and log the encoder counts that pass before the wheel moves (from the earlier notes' Gaps).
  2. Fix it mechanically (lower-backlash gearbox, shimmed mesh). That is the only root-cause remedy. The earlier model's jitter scaled ~linearly with backlash: 1.5° gap → 0.83° p-p, 5° gap → 3.24° p-p.
- **Play-operator sketch** (default `play_cnt = 0` = off). Here `pos` is the mean of the left and right counts, and `b->pl` / `b->pl_prev` are new state:
  ```c
  if (p->play_cnt > 0) {  /* backlash inverse on the measurement: only the edges of the gap move pl */
    float pm = b->pos;  b->pl = pm - clampf(pm - b->pl, p->play_cnt);
    v = (b->pl - b->pl_prev) / BAL_DT_S;  b->pl_prev = b->pl;
  }
  ```
  Test it only after the backlash is measured: set `play_cnt` to about ¼ of the measured gap (≤ 4 counts), and revert if a 0.6–1 s sway appears.

### Gaps
- No published standstill-jitter numbers for small geared-DC balance cars with backlash compensation were found, only Durdevic (hybrid) and Vasudevan (adaptive friction).
- The AhaRobot and Tung & Chen findings come from search summaries.

## Derivative / rate path (D-filter cutoff, raw gyro vs filtered, 6–10 Hz chatter) and the F1 ground-speed correction

### Takeaway
F1 is not a new lever. Added to the speed loop, it is algebraically the same as raising kd by kp·kv·5.69 ≈ 2.3 (and kp by kp·ki·5.69 ≈ 1.7), and the model confirms the identity. The most promising cheap change in the model is instead to **remove the 25 Hz software D filter** (RATE_ALPHA 0.44 → 1.0). The discrete IIR adds ~6.4 ms of delay on top of the MPU DLPF, and its removal cut pitch sd by 15–43 % on 5 of 6 plants.

### Cited Findings
- MPU-60x0 DLPF_CFG = 3 gives gyro bandwidth 42 Hz, and the gyro output rate is 1 kHz with the DLPF on — [MPU-6000 Register Map](https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf). The firmware sets `REG_CONFIG 0x03` ("DLPF: accel 44 Hz, gyro 42 Hz") and SMPLRT_DIV 4 for 200 Hz (`Src/mpu6050.c` lines 29–30).
- Gyro noise is 0.05 °/s rms at a 100 Hz DLPF — [MPU6050 datasheet Rev 3.1](https://cdn.sparkfun.com/datasheets/Components/General%20IC/PS-MPU-6000A.pdf) (via earlier notes `sensor_fusion_filtering.md`). At kd 16 that is 0.8 duty rms, negligible against a deadband of 100.
- Pololu Balboa's balancer applies **no software gyro filter**: `angleRate = (imu.g.y - gYZero) / 29;`. It has no deadband/friction compensation, and its output integrates `motorSpeed += (ANGLE_RESPONSE*risingAngleOffset + DISTANCE_RESPONSE*(distL+distR) + SPEED_RESPONSE*(speedL+speedR))/100/GEAR_RATIO` — [Balboa32U4 Balancer example](https://raw.githubusercontent.com/pololu/balboa-32u4-arduino-library/master/examples/Balancer/Balance.cpp).
- B-ROBOT EVO2 adds the body pitch rate to the wheel-relative speed: `estimated_speed = -actual_robot_speed + angular_velocity`, filtered 0.9/0.1 at 100 Hz — [B-ROBOT_EVO2 source](https://raw.githubusercontent.com/jjrobots/B-ROBOT_EVO2/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino) (via earlier notes).
- ArduPilot balance-bot tuning: "very high D very fast wobble; low D also causes wobbling" — [ArduPilot Rover docs](https://ardupilot.org/rover/docs/balance_bot-tuning.html) (via earlier notes).
- Earlier project LQR study: every LQR solution on the refit model needs kd ≥ 42 and reaches the same ~1.0° p-p as kd 18, at the cost of 12–14 Hz chatter at ±1400–1900 duty (`../Cấu hình tốt nhất và bộ lọc/control_optimization.md` Q1, `out_lqr_kp200.txt`).

### Inferences
- **F1 equivalence (derivation).** Let the speed loop use the ground speed v_g = v + c·rate_f with c = 2050/360 = 5.69 counts per degree.
  - Then sp_off = −kv·v − kv·c·rate_f − ki·travel − ki·c·∫rate, and err = e0 − sp_off.
  - So u gains a term kp·kv·c·rate_f = 200·0.002·5.69 = **2.28·rate_f**, i.e. kd → 18.3.
  - It also gains kp·ki·c·pitch = **1.7·pitch**, i.e. kp → 201.7.
  - If F1 is also fed to the kff term, add kff·c = **4.55** to kd, giving ≈ 20.8. That path is wrong anyway, because back-EMF depends on rotor speed *relative to the body*, which is exactly what the encoder measures.
- **Model confirmation** (`out_path_N.txt`, p-p, and `out_seeds_*.txt`, sd):
  - F1 5.69 at kd 16 gives 1.03° p-p, T 0.22 s. Plain kd 18.3 gives 1.05°, 0.23 s.
  - F1 5.69 with kd reduced to 13.7 gives 0.359° sd. The baseline gives 0.352°. The two match on all 6 plants within ±2 %.
  - **Conclusion:** drop F1. Its only effect is the kd raise that the car already rejects at kd 18 (8 Hz chatter). B-ROBOT's correction matters there because it uses steppers and a different loop structure, not because it adds freedom.
- **The D filter's hidden delay.** A first-order IIR y += α(x − y) has a low-frequency group delay of (1−α)/α samples. At α = 0.44 that is 1.27 samples ≈ **6.4 ms**, on top of the DLPF's few ms.
- **RATE_ALPHA sweep** (`out_rate_*.txt`, 4 seeds): the effect is monotonic.

  | α | Plant N sd | gain1.15 sd |
  |---|---|---|
  | 0.32 | 0.368 | 0.481 |
  | 0.44 | 0.348 | 0.455 |
  | 0.56 | 0.356 | 0.440 |
  | 0.70 | 0.342 | 0.426 |
  | 0.80 | 0.300 | 0.419 |
  | 0.90 | 0.277 | 0.323 |
  | 1.0 | **0.259** | **0.308** |

  α = 1.0 gives −26 % (N), −43 % (gain1.15), −16 % (backlash5), −15 % (gain0.85), −21 % (backlash1.5) and +2 % (stick-slip). A cutoff of 40 Hz (α 0.56) is *not* enough; the gain comes from removing nearly all of the delay.
- **The 8 Hz chatter at kd 18 on the real car** is not reproduced by the model, which predicts a 4 Hz cycle. There are two hypotheses, and raw rate separates them:
  - (a) Phase lag in the D path (25 Hz IIR + DLPF + motor electrical): raw rate *removes* lag, so chatter should drop and the kd ceiling may rise.
  - (b) Vibration or structural pickup at 6–10 Hz: raw rate passes a bit more of it (the 25 Hz filter attenuates 8 Hz by only ~5 %, so the difference is small).
  - In either case the noise penalty is small, because sensor noise × kd < 1 duty.
- **Implementation sketch for change 1** (default 0.44 = today):
  ```c
  b->rate_f += p->rate_alpha * (rate_dps - b->rate_f);  /* 0.44 = 25 Hz (old); 1.0 = raw gyro, MPU DLPF 42 Hz only */
  ```
  Test plan:
  1. Run 1: rate_alpha 1.0, everything else at the best set. Log pitch sd, the share of 6–10 Hz energy in duty, and flips/s. Expect sd 0.3–0.4° if the model transfers.
  2. If 6–10 Hz exceeds ~15 % or there is audible buzz, try 0.7, then revert to 0.44.
  3. If it is clean, try kd 17 at rate_alpha 1.0. If the chatter was lag-driven, kd 17–18 may now be tolerated.

### Gaps
- The source of the real 8 Hz chatter is unknown (lag vs structural vibration). A short wheels-up or hand-held log of raw gyro at 200 Hz with motors running would show whether there is mechanical content at 6–10 Hz.
- No published balancing-robot study of D-filter cutoff vs limit-cycle amplitude was found. Balboa's unfiltered gyro is one practitioner data point.

## Speed estimation at low speed with quantized encoders (period-based, longer windows)

### Takeaway
In the model, encoder quantization and sensor noise contribute nothing measurable to the jitter. An ideal unquantized encoder gives 0.366° sd vs 0.351° for the baseline. Period-based (T/M-T) measurement or longer windows therefore have no expected benefit, and moving-average windows make the jitter *worse* through added lag. The one speed-path change that helps is more low-pass (SPEED_ALPHA 0.1), which works as damping and anti-rattle, not as a better estimate.

### Cited Findings
- M-method (count in a fixed window) degrades at low speed through position quantization. The T-method (edge period) is accurate at low speed, and M/T is "widely used" but suffers delay and missing pulses near zero speed — [Electronics 2019, 8(3):361](https://mdpi.com/2079-9292/8/3/361); [UCC thesis](https://cora.ucc.ie/bitstreams/4f10a085-f75d-4b41-86fa-8d431d4dfe69/download) (via earlier notes, search excerpts).
- B-ROBOT EVO2 uses a 0.9/0.1 IIR at 100 Hz (τ ≈ 95 ms) on its speed estimate — [B-ROBOT_EVO2 source](https://raw.githubusercontent.com/jjrobots/B-ROBOT_EVO2/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino) (via earlier notes). The current firmware's SPEED_ALPHA 0.2 at 200 Hz is τ ≈ 20 ms; 0.1 gives τ ≈ 48 ms.
- This note's model (`out_diag_N.txt`, `out_path_N.txt`, `out_seeds_*.txt`, `out_combo2_*.txt`):
  - ideal encoder: 0.366° vs 0.351° baseline sd; no sensor noise: 0.356°
  - moving-average speed over 4 ticks (+IIR 0.2): +10 % p-p; over 8 ticks (no IIR): +17 % p-p
  - SPEED_ALPHA 0.1: −17 % (N), −50 % (gain1.15), −21 % (backlash5), −19 % (gain0.85), −12 % (backlash1.5), +18 % (stick-slip)

### Inferences
- **Quantum size.** One count per 5 ms per wheel is 200 counts/s, or 100 counts/s for the two-wheel mean. After the α 0.2 IIR, one quantum moves kff·speed by 16 duty and sp_off by 0.04° (≈ 8 duty through kp). Both are small next to the ±600 duty swing, consistent with the diagnostic.
- **Why α 0.1 helps.** The jitter's wheel motion is largely rotor rattle inside the gap, and it re-enters the loop through kff·speed and kv·speed. A lower α attenuates that rattle at 3 Hz and above while barely changing the slow speed loop. Earlier model runs and this one agree.
- **Implementation sketch for change 2** (default 0.2):
  ```c
  b->speed += p->speed_alpha * (v - b->speed);  /* 0.2 = old; 0.1 = more rattle rejection */
  ```
  Test plan: one run at speed_alpha 0.1. Pass: sd down ≥ 15 % and flips/s down. Fail: a slow 0.5–1 s sway, or drift above ~2 cm per 10 s. Then run the combination with rate_alpha 1.0. Model: −44 % on N, −58 % gain1.15, −50 % backlash5, −22 % gain0.85, 0 % backlash1.5, **+21 % on the stick-slip-only plant**, so the combination is a bet that backlash, not stiction, dominates.
- If the car later needs a smooth *speed command* (driving), an M/T estimator would matter then, but not for standstill jitter.

### Gaps
- The model's encoder rattle depends on the assumed backlash and rotor inertia (Jr 6e-4), which are unmeasured. If the real car is closer to "stick-slip, no backlash", SPEED_ALPHA 0.1 is predicted to *hurt* (+18 %).
- Period-based measurement was not simulated directly; the conclusion rests on the "ideal encoder" ceiling run.

## LQR / full-state / loop-shaping guidance; cascade vs single loop

### Takeaway
The current controller is already a full-state feedback law on (pitch, rate, speed, travel), i.e. LQR-structured. Earlier project LQR work found that every LQR solution needs kd ≥ 42 and only matches kd 18 in jitter, with 12–14 Hz chatter. In this model, adding damping without amplifying noise comes from **removing phase lag** (D-filter delay) and **filtering the rattle-carrying speed path**, not from a new design method. Cascade (speed-PI → pitch setpoint) and the single loop are equivalent for linear gains, and the firmware's sp_off structure is already the cascade form.

### Cited Findings
- Earlier project LQR study (`../Cấu hình tốt nhất và bộ lọc/control_optimization.md` Q1):
  - The minimum-energy LQR is already kp ≈ 306, kd ≈ 42, Kv_tot ≈ 1.6.
  - LQR sets at kp 320–410 / kd 43–52 reach ~1.0–1.1° p-p in the backlash model, the same as kd 18, with 3–4× the duty swing.
  - "LQR's direction is more damping."
- "Even if gains are chosen to be LQR stable, the robot exhibits limit cycling…" — [Vasudevan et al. 2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf).
- SimpleFOC's balancer uses a velocity-PI → pitch-setpoint cascade, which "keeps the balancer still even when the zero angle has an offset" — [simplefoc/Arduino-FOC-balancer](https://github.com/simplefoc/Arduino-FOC-balancer) (via earlier notes). SimpleFOC uses direct-drive gimbal BLDCs, i.e. no gear backlash.
- Chinese 平衡小车 practice: upright (PD) loop first with the speed loop off, then the speed loop; "slowly swinging back and forth in place means the speed loop is about right" — [2048ai](https://2048ai.net/681da907a5baf817cf49f166.html), [cnblogs](https://www.cnblogs.com/yu99999come/p/20143444) (via earlier notes).
- Earlier linear margins: the current-type set has ζ ≈ 0.29 (kd 16, Kv 1.24), and kd 18 / Kv 1.16 gives ζ ≈ 0.5 (`out_lin_combo.txt`).

### Inferences
- **Loop shaping on this car.** The kd ceiling (8 Hz chatter) bounds damping through more D gain. The cheaper axis is removing the ~6.4 ms IIR delay in the D path, which adds phase margin at the 3 Hz jitter band without raising high-frequency gain beyond what the 42 Hz DLPF already allows.
  - On the speed side, more filtering (α 0.1) lowers how much backlash rattle re-enters.
  - Both are one-line RAM coefficients.
- **A Kalman/observer or LQR redesign is not justified** for standstill jitter. The diagnostic shows sensor noise and quantization are not the drivers; backlash is.
- **Cascade vs single loop.** sp_off = −(kv·speed + ki·travel) feeding err is the cascade form (outer speed-PI sets the pitch reference), so switching structure changes nothing for linear gains.
- **Balboa-style integrated output.** Balboa's `motorSpeed +=` form makes the output a *rate*, which inherently smooths the command. It is a different tuning family and was not evaluated here.

### Gaps
- Not simulated: Balboa-style incremental output, sliding-mode or ADRC alternatives. No source showed them beating a well-damped PD + speed-PI on backlash jitter.

## Open-source balance robots and papers that addressed standstill jitter

### Takeaway
Hobby and open-source firmwares mostly *avoid* the problem through hardware: steppers (B-ROBOT), direct-drive gimbal BLDC (SimpleFOC), or tight gear trains (Pololu advice). The only published geared-DC balancing-robot remedies found are Durdevic & Yang's hybrid gap traversal (2× reduction against a bad baseline) and Vasudevan's adaptive Coulomb compensation (~10× reduction against a very bad baseline). Common Chinese STM32 balance-car code uses a fixed ±deadband added to PWM, the same as this firmware.

### Cited Findings
- Pololu Balboa (geared DC, Arduino): unfiltered gyro, integrated `motorSpeed` output, no deadband/friction compensation, and drive command subtracted from distance/speed — [Balboa Balance.cpp](https://raw.githubusercontent.com/pololu/balboa-32u4-arduino-library/master/examples/Balancer/Balance.cpp).
- Pololu forum advice and anecdotes: gearbox backlash causes balancing oscillation, and Tamiya 72102 gearmotors worked well — [Pololu forum 14530](https://forum.pololu.com/t/dc-gearmotor-selection-for-balancing-robot/14530).
- B-ROBOT EVO2 (steppers, no gear backlash): complementary filter, speed estimate corrected by pitch rate, 0.9/0.1 speed filter at 100 Hz — [B-ROBOT_EVO2](https://raw.githubusercontent.com/jjrobots/B-ROBOT_EVO2/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino).
- SimpleFOC balancer (gimbal BLDC): velocity-PI cascade — [Arduino-FOC-balancer](https://github.com/simplefoc/Arduino-FOC-balancer).
- Chinese two-wheel balance-car architecture: "PWM output control + dead-zone compensation" module — [cnblogs](https://www.cnblogs.com/yu99999come/p/20143444) (search summary). A DFRobot case fixed visible standing jitter with a complementary filter + PID retune — [DFRobot article 351450](https://mc.dfrobot.com.cn/article-351450.html) (search summary).
- Durdevic & Yang 2013 (hybrid backlash mode, 0.4 → 0.2 rad) and Vasudevan et al. 2013 (adaptive V_fc, 15° → 1.3° pitch) — links above.
- EduBal is an open balancing-robot teaching platform — [arXiv 2005.09304](https://arxiv.org/pdf/2005.09304) (search hit only, not read).

### Inferences
- No open-source geared-DC firmware found uses smooth deadband shaping, velocity-sign friction compensation or play operators. Practice relies on a ±deadband plus PD/speed-loop retuning, or on better hardware.
- **Recommended test sequence on the car** (one change per run, each as a RAM coefficient defaulting to today; follow the "verify before arm" routine of checking reset_flags and bal_p, because a power-on reset reverts RAM params):
  1. `rate_alpha` 1.0
  2. `speed_alpha` 0.1
  3. both together
  4. if still above ~0.3° sd, a `db_w` sweep 100/200
  5. then measure backlash, and only then try the play operator / gap traversal or a mechanical fix
- Drop: F1, velocity-sign compensation, dither, period/MA speed estimators, hold-bias/preload, Kalman, LQR.

### Gaps
- No source was found that reports standstill pitch sd for a geared-DC hobby balancer with and without a specific compensation, so there is no external benchmark for "good" on this class of car.
- The Chinese tutorial claims come from search summaries, not primary code.
