# What drives the ~0.33 s standstill jitter (log analysis of runs 42a-59)

Scope: analysis of the existing logs only. Nothing was run on the board and no Src/ file was edited. The firmware state was replayed exactly from each log, so `rate_f`, speed, travel, sp_off and err are known at every 5 ms tick ([jitter_common.py](jitter_common.py)). The replayed sp_off matches the logged sp_off to 0.00 deg in r54-r59, and the recovered rate_f has corr 0.93-0.95 with d(pitch)/dt ([out_jitter_common_selfcheck.txt](out_jitter_common_selfcheck.txt)).

Scripts and their outputs, all in this folder:
- [jitter_analysis.py](jitter_analysis.py) → [out_jitter_analysis.txt](out_jitter_analysis.txt): per-run table, duty decomposition, phase-folded cycle, events at duty flips, calm windows, session trend.
- [jitter_backlash.py](jitter_backlash.py) → [out_jitter_backlash.txt](out_jitter_backlash.txt): checks whether the drivetrain behaves as rigid, using the angular-momentum balance.
- [jitter_extra.py](jitter_extra.py) → [out_jitter_extra.txt](out_jitter_extra.txt): origin of the 6-10 Hz band, short flips, body "kicks", what grows the duty before a kick, drive gain.
- [jitter_model.py](jitter_model.py) → [out_jitter_df.txt](out_jitter_df.txt) (linear loop + relay, describing function), [out_jitter_nl.txt](out_jitter_nl.txt) and [out_jitter_nl2.txt](out_jitter_nl2.txt) (nonlinear plant N: ablations and parameter sweeps).
- [jitter_simcheck.py](jitter_simcheck.py) → [out_jitter_simcheck.txt](out_jitter_simcheck.txt): the same rigidity test run on simulated data.

**One-paragraph answer.** The jitter is a limit cycle driven by **gear backlash, made worse by the speed feedback**. The speed feedback reads the motor-side encoder, which turns freely inside the gear play. It is not mainly a limit cycle of the ±deadband relay, and not stick-slip.

Each half-cycle (~0.16 s) runs the same way:
1. u crosses zero and the duty steps through ±100 (exactly 2 flips per cycle in 68-93 % of cycles).
2. About 15-20 ms later the motor reverses.
3. For the next ~70-85 ms the duty climbs by +325..+550. 104-140 % of that rise comes from the speed terms (kff·speed − kp·sp_off). The pitch term adds only +34..+60, and the body barely accelerates.
4. Then the gear takes up and the body gets a **kick**: a rate jump of ~25 dps (median 24-28 dps) about 90-105 ms after the flip. The pitch overshoots, err reverses, and the cycle repeats.

The rigid-drivetrain momentum balance fails on every run. The wheel motion inferred from the body lags the encoder by 25-30 ms (R² 0.64-0.80 rises to 0.93-0.98 once the lag is allowed). The fitted play is 14-24 counts (2.5-4.2° at the wheel) as pure play, or 6-10 counts plus a 15-20 ms lag.

The calibrated nonlinear plant N (3° backlash) reproduces sd, period, duty rms and flip rate for the current gains. With the backlash removed the cycle disappears (sd 0.36 → 0.06 deg, 0 flips/s). With friction and deadband removed but backlash kept, the cycle stays at T 0.35 s.

In the model, the parameter change that helps most and holds across backlash 1.5/3/5° is **kd 18 + kff 0.7 (Kv_tot 1.10)**: pitch sd −15 to −34 %. A slower speed filter (speed_alpha 0.1) adds more (−46 %) but sits next to a runaway (0.05 falls). Deadband changes do not help.

## Q1. Relay (±deadband step), backlash, or Coulomb friction / stick-slip?

### Takeaway
Gear backlash is the necessary ingredient. The speed feedback (Kv_tot = kp·kv + kff = 1.2 duty per count/s), fed by the motor-side encoder, is what makes the motor run away inside the play and then hit the gear. The ±100 deadband step occurs once per half-cycle and shapes the duty waveform. Friction roughly cancels it, and neither alone produces the observed 0.30-0.37 s cycle.

### Cited Findings
**Duty flips are clean, one per half-cycle.**
- Cycles with exactly 2 flips: r54 16/19, r55 13/14, r56 13/19, r57 15/19, r58 17/21, r59 15/19. The other cycles have 4 or 6 flips. r56 also has 3 cycles with 0 flips (calm).
- 74-94 % of flips hold the new sign for ≥20 ms.
- Flip rate 6.6-7.9 /s at a period of 0.30-0.37 s, i.e. 2.1-2.6 flips per cycle — [out_jitter_analysis.txt §1, §3, §4](out_jitter_analysis.txt)

**Duty waveform around a flip** (event average, sign-normalised so the new sign is +):
- The duty jumps from about −105..−115 to +117..+125 (the ±deadband step through u = 0).
- It then ramps to +300..+690 over the next 70-80 ms.
- Phase-folded, the duty is strongly asymmetric: it peaks at the end of each half-cycle (−540..−660 in r54/r55/r57), not at the pitch extreme — [out_jitter_analysis.txt §3, §4](out_jitter_analysis.txt)

**The wheel lags the duty.**
- The first encoder count in the new direction comes a median 20 ms after the flip (p25/p75 15/25 ms) in all six runs.
- The event-averaged encoder speed crosses zero 10-15 ms after the flip — [out_jitter_analysis.txt §4](out_jitter_analysis.txt)

**Body response after a flip: quick dip, plateau, then a large kick.** Event-averaged pitch acceleration, after the flip:

| Time after flip | Body pitch acceleration |
|---|---|
| 10-25 ms | −250..−450 dps/s (prompt response) |
| ~40-70 ms | about 0 (plateau, even though the duty keeps rising) |
| 85-100 ms | −700..−1240 dps/s |

During the plateau, r54 shows +3..+25 dps/s at 45-60 ms while the duty climbs from 420 to 660, and r57 shows +51..+94 dps/s at 45-70 ms — [out_jitter_analysis.txt §4](out_jitter_analysis.txt)

**Kicks.**
- |d rate_f/dt| peaks above 600 dps/s with a rate change above 8 dps: 29-76 per run, i.e. 2-4 per cycle (both directions; some rebounds counted twice).
- Median rate jump 24.2-27.7 dps.
- Median time since the duty flip of the same drive sign: 90-105 ms.
- Median motor-side counts moved since the encoder last reversed: 17-24 counts (p25-p75 about 0-27).
- Encoder speed at the kick: 400-533 counts/s.
- corr(|jump|, encoder speed) = 0.37-0.86 — [out_jitter_extra.txt §C](out_jitter_extra.txt)
- A rigid point-mass estimate gives 6.7 dps per 100 counts/s of wheel speed, so 27-36 dps at 400-530 counts/s. That is the same size as the measured 24-28 dps (rough estimate, l = 0.085 m) — [out_jitter_extra.txt §C](out_jitter_extra.txt)

**What grows the duty between a held flip and the next kick** (medians over 28-63 intervals per run, 68-85 ms long):

| Run | Duty rise | Speed-feedback terms | Pitch term | Rate term | Speed share of the rise |
|---|---|---|---|---|---|
| r54 | +550 | +614 | +41 | −64 | 108 % |
| r56 | +325 | +329 | +60 | −44 | 104 % |
| r58 | +345 | +390 | +34 | −48 | 112 % |

Over r54-r59 the speed-feedback share ranges from 104 % to 140 %. The encoder moves only 7-12 counts in that interval, while the pitch moves +0.17..+0.30° further in the drive direction (this is the "dead time" expressed in pitch) — [out_jitter_extra.txt §E](out_jitter_extra.txt)

**The rigid drivetrain fails the momentum test.** Angular momentum about the axle gives α_w'' = 212·θ − 4.39·θ'' (rad; plant-N geometry; the motor torque cancels out of this balance).
- Wheel motion rebuilt from the body vs the encoder, at zero lag: corr 0.80-0.89, R² 0.64-0.80.
- Best fit is the encoder **leading** the body-derived wheel by 25-30 ms: corr 0.965-0.989, R² 0.93-0.98.
- Pure play fits a total gap of 14-24 counts (R² 0.875-0.975).
- Play plus lag fits a gap of 6-10 counts plus 15-20 ms (R² 0.94-0.99).
- The encoder-minus-dynamics residual grows with speed without saturating: about −13..−23 counts at −300..−2000 counts/s and +12..+20 counts at +300..+2000 counts/s.
- The result holds for l = 0.07-0.10 m. The lag depends only on phase, so errors in the model parameters change the scale, not the lag — [out_jitter_backlash.txt](out_jitter_backlash.txt)

**The same test on plant N:**

| Plant N variant | Zero-lag R² | Best delay | R² at best delay | Best play fit |
|---|---|---|---|---|
| 3° backlash | 0.48 | 40 ms | 0.905 | half-width 7 counts |
| No backlash | 0.78 | 5 ms | 0.78 | — |

So backlash produces exactly this "encoder leads body-derived wheel by tens of ms" signature, and a rigid drivetrain does not — [out_jitter_simcheck.txt](out_jitter_simcheck.txt)

**Phase at the jitter frequency (2.7-3.3 Hz), relative to pitch:**

| Signal | Phase vs pitch |
|---|---|
| Duty | lags 36-52° |
| Encoder speed | lags 58-71° |
| Ground speed (encoder + 5.69·pitch) | lags 47-62° |
| rate_f | leads 77-85° |

Std of each controller term in duty units (r54-r59):

| Term | Std |
|---|---|
| kd·rate_f | 149-231 |
| kff·speed | 146-271 |
| kp·err | 111-220 |

Source: [out_jitter_analysis.txt §2, §3](out_jitter_analysis.txt)

**Ablations in plant N** (current gains, fs 140 / fc 110, 3° backlash), pitch sd and period:

| Variant | Pitch sd (deg) | Period | Notes |
|---|---|---|---|
| Full plant N | 0.358 | 0.320 s | |
| No backlash | 0.062 | — | 0 flips/s |
| Backlash only (no friction, db 0) | 0.424 | 0.348 s | |
| Friction only (db 0, no backlash) | 0.259 | 0.727 s | slow wander, pos p-p 724 counts |
| Relay only (db 100, no friction, no backlash) | 1.084 | 0.50 s | |
| Linear + quantisation + noise | 0.015 | — | |

Source: [out_jitter_nl.txt](out_jitter_nl.txt)

**Historical cross-check (deadband and friction).** Earlier notes put the wheels-up friction at ~93 duty and on-ground breakaway at ~120-160 duty, so the 100-duty step roughly cancels friction. The Q3 deadband sweep is consistent with that: neither smaller nor larger steps help — [control_optimization.md](<../Cấu hình tốt nhất và bộ lọc/control_optimization.md>)

**Literature background.**
- A relay's describing function is N(A) = 4M/(πA). A limit cycle is predicted where the linear loop's transfer equals −1/N, i.e. where its phase crosses the critical value — [Describing function (Wikipedia)](https://en.wikipedia.org/wiki/Describing_function)
- Backlash-driven oscillation has been reported on a balancing robot with 1:18 gearmotors: Durdevic & Yang 2013, quoted in [control_optimization.md](<../Cấu hình tốt nhất và bộ lọc/control_optimization.md>) ([paper](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf)).

### Inferences
**Mechanism, in order:**
1. The duty flips. The motor reverses within 15-20 ms and the gear then crosses its play.
2. The encoder sits on the motor. While the motor is unloaded inside the play, its speed is fed straight back as positive feedback (Kv_tot 1.2 duty per count/s, larger than the 0.77 back-EMF damping). The motor and controller loop therefore runs away for ~70 ms: duty rises 300-550, almost all of it from the speed terms.
3. The gear takes up at 400-530 counts/s and kicks the body by ~25 dps.
4. The body overshoots by 0.6-1° and err reverses.

This explains several observations together:
- Why the period is ~0.3 s: about 0.16 s per half-cycle, made of 15-20 ms reversal, ~70 ms runaway and ~60 ms body response.
- Why duty lags pitch by 36-52° instead of leading it.
- Why lowering kv helped (r55 → r56/r58/r59).
- Why plant N needs the backlash.

**How to classify it:**
- *Relay limit cycle?* No. The ±100 step is present (one per half-cycle), but in plant N friction cancels it: removing the backlash with db 100 kept leaves sd 0.06. Relay-alone models also predict the wrong period (see Q3).
- *Coulomb friction / stick-slip?* Not the driver here: friction-only gives a slow 0.73 s wander. But static friction is what makes the calm windows possible (Q2).
- *Backlash?* Yes, and it is the necessary ingredient. Size: about 2.5-4 degrees of wheel rotation (14-24 counts, 1.4-2.4 mm at the ground) from the pure-play fit and from the 17-24 counts moved before each kick.
- *Dead time:* about 70-85 ms from the flip to the kick, of which 15-20 ms is motor reversal, worth 0.17-0.30° of extra pitch excursion. Expressed as an equivalent pure delay in the momentum test it is 25-30 ms (≈30° of phase at 3 Hz).

### Gaps
- There is no wheel-side (output-shaft) sensor. The play is inferred through a body-dynamics model (plant-N geometry, l uncertain to about ±20 %), not measured directly.
- Pure play and "play + compliance/lag" fit almost equally well, so the split between true gap and elastic compliance (tyres, gear-tooth bending) is not resolved.
- A static measurement would settle it. For example, hold the wheel, rock the motor shaft by hand, and count encoder counts.

## Q2. What distinguishes calm windows from jittery stretches?

### Takeaway
Calm windows are stretches where **the drive keeps one sign**, so the gear stays loaded on one flank and is never crossed. In those stretches the duty sits just above the deadband (|duty| 126-175), the wheels are held by static friction or roll slowly one way, and sp_off ≈ 0. A calm window ends when the pitch drifts far enough that u crosses zero. The same effect explains the low-jitter historical runs r45 and r48: they rolled steadily one way with a one-sided duty.

### Cited Findings
**r56 calm segments** (≥0.3 s with |duty| ≤ 250 and no sign flip): 2.0 s out of 7 s, at 2.02-2.90 s, 4.61-4.94 s and 6.45-7.23 s.

| r56 | Calm | Rest |
|---|---|---|
| Mean duty | −88 | −17 |
| Mean \|duty\| | 140 | 257 |
| Mean \|encoder speed\| | 21 counts/s | 188 counts/s |
| kd·rate_f sd | 44 | 174 |
| Pitch sd | 0.14° | 0.43° |
| sp_off | −0.006 | −0.040 |
| err | −0.09° | 0.00° |

- Encoder counts during the segments: −23, +12, −7.
- Every segment ended on a flip to ±101..±108, i.e. u crossing zero. The first segment ended after the pitch drifted +0.66° — [out_jitter_analysis.txt §6](out_jitter_analysis.txt)

**r55 after the push**, calm 6.50-7.33 s:
- Duty −175, constant sign.
- Speed −57 counts/s (slow steady backward roll), sp_off +0.18, err −0.11.
- kd·rate_f sd 24, against 176 in the rest of 6.2-8 s — [out_jitter_analysis.txt §6](out_jitter_analysis.txt)

**Runs r54, r55 (before the push), r57, r58 and r59** have no calm window of ≥0.3 s — [out_jitter_analysis.txt §6](out_jitter_analysis.txt)

**Historical runs with a one-sided duty:**

| Run | Gains | Duty > 0 | Mean duty | Rolling forward | sp_off | Flips/s | Pitch sd | Period |
|---|---|---|---|---|---|---|---|---|
| r48 | kd14, ki .0005 | 100 % of samples | +220 | 118 counts/s | −0.53 | 0.1 | 0.29 | — |
| r45 | kd18, sp 1.3 | 91 % | +248 | 193 counts/s | −0.42 | 2.0 | 0.39 | 0.78 s |

Sources: [out_jitter_analysis.txt §1](out_jitter_analysis.txt), [out_jitter_extra.txt §F](out_jitter_extra.txt)

**6-10 Hz content drops in calm stretches:**

| | Calm | Rest |
|---|---|---|
| r56, 6-10 Hz pitch sd | 0.076° | 0.145° |
| r55 after push, 6-10 Hz pitch sd | 0.028° | 0.117° |

Source: [out_jitter_extra.txt §A](out_jitter_extra.txt)

### Inferences
- Calm is not caused by a better gain set. It happens when the operating point gives a steady drive bias of about ±130-250 duty. That keeps the gear preloaded and the wheels below or near breakaway (on the ground breakaway is ~120-160 duty), so there is no crossing of the gear play and no runaway.
- The price is either a slow roll (r45, r48, r55 after the push: 57-193 counts/s ≈ 0.6-1.9 cm/s) or a slowly growing pitch error that eventually forces a flip (r56).
- This supports the backlash mechanism of Q1 independently of the model.
- It also suggests an algorithm direction. Any scheme that avoids reversing the drive for small corrections (keeping the gear preloaded) should suppress the jitter. Examples are a deliberate small drive bias with the ki loop absorbing the drift, or a reversal "gap-traversal" strategy. Neither was simulated here beyond what is listed in Q3.

### Gaps
- Only 4 calm segments exist in r54-r59 (3 in r56, 1 in r55), so the calm-vs-rest statistics rest on about 2.8 s of data.
- Whether a deliberate drive bias can be held without the ki/travel loop dragging the car around was not tested.

## Q3. Scaling with kd / kv, model fit, and predicted effect of deadband, kd, kp and kff

### Takeaway
A linear loop plus relay (describing function) gets the period roughly right only without any extra delay (0.367 s). Its amplitude scales linearly with the deadband, which plant N contradicts. With a realistic 15-30 ms delay it predicts 0.48-0.64 s, which is wrong. The nonlinear plant N (3° backlash, friction 140/110, db 100) reproduces the data's period and the run ranking, but its pitch sd comes out 20-40 % lower. It predicts:
- Deadband: no gain from changing it. db 50 is +25 % sd, db 130 is +35 %. db 70 gives −15 % but doubles the drift and is worse when combined with other changes.
- kd 17 / 18 / 20: −18 / −24 / −29 %.
- kp 170: −23 %; kp 230: +20 %.
- kff 0.7: −25 %; kff 0.6: −32 % but worse on 1.5° backlash and close to wander; kff 0.9 / 1.0: +32 / +100 %.

The most robust single recommendation is **kd 18 + kff 0.7** (−31 % / −15 % / −34 % on backlash 3 / 1.5 / 5°).

### Cited Findings
**Data scaling** (pitch sd over 1-8 s, period, duty rms):

| Run | Gains | Pitch sd | Period | Duty rms |
|---|---|---|---|---|
| r54 | kd14 kv.0022 | 0.80 | 0.368 | 408 |
| r55 | kd16 kv.0022 | 0.61 | 0.300 | 369 |
| r56 / r58 / r59 | kd16 kv.0020 | 0.38 / 0.43 / 0.50 (mean 0.44, scatter ±0.06) | 0.30-0.33 | 261-323 |
| r57 | kd16 kv.0018 | 0.56 | 0.350 | 365 |

- Older runs with kv .0022 and kff .8: kd18 r45/r46 sd 0.39/0.40, against kd14 r47/r49/r50/r51 sd 0.70-0.78. r48 is the exception (0.29, a one-sided-duty run, see Q2) — [out_jitter_analysis.txt §1](out_jitter_analysis.txt)
- r46 (kd18) had 11.9 flips/s and a 6-10 Hz pitch sd of 0.268, against 0.12-0.17 elsewhere — [out_jitter_analysis.txt §1](out_jitter_analysis.txt)

**Plant N against the data:**

| Gain set | Data sd / period | Plant N sd / period |
|---|---|---|
| CURRENT (kd16 kv.0020) | 0.44 (mean) / 0.30-0.33 s | 0.358 / 0.320 s |
| r54 (kd14 kv.0022) | 0.80 / 0.368 s | 0.500 / 0.364 s |
| r55 (kd16 kv.0022) | 0.61 / 0.300 s | 0.401 / 0.333 s |
| r57 (kv.0018) | 0.56 / 0.35 s | 0.299 / 0.276 s |

For CURRENT, plant N also gives duty rms 272 and 5.9 flips/s, against 261-323 and 6.6-7.9 in the data. Seed-to-seed scatter in the model is ≤0.006 deg — [out_jitter_nl.txt](out_jitter_nl.txt)

**Linear loop + relay** (plant N without friction or backlash; DF N = 4·db/(πA)):
- With 0 ms extra delay, CURRENT: T 0.367 s, pitch amplitude 0.83° (sd ≈ 0.59). The linear modes are −4.9 ± j11.7 (1.86 Hz, ζ 0.39) and −129 ± j113.
- Pitch amplitude scales linearly with db: 0.42 / 0.58 / 0.83 / 1.08° for db 50 / 70 / 100 / 130.
- Gain trends: kd 14 / 17 / 18 / 20 give 1.19 / 0.71 / 0.62 / 0.48°; kff 0.6 / 0.7 / 0.9 / 1.0 give 0.36 / 0.54 / 1.52 / 5.31°; kp 170 / 230 give 0.82 / 0.87°.
- With an extra 15 / 25 / 30 ms of duty delay (the measured motor-to-wheel lag), the predicted period becomes 0.485 / 0.580 / 0.636 s and the amplitude 1.7-6.7°. Some sets go linearly unstable (kff ≥ 0.9; kd14 kv.0022 at 25-30 ms).
- The nonlinear "relay only" plant N run gives T 0.50 s and sd 1.08 — [out_jitter_df.txt](out_jitter_df.txt), [out_jitter_nl.txt](out_jitter_nl.txt)

**Plant N sweeps** (pitch sd, current gains otherwise; change vs CURRENT 0.358):

| Group | Change | Pitch sd | vs CURRENT | Notes |
|---|---|---|---|---|
| Deadband | db 0 | 0.587 | +64 % | pos p-p 612 |
| | db 50 | 0.449 | +25 % | |
| | db 70 | 0.303 | −15 % | T 0.458 s, pos p-p 104 vs 49 |
| | db 130 | 0.484 | +35 % | |
| kd | kd 17 | 0.295 | −18 % | T 0.258 s |
| | kd 18 | 0.274 | −24 % | T 0.235 s |
| | kd 20 | 0.254 | −29 % | T 0.195 s, flips 9.1/s |
| kp | kp 170 | 0.277 | −23 % | |
| | kp 230 | 0.428 | +20 % | |
| kff | kff 0.6 | 0.246 | −32 % | pos p-p 96 |
| | kff 0.7 | 0.270 | −25 % | |
| | kff 0.9 | 0.473 | +32 % | |
| | kff 1.0 | 0.726 | +103 % | |
| Gyro noise | no noise | 0.347 | −3 % | |

Source: [out_jitter_nl.txt](out_jitter_nl.txt)

**Mechanism-targeted sweep across backlash 3 / 1.5 / 5°** (pitch sd; 16 s runs, metrics over 4-16 s):

| Change | Backlash 3° | 1.5° | 5° | Notes |
|---|---|---|---|---|
| CURRENT | 0.359 | 0.148 | 0.645 | |
| Same Kv_tot 1.20 split differently (kff .6, kv .003) | 0.352 | 0.149 | 0.646 | only Kv_tot matters |
| kff .7 (Kv_tot 1.10) | 0.269 | 0.139 | 0.467 | |
| kff .6 (Kv_tot 1.00) | 0.244 | 0.183 | 0.414 | pos p-p up to 213 |
| kff .5 (Kv_tot 0.90) | 0.75 | 0.85 | 0.76 | pos p-p ~1300-1470, wanders |
| kff .4 (Kv_tot 0.80) | falls | falls | falls | |
| kd 18 | 0.272 | 0.127 | 0.471 | |
| **kd 18 + kff .7** | **0.247** | **0.126** | **0.424** | |
| kd 18 + kff .6 | 0.231 | 0.189 | 0.393 | |
| kp 170 + kd 18 + kff .7 | 0.230 | 0.160 | 0.391 | |
| kd 18 + kff .7 + db 70 | 0.338 | 0.243 | 0.388 | |
| speed_alpha 0.1 | 0.293 | 0.109 | 0.512 | T 0.50-0.63 s |
| speed_alpha 0.05 | falls | falls | 0.380 | falls on two of three plants |
| kd 18 + kff .7 + speed_alpha 0.1 | 0.193 | 0.142 | 0.326 | |
| play operator on encoder, 4 counts | 0.287 | 0.260 | 0.528 | |
| play operator on encoder, 8 counts | 0.292 | 0.310 | 0.491 | |

Source: [out_jitter_nl2.txt](out_jitter_nl2.txt)

**Mechanical lever** (plant N, current gains): backlash 1.5° gives sd 0.149 (−58 %), 5° gives 0.643 (+80 %), and none gives 0.062 (−83 %) — [out_jitter_nl.txt](out_jitter_nl.txt)

**Earlier note.** The total speed gain must exceed the motor's ~0.77 duty per count/s, or the car runs away (runs 31-35). This is consistent with the sim's Kv_tot 0.8-0.9 wander or fall — [Src/main.c comment, lines ~108-113](../../Src/main.c)

### Inferences
**Relay versus backlash model.** The linear-plus-relay DF reproduces 0.37 s only by coincidence, with zero extra delay. Its linear-in-db amplitude law contradicts the nonlinear plant (db 70 to 100 to 130 is not monotonic and db 0 is worst), because friction cancels most of the relay. The backlash plant matches period, duty rms, flip rate and ranking, so the predictions below rely on plant N. Plant N's absolute sd is 20-40 % too low, so expect the real gains to be roughly proportional rather than exact.

**Why Kv_tot is the lever.** The sim confirms that only Kv_tot matters (split kff/kv at constant 1.2 gives the same result). The usable window is narrow: about 1.0-1.1. At 1.2 there is more jitter, at 0.9 the car wanders, and at 0.8 it falls. That matches the Q1 mechanism: the positive feedback from motor speed (Kv_tot) in excess of back-EMF (0.77) is what drives the runaway inside the play.

**Recommended next experiments, in order:**
1. **kd 18, kff 0.7, rest as now** (Kv_tot 1.10, kd_eff ≈ 18 − 5.69·1.10 = 11.7). Plant N: sd about −31 %, period about 0.21 s, duty rms about the same. Watch for more 6-10 Hz chatter (r46 at kd18 had 11.9 flips/s) and for slow drift (pos p-p 42-81 counts in the sim).
2. If that holds, kp 170 is optional (similar on 3°, worse on 1.5°).
3. Only after that, try speed_alpha 0.1. This is a firmware #define, so it means a build. It gives a further −20 to −25 % in the sim, but speed_alpha 0.05 falls, so the margin is thin, and the period becomes 0.3-0.6 s.
4. Do not change the deadband. db 70 is mixed (−15 % alone, worse combined) and the others are worse.
5. Do not lower kff below 0.6 or raise it above 0.8.

**Untested algorithm ideas consistent with the mechanism:**
- Feed the speed loop a speed that does not see free motor motion inside the play: a slower filter on the speed only, keeping kd fast; or a ground-speed estimate.
- A gap-traversal or "preload" strategy at drive reversals.
- Fixing the gearbox itself (less play): the largest lever in the model.

### Gaps
- Only one run each for kd14 (r54), kv.0022 at kd16 (r55) and kv.0018 (r57, armed at +4.8°).
- r57 (0.56) is ~2 run-to-run sd above the kv.0020 mean (0.44), against the sim's prediction of an improvement to 0.30. With one run this is unresolved. r56/r58/r59 show that one config spans 0.38-0.50.
- The DF used the linear model without friction. A two-nonlinearity DF (relay plus velocity-sign friction plus backlash) was not derived. The nonlinear sim was used instead.
- No sim ran longer than 16 s, so slow drift of the candidate sets over minutes is not known.

## Q4. Contribution of the 6-10 Hz band

### Takeaway
The 6-10 Hz component (pitch sd 0.12-0.17°) is mostly **harmonics (2f0, 3f0) of the sharp kicks**, not gyro noise and not an independent structural mode. It reaches the duty through kd (85-112 duty rms) and makes up 4-13 % of the duty variance. It does not cause the short (chatter) flips.

### Cited Findings
**Phase-locking to the jitter cycle.** "Locked" is the variance of the 36-bin cycle-folded mean divided by the band variance.

| Runs | Pitch locked | Duty locked |
|---|---|---|
| r55, r58 | 82-84 % | 83 % |
| r54, r57, r59 | 46-57 % | 36-41 % |
| r56 (cycle intermittent) | 20 % | 19 % |

**Spectral share.** Power within 0.4 Hz of 2f0 or 3f0 is 50-97 % of the 6-10 Hz power, although that window covers only 18-36 % of the band. The 6-10 Hz peaks sit at 6.0-6.4 Hz ≈ 2f0 in r55-r59 and at 8.29 Hz ≈ 3f0 in r54 (f0 2.71 Hz) — [out_jitter_extra.txt §A](out_jitter_extra.txt)

**Calm-window drop.** In r56 the 6-10 Hz pitch sd is 0.076° calm vs 0.145° otherwise (kd·rate_f 52 vs 95 duty). In r55 after the push it is 0.028° vs 0.117° — [out_jitter_extra.txt §A](out_jitter_extra.txt)

**Size in rate and duty.**
- 6-10 Hz rate_f sd is 5.3-7.0 dps. Gyro quantisation is 1/65.5 dps; the sim noise model uses 0.05 dps.
- kd·rate_f in 6-10 Hz: 84-112 duty rms. Total duty in 6-10 Hz: 72-110 rms, against a total duty std of 260-409, i.e. 4 % (r54) to 13 % (r58) of the variance — [out_jitter_analysis.txt §2](out_jitter_analysis.txt)

**Short flips.**
- 2-12 flips per run (4-26 %) hold their new sign for less than 20 ms.
- Median |kd·rate_f (6-30 Hz)| at short flips is 30-151 duty, against 55-126 at held flips. Short flips are lower than held flips in 4 of 6 runs and higher only in r57 — [out_jitter_extra.txt §B](out_jitter_extra.txt)

**Plant N without gyro noise.** sd 0.347 vs 0.358 (−3 %) — [out_jitter_nl.txt](out_jitter_nl.txt)

### Inferences
- Filtering the D term harder (lower RATE_ALPHA) would remove mostly the signature of the kicks, not their cause, and would add phase lag at 3 Hz. It is not a priority.
- Higher kd raises 6-10 Hz duty activity in proportion (r46 at kd18: 6-10 Hz pitch sd 0.268 and 11.9 flips/s). Watch this when trying kd 18.

### Gaps
- No log was taken with the motors disarmed but the car standing (or held), so a structural resonance in 6-10 Hz cannot be completely excluded. It would show as the unlocked 20-50 % of the band in r54, r56 and r59.

## Q5. Trend within the session (r54 → r59): balance point or battery?

### Takeaway
No monotonic trend. The balance point stays at −0.58 ± 0.06° and the drive gain shows no steady decline. The run-to-run differences in mean pitch follow which way the car drifted (through ki·travel), not the time order.

### Cited Findings
**Balance-point proxies by run:**

| Run | Mean pitch (1-8 s) | Pitch at mean duty 0 (fit) | Mean travel | sp_off | Final pos |
|---|---|---|---|---|---|
| r54 | −0.613 | −0.626 | — | — | — |
| r55 | −0.508 | −0.517 | −29 | +0.056 | −53 |
| r56 | −0.637 | −0.597 | — | — | — |
| r57 | −0.620 | −0.635 | — | — | — |
| r58 | −0.617 | −0.634 | — | — | — |
| r59 | −0.509 | −0.518 | −46 | +0.080 | −48 |

- Mean err is between −0.027 and +0.016° in all runs. The two "−0.51" runs (r55, r59) are the ones that drifted backward (negative travel and final position, positive sp_off). The other four drifted forward, with travel +14..+29 — [out_jitter_analysis.txt §7](out_jitter_analysis.txt)

**Drive gain** (encoder speed per duty while |duty| > 250, 25 ms lag), counts/s per duty:

| r54 | r55 | r56 | r57 | r58 | r59 |
|---|---|---|---|---|---|
| 0.83 | 0.71 | 0.80 | 0.67 | 0.67 | 0.78 |

No monotonic decline — [out_jitter_extra.txt §D](out_jitter_extra.txt)

### Inferences
- Setpoint −0.58 is centred within about ±0.06° for this session. Retrimming will not reduce the jitter.
- The drive-gain proxy is noisy (closed loop, the motor running through the gear play), and it shows no sign of battery sag across r54-r59.

### Gaps
- Battery voltage is not logged, so a voltage trend cannot be excluded. The drive-gain fit is a weak proxy: its "breakaway" intercept comes out negative, which is unphysical.
- Earlier sessions' setpoints (1.9 → 0.65 → 0.2 → −0.58 over runs 42-58) mix retuning with possible mechanical changes and cannot be separated from these logs.
