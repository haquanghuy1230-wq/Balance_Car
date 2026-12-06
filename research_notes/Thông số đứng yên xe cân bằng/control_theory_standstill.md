# Control theory of standstill stability for a voltage-driven two-wheeled inverted pendulum (TWIP)

Scope: small (0.5-3 kg) TWIP robots with brushed geared DC motors on PWM voltage drive. The car in question: ~1.2 kg, CoM ~0.12 m (estimate), 65 mm wheels, GA25-370 12 V 130 rpm with ~2050 counts per wheel rev, DRV8871 slow decay, 200 Hz loop, MPU6050 with a complementary filter (alpha 0.99, so tau = 0.99*0.005/0.01 = 0.495 s), PD kp 150 duty/deg, kd 12 duty/(deg/s), full scale 3600.

**About the "model" numbers below.** Many inferences come from a linear model I built for this car (Lagrangian TWIP plus a voltage-driven motor, with the real sensor chain added: complementary filter with accelerometer contamination, 25 Hz D filter, 100 ms speed filter). It uses ESTIMATED parameters:
- body mass 1.12 kg, wheels 0.08 kg total, r = 0.0325 m
- axle-to-CoM l = 0.09 m
- body inertia 1.12*0.2^2/12
- wheel stall torque 0.35 N·m per motor at 12 V. This is borrowed from a similar 130 rpm 25 mm gearmotor rated "50 oz-in" stall, 1.6 A ([ServoCity 130 rpm gearmotor](https://www.servocity.com/130-rpm-micro-gearmotor-w-encoder)).
- no-load speed 13.8 rad/s (the user's own measurement: 100 % duty ≈ 4500 counts/s)
- reflected rotor inertia swept from 0 to 1e-3 kg·m²

It is continuous-time and ignores the 200 Hz sample delay, friction, backlash and the tether. Its slow-mode numbers held up across the parameter sweeps, but poles above ~15 Hz are not trustworthy. The scripts are in the scratchpad: `C:\Users\QUANGH~1\AppData\Local\Temp\claude\e88109b89e623f85\6201cf00-2d9b-45cf-be42-5b990589d49b\scratchpad\wip.py`, `lqr.py`, `diag.py`, `sens.py`. That folder may be cleared.

## Q1. Which full state feedback gives a stable standstill under voltage drive? Which signs must the wheel gains have? Does PD on pitch alone leave a slow unstable mode?

### Takeaway
A standstill needs all four states: pitch, pitch rate, wheel position and wheel velocity. The wheel-position and wheel-velocity gains must have the SAME sign as the pitch gain. That is the "positive feedback" outer loop: if the car moves forward, the pitch setpoint shifts backward, and the wheels briefly drive forward harder to tip the body back. This follows from the non-minimum-phase zero of the plant.

With voltage drive, back-EMF acts as a wheel-velocity gain of the WRONG sign. So PD on pitch alone, in the linear model, leaves a slow real (non-oscillating) runaway/drift pole, not a 1-2 s oscillation.

### Cited Findings
- **EduBal (ETH/RWTH, 0.99 kg robot, l = 8.57 cm, 30:1 gearmotors).**
  - The full-state LQR gain is K = (-0.1, -2.04, -90.23, -14.97). Every element has the same sign, and the wheel-angle gains are tiny next to the pitch gains. This was computed with Q = diag(100, 1e-2, 100, 1e-2), R = 1e2, and the input is a wheel-speed reference to an inner PI speed loop.
  - A pitch-only LQR (Q on body angle only) gives K = (-2, -88.75, -14.73).
  - The authors state that a pitch-only controller "will lead to a position drift p over time which corresponds to integrating behavior".
  - The position transfer function has a non-minimum-phase zero, seen as an undershoot: "in order to lean forward, the robot briefly needs to drive in reverse". G(s) = (-27.96 s² + 1297)/(s⁴ + 22.11 s³ + 157.6 s² + 365.3 s).
  - Gearbox backlash "complicated stabilization control"; they added an inner wheel-velocity PI loop to mitigate it.
  - Source: [EduBal, arXiv 2005.09304](https://arxiv.org/pdf/2005.09304)
- **Vasudevan et al. (JMR 2015)** model the voltage-driven motor as T = (kt/Ra)(V − ke·ω). Their gain comparison:
  - Under fixed pole placement, three of the four gains are identical for torque control and voltage control. "The wheel velocity gain is the only gain that shows variation between the two control schemes."
  - "the wheel velocity gain is the only gain that reduces the stability margin of the voltage controlled WIP".
  - They conclude voltage control gives the same balancing performance as current control, at lower complexity.
  - Source: [Vasudevan, Dollar, Morrell, JMR 7(4) 041005, 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)
- **Cascade papers.** In practice the speed loop is the outer loop and outputs a lean-angle reference for the inner angle loop.
  - One paper describes the angle loop as negative feedback and "the velocity control is the positive feedback".
  - Sources: [Lancaster, Velocity and Motion Control of a Self-Balancing Vehicle Based on a Cascade Control Strategy](https://eprints.lancs.ac.uk/id/eprint/206981); [Double Cascade Control Algorithm, JAMP 2016](https://doi.org/10.4236/jamp.2016.44069)
- **Grasser et al., JOE** (IEEE TIE 49(1):107-114, 2002) control the vehicle with two decoupled state-space controllers (pitch/position and yaw) — [EPFL Infoscience record](https://infoscience.epfl.ch/record/60128?ln=en). Vasudevan notes that Grasser used pole placement and reported backlash chattering at higher gains ([Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)).

### Inferences
- **Sign check for the user's cascade form.** With setpoint offset = −(kv·speed + ki·travel) and both kv and ki POSITIVE, the duty becomes u = kp(θ−θ0) + kd·θ̇ + kp·kv·speed + kp·ki·travel. That is the same-sign (LQR-consistent) form. The model's LQR solutions convert to positive kv and ki in this form. (Model result.)
- **Back-EMF is a negative wheel-velocity gain.** The duty-equivalent velocity feedback the motor applies on its own is −(full scale / no-load speed) = −3600/4500 ≈ −0.8 duty per count/s.
  - The "back-EMF feedforward" duty += kff·speed is the same thing as a positive wheel-velocity gain: kff [duty/(count/s)] ≡ kp·kv.
  - kff = 0.8 exactly cancels the back-EMF (in the linear model). Anything above that is net positive velocity feedback.
- **PD-only slow mode (model, quasi-static derivation).** A voltage-driven motor behaves roughly like a velocity source. PD on pitch then commands roughly "wheel speed ∝ lean": c = Kp_duty·ω0·r. For kp = 150 duty/deg (2.39 per rad), c ≈ 2.39·13.8·0.0325 ≈ 1.07 m/s per rad ≈ 0.019 m/s per degree.
  - Balance, however, needs wheel ACCELERATION ∝ lean. The result is an exponential (non-oscillating) drift with rate λ ≈ g·l/((r+l)·c) ≈ 6-7 s⁻¹ from the formula.
  - The full linear model gives λ ≈ +3.9 to +4.5 s⁻¹ for kp = 150 / kd = 12, and it barely changes with stall torque or rotor inertia.
  - λ falls as kp rises: about +2.2 at kp = 400 and +1.6 at kp = 600. More kd helps slightly.
  - So PD-only is NOT expected to show a growing 1-2 s oscillation. It is expected to show a one-way runaway, unless something else supplies position/velocity restoring force.
- **The tether may have been doing the outer loop's job.** In the PD-only runs that "stood still", the short ST-Link tether (a position spring) and stiction plausibly supplied that restoring force. (Inference; not modelled.)
- **Discrepancy to keep in mind.** The predicted runaway rate (λ ≈ 4 s⁻¹, doubling every ~0.17 s) is faster than what the user describes. Either the real drive differs from the linear velocity-source picture (deadband compensation, slow-decay nonlinearity at low duty), or the tether dominates. This should be checked on an untethered car.

### Gaps
- No source found giving a closed-form "PD-only drift period" for voltage-driven TWIPs. The figures above come from my model.
- The GA25-370 130 rpm stall torque, gear ratio and rotor inertia were not found in a datasheet. Search found no reliable spec for this exact part; the ServoCity number is from a similar motor.

## Q2. LQR gain ratios for small robots, and conversion to the cascade form (kv, ki) and duty units

### Takeaway
LQR always gives |K_θ| ≫ |K_θ̇| > |K_ẋ| > |K_x| (in SI-like units), all with the same sign. In the user's cascade units, the model's LQR gives:

| Gain | Model LQR range |
|---|---|
| kp | ≈ 340-830 duty/deg |
| kd/kp | ≈ 0.11-0.14 s |
| kv | ≈ 0.003-0.005 deg per (count/s) |
| ki | ≈ 0.0001-0.0026 deg per count |
| kv/ki | ≈ 1-45 s (velocity gain dominates the position gain) |

The current kp = 150, kd = 12 (kd/kp = 0.08 s) sit below every LQR solution in the model.

### Cited Findings
- **EduBal** full-state gains: K = (-0.1, -2.04, -90.23, -14.97), with wheel angle in the first two slots ([arXiv 2005.09304](https://arxiv.org/pdf/2005.09304)). That gives:
  - pitch-rate/pitch ratio ≈ 0.166 s
  - wheel-velocity/pitch ratio ≈ 0.023 s
  - wheel-position/pitch ratio ≈ 0.0011

  Its input is a wheel-SPEED command (inner PI speed loop, closed-loop time constant 0.0994 s), so these ratios are not in duty units.
- **Vasudevan JMR 2015** designs all controllers to fixed poles:
  - fast pair at −7.09 ± 0.30i
  - slow pair at −1.23 ± 1.13i (≈ 5.5 s period, ζ ≈ 0.74)

  Platform: a 4.5 kg body, L = 0.192 m, R = 0.045 m, 100 Hz sampling (Ts = 0.01 s) ([Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)).
- **Gain trends.** As the gear ratio rises, the wheel and wheel-velocity gains rise steadily. Very low gear ratios need very large gains, because actuator torque is insufficient ([Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)).
- **Converting LQR to PD.** A method exists that maps LQR settings to PD/PID settings for a balancing robot. Only the abstract was available ([Laddach et al., arXiv 2309.14086](https://arxiv.org/abs/2309.14086)).

### Inferences
- **Conversion recipe** (model; encoder counts measure wheel rotation RELATIVE to the body, φ − θ).
  - Write the LQR law as u = −(Kφ·φ + Kθ·θ + Kφ̇·φ̇ + Kθ̇·θ̇), with u in duty fraction, angles in rad, and φ the absolute wheel angle.
  - Regroup on the measured relative angle: u = −(Kφ·(φ−θ) + (Kθ+Kφ)·θ + Kφ̇·(φ̇−θ̇) + (Kθ̇+Kφ̇)·θ̇). Then:
    - kp [duty/deg] = −(Kθ+Kφ) · 3600 · π/180
    - kd [duty/(deg/s)] = −(Kθ̇+Kφ̇) · 3600 · π/180
    - ki [deg/count] = (Kφ/(Kθ+Kφ)) · (180/π) / (2050/2π)
    - kv [deg/(count/s)] = (Kφ̇/(Kθ+Kφ)) · (180/π) / (2050/2π)
  - Duty-domain velocity gain = kp·kv [duty per count/s], directly comparable to kff and to the back-EMF figure of 0.8.
  - Unit scale: 1 count ≈ 0.0996 mm of travel; 1000 counts/s ≈ 0.10 m/s.
- **Model LQR results** (Bryson weights; θmax 1-5°, θ̇max 20-60°/s, xmax 3-30 cm, vmax 0.1-0.5 m/s, duty max 0.03-0.3):

  | Case | kp (duty/deg) | kd | ki (deg/count) | kv (deg/(count/s)) | kp·kv (duty per count/s) |
  |---|---|---|---|---|---|
  | moderate (2°, 30°/s, 10 cm, 0.3 m/s, 0.3) | 755 | 81 | 0.0014 | 0.0030 | ≈ 2.2 |
  | minimum-effort (duty max 0.05) | 343 | 47 | 0.00017 | 0.0047 | ≈ 1.6 |

  - The net positive velocity gain is ≈ 2-2.7× the back-EMF cancellation value (0.8). It is NOT just a cancellation.
  - The ideal-sensor slow poles are well damped: e.g. −1.43 ± 0.49j, or real poles at −0.07 to −0.15 for the cheap-control case.
- **Practical translation for the current car.**
  - Start kv near 0.003-0.005 deg/(count/s). At 0.1 m/s ≈ 1000 counts/s that is a 3-5° setpoint shift.
  - Keep ki at ≤ 1/3 to 1/10 of kv numerically, i.e. kv/ki ≥ 1-3 s. Make ki tiny at first (≈ 1e-4 to 1e-3 deg/count, i.e. 0.1-1° per 10 cm of travel).
  - Plan to raise kp toward 300-400 and keep kd/kp ≈ 0.12-0.14 s, if noise, backlash and the 200 Hz delay allow. (Model inference, not verified on hardware.)
- **Model scan with kp = 150 / kd = 12.** No combination of kv (0-0.02) and ki (0-0.002) was stable. Small kv shrinks the runaway pole; kv ≥ 0.01 produces a GROWING oscillation of ~1.2 s period, and kv = 0.02 one of ~0.9 s. That suggests the observed 1-2 s growing swings with a speed loop are partly a "kp too low for the velocity gain used" symptom.

### Gaps
- No published LQR gain vector was found for a 1-1.5 kg, voltage-driven, duty-input TWIP with GA25-class motors. The Refvem (Cal Poly) and Ooi (UWA) theses turned up in search but were not read.

## Q3. Why a speed/position outer loop or a velocity feedforward produces a 1-2 s oscillation, and how to damp it

### Takeaway
In the model, a lightly damped mode with a **1.6-2.1 s period** (ζ ≈ 0.03-0.17) appears in EVERY LQR-tuned case once the real sensor chain is added. The ideal-sensor version of the same gains is well damped. The main culprits, in order:
1. the complementary filter's accelerometer contamination with tau = 0.5 s
2. the 100 ms speed filter lag
3. velocity gain too high for kp/kd: over-compensating kff, or kv ≥ ~0.01

### Cited Findings
- **Filter cutoffs on velocity signals.**
  - Filter mismatch between pitch rate and wheel velocity "can introduce large limit cycles and instabilities".
  - A wheel-velocity filter cutoff HIGHER than the pitch-rate cutoff gave an unstable system: simulated 5 Hz vs 50 Hz, and in experiment as soon as 9.69 Hz vs 28.6 Hz.
  - Equal cutoffs (both 9.69 Hz) were stable.
  - "higher filter cutoffs do not necessarily contribute to stability"; the recommendation is equal cutoffs for pitch rate and wheel velocity.
  - They also note that lower control gains keep the system linear over larger errors, because saturation happens later.
  - Source: [Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)
- **EduBal backlash oscillations.** Experiments showed "slight oscillations [that] can be attributed to the gearbox backlash which is not included in the simulation model", plus a larger overshoot than simulation, blamed on friction/uneven ground ([arXiv 2005.09304](https://arxiv.org/pdf/2005.09304)).
- **Loop-separation advice.** Cascade designs recommend that "the output of the outer loop is smooth, and the inner loop should respond rapidly". In one design, speed PI runs at 10 ms and balance PD at 2 ms ([JAMP 2016 double cascade](https://doi.org/10.4236/jamp.2016.44069), via search summary).

### Inferences
- **Accelerometer contamination as a hidden feedback loop** (physics plus model).
  - When the IMU accelerates forward at a, the accelerometer tilt reads θ − a/g, independent of mounting once calibrated at rest. The IMU height adds h·θ̈.
  - The complementary filter passes this through a 1/(τs+1) low-pass. At the slow-mode frequency (~3-3.5 rad/s) and τ = 0.5 s, the gain is ≈ 0.5 and the phase lag ≈ 60°. That is a lagged acceleration feedback right in the slow-mode band.
  - Model (LQR case kp 755 / kd 81 / kv 0.003 / ki 0.0014):

    | Change | Slow-mode ζ |
    |---|---|
    | baseline | 0.15 (T 2.0 s) |
    | contamination removed | 0.47 (T 1.5 s) |
    | CF τ = 0.2 s | −0.10 (UNSTABLE, growing, T 1.8 s) |
    | CF τ = 1.0 s | 0.46 |
    | CF τ = 2.0 s | 0.52 |

  - Numeric example: a ±2 cm swing at 0.7 Hz has a ≈ 0.39 m/s². That is a raw a/g ≈ 2.2°, and still ≈ 0.9° after the filter. This is comparable to the whole pitch deadband the controller works in (~1°).
- **Speed filter lag** (model, same case): speed LPF 20 ms gives ζ = 0.38; 100 ms gives 0.15; 300 ms gives −0.24 (UNSTABLE, T 2.4 s).
- **Combined fix.** CF τ = 1.5 s plus speed LPF 20 ms gives ζ ≈ 0.7-0.9 in every case tested. The slow period lengthens to ~1.3-4.9 s and becomes non-oscillatory. This held across rotor inertia 0 to 1e-3 kg·m².
- **kff over-compensation** (model, kp 150 / kd 12):
  - kff = 1.0 duty/(count/s): growing oscillation, T ≈ 2.6 s, ζ ≈ −0.33
  - kff = 1.2: T ≈ 1.7 s, ζ ≈ −0.34
  - kff 0.4-0.8: no oscillation; still the slow runaway pole

  This matches "slow 1-2 s back-and-forth that sometimes grows" with the feedforward. The real back-EMF constant is uncertain (battery sag, slow-decay nonlinearity), so a kff near 0.8 can easily be an over-compensation in practice.
- **Damping recipe** (inference).
  1. Lengthen CF τ to 1-2 s (alpha ≈ 0.9967-0.9975 at 200 Hz), and/or subtract the encoder-estimated forward acceleration (r·φ̈) from the accelerometer x-axis before atan2.
  2. Shorten the speed filter to ≤ 20-30 ms. Better: estimate speed over a fixed window, then low-pass at the same cutoff as the gyro D filter, per Vasudevan's matching advice.
  3. Treat kff and kv as one velocity gain, total kp·kv ≈ 1.5-2.5 duty per count/s, only together with higher kp/kd.
  4. Keep ki small (kv/ki ≥ 1-3 s), because the position gain adds phase lag to the slow loop.
  5. Clamp the setpoint offset (e.g. ±3-5°), and stop integrating "travel" while the duty is saturated (anti-windup).

### Gaps
- No literature source quantifies complementary-filter accelerometer contamination as a destabilising factor in TWIPs specifically. This is my model-based inference.
- The DC-gain sign of the contamination loop depends on the IMU lever arm above the axle (estimated 0.08 m). The model gave similar results with h = 0.

## Q4. Limit cycles from deadband, static friction and backlash

### Takeaway
"In practice, limit cycling is present in all WIPs". Friction is the most common cause, and backlash chattering limits the maximum stable gain.

Vasudevan's JMR 2015 compensation is NOT a describing-function method. It is an adaptive Coulomb-style term V = Vuc + Vfc·sign(Vuc). Vfc is tuned from the sign of mechanical power products: under-compensation and over-compensation both create (different-looking) limit cycles.

### Cited Findings
- Statements from [Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf):
  - "limit cycling is present in all WIPs"; "the most common source of limit cycles is friction".
  - Compensation: V = Vuc + Vfc·sign(Vuc), with Vuc = K1(θ−θdes) + K2(φ−φdes) + K3·θ̇ + K4·φ̇.
  - Vfc is raised when the power products Pp ∝ θ̇·V and Pw ∝ φ̇·V spike into "destabilising" quadrants (under-compensation). It is lowered when the power products become symmetric about zero and exceed a threshold (the over-compensation signature).
  - "An over-estimated Vfc term can also generate limit cycles, though of a different nature."
  - Backlash chattering "limits the maximum achievable stable gain".
  - High gear ratios are "prone to backlash chattering and limit cycling".
  - Soft or low-pressure tyres reduce limit cycles when holding position.
- In the 2013 DSCC version, energy-based compensation reduced limit-cycle amplitude from 220° (wheel) / 15° (pitch) to 9.9° / 1.3° (search-result summary of [Vasudevan 2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf); the PDF itself was not read).
- Describing-function treatment of a motor-shaft static-friction dead zone, used to design state feedback that eliminates the limit cycle, exists for the Furuta pendulum and pendubot, not for TWIPs ([Antonio-Cruz et al.](https://ipn.elsevierpure.com/en/publications/limit-cycle-elimination-in-inverted-pendulums-furuta-pendulum-and)).
- A backlash problem on a two-wheeled balancing robot was handled with hybrid switching control ([Durdevic & Yang 2013, AAU](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf)).
- EduBal reduced backlash effects with an inner wheel-velocity PI loop ([arXiv 2005.09304](https://arxiv.org/pdf/2005.09304)).

### Inferences
- **Deadband size in pitch terms for this car.** Breakaway 120-160 duty at kp = 150 means about 0.8-1.1° of pitch error produces no motion without compensation.
  - With +100 offset compensation, the residual dead zone is 20-60 duty ≈ 0.13-0.4° at kp 150. It shrinks proportionally if kp rises: ≈ 0.05-0.15° at kp 400.
  - Higher kp is the main lever against deadband-induced wander.
- **Describing-function picture** (standard textbook result, e.g. Slotine & Li ch. 5, not fetched here).
  - A dead zone of width δ in series with gain k has an equivalent gain N(A) = k[1 − (2/π)(asin(δ/A) + (δ/A)·√(1−(δ/A)²))]. It rises from 0 toward k as amplitude A grows.
  - If the linear loop needs at least some minimum gain to be stable (true here: a gain-starved, unstable plant), small oscillations see too little gain and grow until N(A) reaches the critical gain. A limit cycle settles at that amplitude.
  - Over-compensation (offset larger than the true breakaway) acts like a relay. It produces a small, fast chatter, typically at the fast-loop frequency, not 1-2 s.
- **Backlash.** Backlash adds an amplitude-dependent phase LAG, which is destabilising for the fast loop at high kd. Practical signature: buzzing or chatter at tens of Hz when kd is raised. It caps kd before noise does.
- **Signatures to tell them apart** (inference):

  | Cause | Signature |
  |---|---|
  | friction/deadband under-compensation | slow, roughly constant-amplitude wander of 0.5-1 s or longer; wheels stop and start; pitch hovers within ±(deadband/kp) |
  | over-compensation | symmetric small buzz around zero |
  | linear slow mode (Q3) | smooth sinusoid at 1.5-2.5 s whose amplitude trend depends on gains/filters |
  | tether | asymmetric: restoring in one direction once the cable tightens |
- **Mitigation order** (inference):
  1. Measure breakaway per wheel and direction; set the offset to ~70-90 % of the LOWER breakaway.
  2. Raise kp.
  3. Optionally adapt the offset with Vasudevan's power-sign rule, or add dither. Small PWM dither at a frequency well above the loop bandwidth averages the dead zone into a smoother gain. Not sourced for TWIPs specifically.
  4. Keep the D filter and the speed filter matched.

### Gaps
- The JMR 2015 PDF does not give limit-cycle periods. I found no describing-function analysis specific to TWIPs.

## Q5. Sensor and timing effects at standstill

### Takeaway
At standstill the dominant sensor issue is the complementary filter: accelerometer contamination with a 0.5 s τ feeds the slow mode (Q3). Gyro bias and the setpoint offset matter next, because they become steady drift unless a wheel-position term exists. The 25 Hz D filter and 200 Hz rate mostly limit kd and kp, not the slow mode.

### Cited Findings
- Matched pitch-rate and wheel-velocity filter cutoffs are recommended; a mismatch (wheel velocity cutoff > pitch rate cutoff) caused instability ([Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)).
- EduBal fuses the accelerometer with p̈_IMU = sin(θ)·√(ax²+az²) and compares it with the wheel acceleration to detect slip/pick-up. This shows that accelerometer readings contain vehicle acceleration that a careful design accounts for ([arXiv 2005.09304](https://arxiv.org/pdf/2005.09304)).
- EduBal's equilibrium pitch is ≈ 10.5° because of an asymmetric mass layout, and it is used as the controller reference ([arXiv 2005.09304](https://arxiv.org/pdf/2005.09304)). Compare the user's measured setpoint of +3.2 to 5.2°.

### Inferences
- **Complementary filter.** τ = α·Ts/(1−α) = 0.495 s now.
  - Gyro bias error: a residual gyro bias b gives a steady pitch error of b·τ (e.g. 0.2 °/s · 0.5 s = 0.1°; at τ = 1.5 s, 0.3°).
  - A steady pitch error e makes PD-only drift. With a position term (ki), the car instead settles at an offset travel of e/ki counts. Example: 0.1° / 0.0005 deg/count = 200 counts ≈ 2 cm.
  - So a longer τ trades more bias sensitivity for less accelerometer contamination. With gyro bias calibrated at start-up, τ of 1-2 s is the better trade at standstill.
- **Setpoint error.** An error of δ in θ0 under PD-only drives the runaway pole at once. Under kv/ki it becomes a constant travel offset of δ/ki counts. That is why ki, not kv, removes the "wrong setpoint" symptom.
- **D-term filter (25 Hz).** The model's slow mode is insensitive to it (ζ 0.15 at both 25 Hz and 10 Hz). It mostly sets how high kd can go before noise and backlash chatter. Per Vasudevan, filter the wheel speed with the SAME or LOWER cutoff dynamics as the pitch-rate signal; the 100 ms speed filter (1.6 Hz) is far lower than the 25 Hz gyro filter.
- **Loop rate.** At 200 Hz, the ZOH plus computation delay is ~5-7.5 ms. This is about 20-30° of lag at 10 Hz and 40-55° at 20 Hz. It does not affect the slow 1-2 s mode, but it caps kd. LQR fast poles above ~10-15 Hz from the continuous model will not be achievable.

### Gaps
- No MPU6050 bias-stability datasheet figure was fetched in this session.

## Q6. Which parameters matter most for standstill, ranked, with starting values

### Takeaway
For standstill (as opposed to disturbance rejection) the ranked list below comes from the model plus the literature. The lowest-risk first changes are the sensor fixes (items 1-2), because the model says they alone move the 1-2 s mode from ζ ≈ 0.15 to ≈ 0.4-0.5, and to ≈ 0.7-0.9 together.

### Cited Findings
- Standstill requires position/velocity feedback; pitch-only control drifts ([arXiv 2005.09304](https://arxiv.org/pdf/2005.09304)).
- Under voltage drive the wheel-velocity gain is the gain that differs and that governs the stability margin ([Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)).
- Velocity filter matching and friction compensation govern limit cycles ([Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)).

### Inferences
Ranked list (model-based; numbers are starting points, not verified on hardware):
1. **Complementary filter τ / accelerometer contamination.** τ = 1-2 s (alpha 0.9967-0.9975 at 200 Hz), or subtract the encoder acceleration from ax. Calibrate the gyro bias at arm time.
2. **Speed estimate lag.** Speed LPF τ ≤ 20-30 ms, or match it to the gyro filter. A 100 ms filter is the second-largest destabiliser in the model.
3. **Correct sign and size of the total wheel-velocity gain** (kv and kff combined): kp·kv (+kff) ≈ 1.5-2.5 duty per count/s, i.e. kv ≈ 0.003-0.005 deg/(count/s) at kp 400-750. kff alone (≈ 0.8) only cancels back-EMF; above ~1.0 with kp 150 the model shows a growing 1.7-2.6 s oscillation.
4. **kp high enough.** The model's LQR solutions never go below ~340 duty/deg. kp 150 leaves a runaway pole (λ ≈ 4 s⁻¹) and a 1° deadband. Suggest stepping toward 250 → 350 → 450 while watching for fast chatter. Keep kd/kp ≈ 0.12-0.14 s (kd ≈ 40-60 at kp 350-450), within the noise and backlash limit.
5. **Position gain ki small.** kv/ki ≥ 1-3 s; start ki ≈ 1e-4 to 5e-4 deg/count (≈ 0.1-0.5° per 10 cm). It removes the setpoint-error drift, but it is the gain most likely to make the slow mode oscillatory.
6. **Deadband offset** ≈ 70-90 % of the measured lowest breakaway (≈ 90-110 duty here). Under-compensation gives a slow wander; over-compensation gives a symmetric buzz.
7. **Setpoint θ0 accuracy, D filter cutoff, loop rate.** Second-order for standstill once items 1-5 are right.
8. **Mechanical/test conditions** (not tunable gains, but they confound every test): the tether spring, backlash, and tyre softness (soft tyres reduce limit cycles at standstill per Vasudevan).

- **Disturbance rejection differs.** It is governed more by kp/kd, actuator saturation (clamp 2160 = 60 %) and loop delay. The standstill quality is governed by items 1-5.

### Gaps
- All ranked numbers depend on estimated motor torque, l and inertia. Measuring the motor step response (as EduBal did: a first-order 2.6/(0.038 s + 1) fit) and the CoM height would let the LQR be recomputed with real values.
- The model is linear and continuous. It does not include the tether, deadband, backlash, saturation or the 200 Hz delay.
