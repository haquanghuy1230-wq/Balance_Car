# Speed/position outer loop of hobby two-wheel balance cars: practice, literature, standstill jitter and initial drift

Scope note: research done 2026-12-12 with web search plus full-text reading of three PDFs (Vasudevan 2013, Durdevic & Yang 2013, and one irrelevant paper that was dropped). Several well-known Chinese vendor code snippets (平衡小车之家 / MiniBalance) could NOT be found online in verifiable form; see the Gaps sections. Numbers about the user's car (kp 200, kv 0.0053, 2050 counts, r = 3.25 cm, 200 Hz) come from the assignment brief, not from sources.

## Q1. Common outer-loop structures, update rates, encoder-speed filtering, P/I ratios

### Takeaway
Every practical design found uses the same pattern as the user's car: the encoder speed (plus usually travelled distance) changes the tilt setpoint, or is added to the motor command, and its sign *drives the wheels further in the drift direction* so the body leans back. Published concrete numbers are few. The best documented open example (SimpleFOC balancer) uses a velocity **PI** with I/P = 3 s⁻¹, a tilt-command clamp of π/10 rad, and a 70 ms low-pass on the outer-loop output. Pure P speed feedback without an I/position term is uncommon.

### Cited Findings
- **Pololu Balboa 32U4 (official docs, c. 2017):** the motor command is *incremented* each step: `motorSpeed += ANGLE_RESPONSE*risingAngleOffset + DISTANCE_RESPONSE*distance + SPEED_RESPONSE*speed`, where `risingAngleOffset = angleRate*ANGLE_RATE_RATIO + angle` (ANGLE_RATE_RATIO = 140 "worked well" in their units). The distance and speed terms are there "to stop the robot from driving away". Accelerating further in the drift direction brings the robot back. No values are given for the response gains, the update rate, deadband or filtering. — [Pololu Balboa user's guide 7.2](https://www.pololu.com/docs/0j70/7.2)
- **Pololu Balboa encoders:** the encoder-difference speed is only meaningful if `integrateEncoders()` is called at a regular period. — [Pololu blog: How to make a Balboa robot balance, part 3](https://www.pololu.com/blog/665)
- **SimpleFOC arduino-foc-balancer (GitHub, BLDC gimbal motors):** outer `pid_vel` takes the average of the two wheel shaft velocities and outputs a target pitch. Gains: **P = 0.01, I = 0.03, D = 0** (rad pitch per rad/s), output limit **π/10 rad (18°)**, output passed through `lpf_pitch_cmd` with **Tf = 0.07 s**. Inner `pid_stb`: P = 30, I = 100, D = 1, output limit 7 V. Throttle setpoint filtered with Tf = 0.5 s and steering with Tf = 0.1 s. The README claims the cascade "keeps the balancer still even when the zero angle has an offset". No loop rate is stated. — [simplefoc/arduino-foc-balancer](https://github.com/simplefoc/arduino-foc-balancer)
- **SimpleFOC velocity LPF default:** velocity is low-passed with a first-order filter, `LPF_velocity.Tf`, default 5 ms ("try different values"). — [SimpleFOC low-pass filter docs](https://docs.simplefoc.com/low_pass_filter)
- **ArduPilot Rover balance bot (current docs):** pitch controller starting values ATC_BAL_P = 3, I = 8, D = 0.1, PIT_FF = 0.4, IMAX = 1. Speed and steering gains are deferred to the generic Rover speed-controller guide. Diagnosis rule: "slow oscillations: I may be too high. Very fast oscillations: D may be too high." — [ArduPilot balance bot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- **Chinese 平衡小车 style:** the standard three-loop structure is upright PD + speed PI (+ turn), all summed into PWM inside one timer/MPU interrupt, with PWM clamped afterwards. The upright-loop Ki is normally 0 because integral action in the fast pendulum loop causes overshoot. — [21ic 平衡小车制作](https://bbs.21ic.com/icview-3138748-2-1.html); [cnblogs 两轮平衡车PID闭环控制系统](https://www.cnblogs.com/yu99999come/p/20143444); [CSDN (damodev) balance robot article](https://damodev.csdn.net/6af3a20ce5f4ca4eff8fb488.html) (fetched only as search snippets; the 21ic page itself was not readable)
- **Yahboom balance-car docs:** the speed measurement cycle defaults to 5 ms (control_frequency = 200). — [Yahboom Motor encoder doc](https://yahboom-balancecar-doc-en.readthedocs.io/en/latest/Motor%20encoder%28Encoder%29.html) (search snippet)
- **First-order filter form:** y = 0.7·y_prev + 0.3·x is the standard EWMA/first-order low-pass. A smaller "new-sample" weight gives stronger filtering, and the effective time constant depends on the sample period. — search summary of Chinese sources, [cnblogs](https://www.cnblogs.com/lizhiqiang0204/p/18938316) (secondary)
- **Academic full-state form (Yale "Charlie", 2013):** V = kp_w(θw−θw,des) + kd_w·θ̇w + kp_p(θp−θp,des) + kd_p·θ̇p, i.e. wheel position + wheel speed + pitch + pitch rate (LQR-style). The control loop runs at 100 Hz, and the robot's pendulum natural frequency is ≈1.13 Hz (CoG 19.5 cm). — [Vasudevan, Dollar, Morrell, DSCC 2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf)
- **Educational TWIP (arXiv 2024):** MPU6050 + TB6612FNG + Arduino UNO, 200 Hz sampling, single-loop PID Kp 10 / Ki 0.005 / Kd 0.015 (no wheel-speed loop), output saturated to ±255. Not a cascade, so of little direct use. — [arXiv 2405.03561](https://arxiv.org/html/2405.03561v1)

### Inferences
- The user's structure (sp_off = −(kv·speed + ki·travel)) is the same as the SimpleFOC cascade and the Yale full-state law. Both of those include the **position/integral term**, and the user's car does not yet.
- Converting SimpleFOC's ratio to the user's units (speed in counts/s, travel in counts): a PI with I/P = 3 s⁻¹ gives ki ≈ 3·kv ≈ 0.016° per count. At 1 count ≈ 0.1 mm (2π·32.5 mm / 2050), that is ≈1.6° of setpoint per cm of travel. This is only a starting order of magnitude: SimpleFOC is a direct-drive BLDC robot with different inner-loop gains. A smaller starting value (I/P ≈ 0.5–1 s⁻¹, ki ≈ 0.003–0.005°/count) would be the cautious first step.
- The user's speed-loop low-pass (τ ≈ 22 ms) is about 3× faster than SimpleFOC's 70 ms filter on the outer-loop output. Chinese vendor code is commonly described as heavily filtering the speed (0.7/0.3 or 0.8/0.2 weights), which suggests effective time constants of tens of ms.
- **Encoder quantization at 5 ms is large in this car.** 1 count per 5 ms = 200 counts/s ≈ 2 cm/s. With kp·kv ≈ 1.06 duty/(count/s), a single-count change in the raw speed is worth ≈212 duty (5.9% of full scale) before filtering. After a first-order LPF with τ = 22 ms at dt = 5 ms (α ≈ 0.19), it is still ≈40 duty per sample, the same size as the deadband compensation (50–100). This is a plausible jitter source and a strong reason why practitioners measure speed over longer windows (10–40 ms) and/or filter it more heavily.

### Gaps
- The widely quoted 平衡小车之家/MiniBalance speed-loop snippet could not be found in a fetchable, verifiable source despite four targeted searches. That snippet is: `Encoder *= 0.8; Encoder += Encoder_Least*0.2;` (first-order LPF), `Encoder_Integral` clamped at ±10000, `Ki = Kp/200`, speed loop updated every 10 ms or so. Treat these numbers as unverified folklore. The researcher's search tools did not return the vendor's PDF or GitHub copies.
- No source gave a measured *reason* for a 40 ms speed-loop update rate. The usual explanation (better speed resolution per sample, and keeping the outer loop much slower than the inner loop) is an inference, not sourced.
- Pololu Balboa's loop period and gain values are not on the docs page (they are in the example code, which was not fetched).

## Q2. Causes and fixes of small-amplitude standstill jitter/limit cycles

### Takeaway
The literature names drive-train friction or dead-zone, gear backlash, sensor quantization and sensor bandwidth as the standard causes of limit cycles in wheeled inverted pendulums. Even LQR-stable gains still limit-cycle. The most useful quantitative result for this car comes from Vasudevan 2013: a constant friction/deadband compensation term causes a limit cycle **both when it is too small and when it is too large**, with recognisably different signatures. Tuning it adaptively cut the limit cycle by more than 10×. Hardware fixes that practitioners report as having actually worked are tighter or lower-backlash gear trains and changing the gearing.

### Cited Findings
- **Causes (Yale, DSCC 2013):** "drive-train friction, rolling friction, backlash and sensor bandwidth … causing either limit cycles or instabilities", plus sensor quantization and wheel slip. "Even if gains are chosen to be LQR stable, the robot exhibits limit cycling in both the wheel position and pendulum angular position." — [Vasudevan et al. 2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf)
- **Friction (deadband) compensation law:** V = V_uc + V_fc·sign(V_uc). "Either under or overestimation of this parameter will lead to limit cycles."
  - *Under-compensation* gives a limit cycle with asymmetric power flow: the power products wheel-torque×speed and pitch are mostly one sign.
  - *Over-compensation* gives a limit cycle with symmetric ± power flow ("too much power directed into the system").
  - Their adaptive rule increments V_fc while the power products sit in the "wrong" quadrants. It decrements V_fc when the pitch power shows equal numbers of + and − samples over a window of 5–15 natural periods with mean above a threshold.
  - V_fc converged to 0.66–0.75 V (clamped to 0.549–1.569 V). The limit cycle fell from ≈220° wheel angle / 15° pitch to 9.9° / 1.3° within 10 s, with the control loop at 100 Hz.
  - Source: [Vasudevan et al. 2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf)
- **Backlash on a 12 V geared-DC balancing robot (Aalborg, IEEE SSRR 2013):** the robot used MicroMotors E192 geared DC motors, VNH2SP30 H-bridges, a PIC32 and a 12 V Li-ion pack.
  - Model validation showed a 0–50 ms delay attributed to backlash, which "immobilizes the platform until the backlash gap has been crossed".
  - With a plain LQR or PID: "large oscillations, especially when the system approaches the balancing position", with an FFT spike near 35 Hz.
  - Remedy: a hybrid controller. A direction change in velocity is taken to put the system in "backlash mode". In that mode the controller switches to u = Kp·θ_b with Kp = u_max/θ_b,max, where θ_b is the estimated remaining gap. The backlash controller's weight is reduced at larger tilt angles. This halved the peak-to-peak tilt (0.4 → 0.2 rad), with the biggest gain near equilibrium.
  - Source: [Durdevic & Yang 2013, SSRR](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf)
- **EduBal teaching platform:** the gearbox showed significant backlash during validation that "could not directly be incorporated into the linear model". — [EduBal, arXiv 2005.09304](https://arxiv.org/pdf/2005.09304) (search snippet only)
- **Dead-zone handling in a recent TWIP paper (arXiv 2026):** "The DC motors exhibit a dead-zone due to static friction and gearbox losses. To compensate … the voltage applied to the motors is augmented by a constant offset." — [arXiv 2607.07231](https://arxiv.org/pdf/2607.07231) (search snippet only)
- **Practitioner reports, Pololu forum:**
  - Balboa with 50:1 motors and a 49:17 gear train balanced but was "a little jittery". With 75:1 motors and the same gear train it would not balance at all.
  - The builder concluded the 49:17 train "fits tighter than the others and causes control issues". Switching to the 41:25 gear train with 75:1 motors made it work well.
  - Source: [Pololu forum: Balboa not balancing with 75:1 motors](https://forum.pololu.com/t/balboa-not-balancing-with-75-1-motors/18458)
- **Other practitioner reports:** a Pololu forum builder measured ≈3° of gearmotor backlash while debugging a balancer. SparkFun names gearbox slop as a real problem for balancing robots and recommends planetary gearboxes for their lower backlash. — [Pololu forum: DC gearmotor selection for balancing robot](https://forum.pololu.com/t/dc-gearmotor-selection-for-balancing-robot/14530); [SparkFun news 2607](https://sparkfun.com/news/2607) (both via search summaries, not fetched in full)
- **Motor driver decay mode:**
  - Slow decay (brake/short the winding in the off-time) gives a more linear speed-vs-duty curve than fast decay (coast/reverse). On an Adafruit "yellow TT" gearmotor, slow decay lowered the minimum spinning speed to ≈1200 RPM versus ≈3000 RPM with fast decay, i.e. a smaller effective dead-zone. PWM frequency matters mostly below ≈30% duty. — [51cto mirror of Adafruit "Improve low-speed performance of brushed DC motors"](https://blog.51cto.com/u_15047489/3592567) (secondary copy); [Adafruit guide](https://learn.adafruit.com/improve-low-speed-performance-of-brushed-dc-motors/pwm-and-brushed-dc-motors)
  - "Fast/slow" refers to how quickly the winding current decays, not to motor speed. — [TI SLVA321](https://www.ti.com/lit/SLVA321)
- **Generic Chinese troubleshooting advice:** an inaccurate 机械中值 (mechanical zero) makes the upright loop push the car one way. An over-strong speed-loop P or I causes periodic back-and-forth rocking. Gear 回差 causes small "clicking" oscillation through the gap, fixed by checking gear mesh, adding dead-zone compensation, or lowering speed-loop responsiveness. — search-engine synthesis of Chinese tutorials; much of it was flagged by the search tool itself as general knowledge rather than sourced. **Low reliability.**

### Inferences
- **Deadband 100 → 50 not changing the jitter is consistent with two readings.**
  - (a) The jitter is not dominated by friction compensation, and backlash or speed quantization is the driver.
  - (b) Both values sit on the same side of the optimum.
  - Vasudevan's signature test can tell these apart cheaply. In logged data, compute sign(duty)·wheel_speed and sign(pitch error)·pitch_rate over one cycle:
    - Mostly one sign suggests under-compensation, so increase the deadband.
    - Symmetric ± suggests over-compensation, so decrease it, try 0–25.
  - Also note that a hard sign() compensation is itself a relay nonlinearity near zero command. A narrow linear ramp, or applying it only when |command| exceeds a small threshold, is a common softening (not sourced here).
- **Size comparison for this car:** 50 duty = 1.4% of 12 V ≈ 0.17 V, and 100 duty ≈ 0.33 V. Charlie's converged friction term was 0.66–0.75 V on a different, non-backdrivable drive train.
- **Backlash plausibility:** the observed jitter (±0.5° pitch, wheels moving a few mm, i.e. ≈20–40 counts) is the kind of small limit cycle produced when the motor must cross the gear gap at each direction reversal. Gear backlash on cheap spur gearmotors is often several degrees at the output (the ≈3° report above), and 3° at r = 3.25 cm ≈ 1.7 mm of wheel travel, which matches "a few mm".
- **Speed quantization:** the 1-count step is worth ≈40 duty even after the 22 ms LPF (see Q1). Plausible fixes:
  - compute speed from Δcount over a longer window (20–40 ms) while still running the inner loop at 200 Hz, or
  - increase τ to 50–80 ms, which also lowers outer-loop bandwidth and so pushes away from the 0.4 s oscillation seen at higher kv.
- **The ≈0.32 s period (≈3 Hz)** is far below the 35 Hz backlash resonance seen in the Aalborg robot. It sits close to the ≈0.4 s oscillation the user sees at higher kv. That suggests the jitter is the outer speed loop's own weakly damped mode, excited or sustained by a nonlinearity (backlash, dead-zone, quantization), rather than an inner-loop/kd noise effect. Gyro noise through kd would usually show up as higher-frequency buzz.

### Gaps
- No paper found applies **describing-function analysis** specifically to backlash or dead-zone limit cycles in a wheeled inverted pendulum. DF work found was on inertia-wheel pendulums with two-relay control ([NTNU/ACC 2009 paper](https://folk.ntnu.no/skoge/prost/proceedings/acc09/data/papers/0059.pdf), not read in full). Classic backlash survey: Nordin & Gutman, "Controlling mechanical systems with backlash — a survey", Automatica 38, 2002 (cited by Durdevic & Yang, not read).
- No source quantified jitter versus PWM frequency, or the effect of CoG height on small-amplitude standstill jitter, for hobby balance cars.
- No measured MPU6050 gyro-noise-through-kd analysis for balance cars was found.

## Q3. Initial drift/creep: mechanical-zero calibration, position integral, auto-trim

### Takeaway
Practitioners remove drift in three ways:
1. A manual pitch-trim parameter stepped in small increments (ArduPilot: 0.1° steps).
2. An integral/position term in the outer loop, which makes the controller find the true balance angle by itself. This is SimpleFOC's explicit claim, and the reason the Yale/LQR law includes wheel position.
3. Slowly pulling the angle estimate toward the assumption that the robot is vertical on average (Pololu).

A P-only speed loop (current state) cannot remove a trim error. It converts it into a steady creep speed.

### Cited Findings
- **ArduPilot:** if the bot drifts forward, increase BAL_PITCH_TRIM in 0.1° steps; if it drifts backward, decrease it. Repeat until drift is reduced. — [ArduPilot balance bot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- **SimpleFOC:** the velocity-PI → pitch-setpoint cascade "keeps the balancer still even when the zero angle has an offset". The velocity I-gain is 3× its P-gain. — [simplefoc/arduino-foc-balancer](https://github.com/simplefoc/arduino-foc-balancer)
- **Pololu Balboa:** since the robot is near vertical on average, the gyro-integrated angle is gradually shifted toward zero to prevent drift, instead of a full accelerometer fusion. The distance term returns the robot toward its start point. — [Pololu 7.1 Sensor measurements](https://www.pololu.com/docs/0j70/7.1); [Pololu 7.2](https://www.pololu.com/docs/0j70/7.2)
- **Student project (Instructables "Puppy TWIP"):** a position-hold layer moves the body-angle setpoint opposite to the displacement, leaning the robot back to brake. After adding it, the balancing PID's integral term could be removed. — [Instructables 16-299 Final Project](https://instructables.com/16-299-Final-Project) (search summary)
- **Chinese tutorials:** 机械中值 is the angle at which the car briefly balances with motors off. If it is set wrong, the upright loop pushes the car steadily to one side. — search synthesis of Chinese STM32 tutorials (no single fetched source; low reliability)
- **Commercial vehicle example:** Segway-Ninebot tells users that road slope and temperature shift the balance point, and has a "calibrate balance point" procedure in sensor settings. — [Mi.com support FAQ](https://mi.com/ph/support/faq/details/KA-13683) (search summary)

### Inferences
- **Steady-state with P-only speed feedback:** if the angle estimate's zero is off by Δθ, equilibrium needs sp_off = −Δθ, i.e. speed = Δθ/kv. With kv = 0.0053°/(count/s), a 0.1° trim error gives ≈19 counts/s ≈ 1.9 mm/s of permanent creep. Friction or deadband can hide small creep, so the car may "settle" while still being slightly off trim. Adding ki·travel removes the steady speed error and also bounds the total travel.
- **"Drifts forward some distance then settles"** fits a transient in the angle estimate. With a complementary-filter τ of 1.7 s, any initial angle error (accelerometer read during the pick-up/set-down motion, or residual gyro bias) decays over ≈3τ ≈ 5 s. During that time the setpoint is effectively biased, and the speed loop lets the car roll.
  - Remedies: start the outer loop or allow motion only after the filter has converged (or seed the filter from an averaged accelerometer reading while the car is held still).
  - Calibrate gyro bias at start-up.
  - Add a position integral so the travelled distance is pulled back.
  - These are inferences, not sourced.
- **Auto-trim options,** in order of simplicity:
  - (a) A slow integral of travel/speed into the pitch setpoint. This is the ki term, and is equivalent to auto-trim.
  - (b) A very slow (τ of tens of seconds) average of the controller's steady-state sp_off, stored as the new mechanical zero.
  - (c) The Pololu approach of slowly pulling the estimated angle toward 0.
  - No source gave a worked "integrate average duty to trim setpoint" example. The search explicitly returned none.

### Gaps
- No sourced example of auto-trimming the setpoint from average motor duty was found.
- No sourced numbers for integral clamp sizes in vendor code (the ±10000 value is unverified; see Q1 Gaps).

## Q4. Academic analysis of backlash/dead-zone limit cycles and recommended remedies

### Takeaway
The directly relevant academic work is small and practical. It does not use describing functions:
- **Vasudevan et al. 2013:** energy/passivity-observer tuning of a sign(·) friction-compensation term. Over- and under-compensation both produce limit cycles, distinguishable by power-flow symmetry.
- **Durdevic & Yang 2013:** backlash-mode detection on velocity reversal plus a proportional gap-crossing controller, weighted down at large tilt.

Both report roughly 2× to more than 10× limit-cycle reduction on real hardware. The general literature (friction surveys) recommends model-based friction compensation but notes it is hard to keep accurate as hardware wears. That difficulty is the motivation for the adaptive approach.

### Cited Findings
- Vasudevan et al. 2013 (DSCC, Yale):
  - Robot "Charlie": geared DC drive with timing belts, non-backdrivable, high friction; 100 Hz control; f_n ≈ 1.13 Hz.
  - Result: limit cycle reduced from 220° wheel / 15° pitch to 9.9° / 1.3° in 10 s.
  - Algorithm window n should be 5–15 natural periods. Below 5, V_fc cycles instead of converging. The noise threshold is set to the average noise level of the power product, and the detection threshold to 2–4× that.
  - The authors also say that "papers detailing the construction of IP balancing machines describe friction issues in passing … or find solutions with better hardware design".
  - Source: [Vasudevan et al. 2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf)
- A follow-up design paper from the same group includes limit-cycle compensation among its design studies. — [Vasudevan et al., JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf) (not read in full)
- Durdevic & Yang 2013 (IEEE SSRR, Aalborg):
  - Backlash is detected from a change of platform velocity direction, which moves the system from contact mode to backlash mode. The gap angle is estimated as max backlash angle minus measured motor travel.
  - Gap-crossing law u = (u_max/θ_b,max)·θ_b gives "more power at the beginning … and decrease as the backlash angle becomes smaller".
  - A tilt-dependent weighting is needed because the backlash controller otherwise interrupted stabilisation at larger angles.
  - Peak-to-peak tilt was halved.
  - Their summary of general remedies: a better or zero-backlash gear train (expensive), adaptive control, dedicated torque compensation, switching control, or nonlinear control.
  - Source: [Durdevic & Yang 2013](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf)
- Friction-induced limit cycles in pendulum-cart systems are analysed in Olsson's thesis (Lund 1996) and Campbell et al. (JDSMC 2008). The Armstrong-Hélouvry et al. survey (Automatica 1994) covers friction compensation practice. — as cited in [Vasudevan et al. 2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf) (not read directly)
- A pendulum-cart study models backlash as a nonlinear spring with a dead zone and reports that backlash causes oscillations around the equilibrium (phase-space simulation, not DF). — [core.ac.uk 9841124](https://core.ac.uk/download/9841124.pdf) (search snippet only)

### Inferences
- For this car, the cheapest experiments the literature points to:
  1. Sweep the deadband compensation down to 0 as well as up, and use the power-sign test to see which side of optimal it is on.
  2. Soften the sign() switch near zero command.
  3. Reduce speed-feedback noise (longer speed window or heavier LPF) so the outer loop does not re-excite the gear gap every few samples.
  4. Add a small position integral for drift.
  5. Check gear mesh and backlash mechanically, since gear-train changes are the most often reported "actually worked" fix.
- A Durdevic-style gap controller needs a backlash-angle estimate. The motor-side encoder (if the 2050-count encoder is on the motor shaft before the gearbox) could provide it, which is possible here but adds complexity. Try it only if the simpler steps fail.

### Gaps
- No describing-function analysis of backlash or dead-zone limit cycles specific to two-wheel balancing robots was found. Searches returned only inertia-wheel-pendulum DF work and generic backlash surveys.
- Not determined whether the user's encoder is motor-side or wheel-side, which matters for backlash observability (and for the counts-per-wheel-rev assumption used in the numbers above).
