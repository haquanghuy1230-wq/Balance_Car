# Motor and driver nonlinearities in small two-wheeled balancing robots (brushed DC gearmotors 6–12 V, 25–37 mm)

Car context: GA25-370 12 V 130 rpm, encoder about 2050 counts per wheel rev (4x), wheel likely 65 mm, DRV8871 at 20 kHz in slow decay, 3S Li-ion with no voltage sensing, duty capped at 60%. Measured: starts at 2.8% duty with the wheels lifted, but needs about 22% duty on the ground (holds a lean at 10–12.5%). Reversal takes about 100–150 ms. About 4500 counts/s at 100% duty. Deadband offset is ±100/3600.

## 1. Is the GA25-370 130 rpm adequately sized? (rpm, torque, gear ratio)

### Takeaway
GA25-370 12 V 130 rpm listings give a stall torque of only about 2–3.6 kg·cm (0.2–0.35 N·m) at 12 V, and the listings disagree with each other. The wheel top speed is about 0.45 m/s with a 65 mm wheel, and about 0.27 m/s under the 60% cap. Pololu's reference balancer has about 3x that speed. This motor is on the low-speed/low-headroom side for balancing. Torque is probably fine for a light car, but speed headroom for catching a fall is small, especially with the 60% cap.

### Cited Findings
- 25GA370 12 V 130 rpm listing (KitsGuru): rated current 0.3 A, rated torque 1 kg·cm, stall torque 3.6 kg·cm, stall current 1.3 A. The rated speed is given as 100 rpm, which is inconsistent with the 130 rpm label. — [KitsGuru listing](https://kitsguru.com/products/25ga370-dc-12v-130rpm-reduction-motor-high-torque) (seen via search snippet; the page itself returned HTTP 429)
- Robu.in 25GA-370 12 V/130 rpm: rated torque 0.5 kg·cm, stall torque 2 kg·cm, max load current 300 mA. — [Robu.in](https://stg.robu.in/?p=130293); RobotShop's Aslong GA25-370 130 rpm listing says "1 kg·cm" in its title but "Maximum Torque: 9 kg/cm" in the body (inconsistent). — [RobotShop](https://www.robotshop.com/products/aslong-motor-25d-12v-130rpm-1kgcm-brushed-dc-gear-motor-w-encoder)
- MG513 (used in MiniBalance-type cars), motor-only constants: L = 4.45 mH, Ke = 0.00103 V/rpm, Ra = 2.3 Ω ± 0.5, Kt = 0.00984 N·m/A. Multiply by the gear ratio at the output. No per-ratio no-load speed or stall torque is given. — [ElectroDragon MG513](https://w2.electrodragon.com/Tech-dat/acturator-dat/motor-dat/motor-brushed-dat/Motor-reduction-Gear-dat/MG513-dat/MG513-dat.md). From these, a 1:30 gearbox gives an output Kt of about 0.295 N·m/A (the arithmetic is mine).
- Pololu Balboa reference balancer: recommends 50:1 motors (625 rpm at 6 V, about 750 rpm at 7.2 V) with 45:21 external gears, giving about 350 rpm at the wheel. Estimated top speeds are about 1.3 m/s (70 mm wheels), 1.5 m/s (80 mm) and 1.6 m/s (90 mm). "If the robot is at top speed and falls forward, it cannot recover". Too little speed or torque limits recovery manoeuvres, and too much speed leaves too little torque for acceleration. 80 mm wheels are the recommended default. — [Pololu blog 662](https://www.pololu.com/blog/662/how-to-make-a-balboa-robot-balance-part-1-selecting-mechanical-parts)
- Gear-ratio rule of thumb: torque is roughly proportional to the ratio and speed inversely proportional. Too high a ratio leaves too little speed to stay balanced, and too low a ratio leaves too little torque. — [Pololu forum: DC gearmotor selection for balancing robot](https://forum.pololu.com/t/dc-gearmotor-selection-for-balancing-robot/14530)
- Torque sizing method from a forum: holding torque at the tilt limit is m·g·l·sin(θ), for example 0.12 m × 0.6 kg × 9.81 × sin 40° = 0.454 N·m. Divide that by 2 motors and apply a "strong factor-of-safety". — [Pololu forum: choosing right motors](https://forum.pololu.com/t/choosing-right-motors-for-self-balancing-robot/18425)
- Vasudevan et al. (JMR 2015): at low gear ratios, very large gains are needed (insufficient torque). Higher gearing improves disturbance rejection in simulation, comparing 200:1 with 50:1. "In practice", however, large-ratio gearboxes add friction and backlash, "resulting in limit cycling and backlash chattering". — [Vasudevan, Dollar, Morrell, JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)

### Inferences
- The car's measured 4500 counts/s at 100% duty ÷ 2050 counts/rev = 2.2 rev/s = 132 rpm. This matches the 130 rpm rating, so the encoder scaling and the motor are consistent. With a 65 mm wheel, v_max ≈ π·0.065·2.2 ≈ 0.45 m/s at no load. The 60% cap gives about 0.27 m/s. That is roughly 1/3 to 1/5 of Pololu's recommended balancer's top speed.
- Stall torque per motor at 12 V is about 0.2–0.35 N·m per the listings. At 60% duty on 11.1 V it is about 0.55× that, roughly 0.11–0.19 N·m per motor. Two motors give about 0.22–0.38 N·m total. Whether that suffices depends on the car's m·g·l, which was not measured. Compute m·g·l·sin(θ_max) for the actual car and compare.
- Motor torque falls linearly from stall to zero at no-load speed. Near 0.27–0.45 m/s, almost no torque is left for catching a fall. Low rpm and a low duty cap compound each other.

### Gaps
- No authoritative manufacturer datasheet for GA25-370 12 V 130 rpm was found. Vendor listings conflict (2–3.6 kg·cm stall, 9 kg·cm in one), and the gear ratio (probably about 1:34 or 1:35) was not confirmed.
- MG513 1:30 and JGB37-520 no-load speed and stall torque figures were not found in reliable sources. The commonly quoted "MG513P30 12 V, 366 rpm" could not be verified.
- No source gives a numeric "recommended rpm for balance cars" beyond the Pololu Balboa example (about 350 rpm wheel speed, 1.3–1.6 m/s).

## 2. Stiction and dead-zone compensation techniques

### Takeaway
The standard fix is a constant offset with the sign of the command, u = u_c + u0·sign(u_c). Both under- and over-compensation cause limit cycles. Vasudevan auto-tunes the offset from power-flow observations. Others add hysteresis (Akesson). No source found gives dithering or smoothed-sign recipes specifically for balance cars.

### Cited Findings
- A two-wheeled inverted pendulum (Fici & Ducard) with 49.86:1 gearbox, 4 cm wheel radius, 0.368 kg body and RM = 12 Ω notes: "The DC motors exhibit a dead-zone … due to static friction and gearbox losses." Compensation: "the voltage applied to the motors is augmented by a constant offset u0 having the same sign as the commanded input", with u0 = 0.625 V. The LQR output is saturated at ±2.2 V. — [Fici & Ducard, arXiv 2607.07231](https://arxiv.org/pdf/2607.07231)
- Vasudevan et al.: control law V = V_uc + V_fc·sign(V_uc). The most common source of limit cycles is friction. Under-estimated V_fc causes limit cycles, and so does over-estimated V_fc, but of a different nature (power products almost uniformly distributed above and below zero). Their algorithm raises V_fc when power flows in quadrants I/II and lowers it when the power products are symmetric about zero and exceed a threshold. Most model-based friction compensation is "complex and depend[s] on numerical values of frictional parameters". — [Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)
- The same paper cites prior work: "Akesson et al. [7] describe the addition of a hysteresis based friction compensation term … to avoid limit cycling", and "Grasser et al. [5] … describe the presence of backlash chattering on higher gains". — [Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)
- Mismatched low-pass cutoffs between the pitch-rate filter and the wheel-velocity filter cause limit cycles and instability. The experiment used 9.69 Hz against 28.6 Hz, and matched cutoffs were fine. — [Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)
- Soft visco-elastic tires add tire–ground damping and measurably reduce limit cycles. — [Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)
- General inverted-pendulum friction analysis: compensation reduces the amplitude of friction limit cycles but does not eliminate them. — [Campbell et al. preprint, U. Waterloo](https://math.uwaterloo.ca/~sacampbe/preprints/fric2.pdf) (search summary only, not read in full)
- Gearbox backdrive threshold example from a different system: a geared actuator only moved above 37.2% PWM, attributed to gearbox back-drive force. — [arXiv 2003.11598 (hand exoskeleton)](https://arxiv.org/pdf/2003.11598)
- Voltage-scaled minimum-effort floors can make a settled axis spin or move. An XRP MicroPython PR adds voltage compensation together with a minimum-effort parameter. — [Open-STEM XRP PR #104](https://github.com/Open-STEM/XRP_MicroPython/pull/104) (search summary)

### Inferences
- The car's numbers suggest load-dependent gearbox friction: 2.8% lifted versus about 22% on the ground. When the car leans, the gearbox transmits the body's gravity torque, and gear-mesh Coulomb friction grows with transmitted load. The car "holding a lean" at 350–450 duty, with the wheels not turning, also fits this: the gearbox is partly self-locking or stiction-held, and motor torque plus gear stiction balance the body. A fixed ±100 offset (the lifted-wheel value) under-compensates the loaded breakaway by a large factor. Raising it all the way to about 800 would over-compensate running friction. Per Vasudevan, both cause limit cycles.
- A practical structure, consistent with Vasudevan and Akesson but not a sourced recipe: (a) a modest fixed offset near the *running* friction level; (b) a dead band or hysteresis on sign(u) so the offset does not flip on noise near zero; (c) optionally, the Vasudevan-style auto-tune or manual tuning of u0 by watching whether oscillation is the under-compensated (large slow orbits) or over-compensated (fast symmetric chatter) type.
- At 20 kHz, the 220 ns DRV8871 dead time is about 0.44% of the period, and the minimum detectable pulse of about 0.8 µs is about 1.6% duty. Both are small compared with the 22% mechanical dead zone, so the driver is not the dominant cause.

### Gaps
- No source specific to balance cars was found for dithering, separate breakaway and running friction (Stribeck) feedforward, or smoothed sign / tanh(u/ε) compensation with numbers. The MiniBalance dead-zone code and values were not retrieved, and Chinese search results were thin.
- The friction-compensation paper by Dai et al. (BIT) was only seen as a title. Its method is unknown.

## 3. Gearbox backlash effects and mitigations

### Takeaway
Backlash causes "backlash chattering" that limits the maximum usable gain. It grows with stage count, not strictly with ratio. Planetary or tight gears, soft tires and lower gains reduce it, and no software cure was found in sources.

### Cited Findings
- "Backlash chattering in WIP gearboxes is a phenomenon that limits the maximum achievable stable gain". High-ratio gearing "is prone to backlash chattering and limit cycling". — [Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)
- Grasser et al. (JOE robot) observed backlash chattering at higher gains, cited in the same paper. — [Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)
- Planetary gearboxes typically have less backlash. One user found a 20.4:1 gearmotor had more backlash than a 30:1, and moving to 34:1 adds a stage (4→5), which probably increases backlash. — [Pololu forum (search summary)](https://forum.pololu.com/t/backlash-37d-gear-motor-with-19-1-ratio/7777)
- Measured example: a 1:18 gearbox had about 1.3° backlash at the output (about 22° at the motor side). — [AAU paper 2013SSRR](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf) (search summary)
- Tight-fitting gears give less backlash but more friction ("harder to control"). Loose gears give more backlash. — [Pololu blog 662](https://www.pololu.com/blog/662/how-to-make-a-balboa-robot-balance-part-1-selecting-mechanical-parts)

### Inferences
- The car's 100–150 ms reversal time includes crossing the backlash gap plus the mechanical time constant plus stiction breakaway. With a wheel encoder mounted on the motor shaft, backlash is invisible to the encoder (the motor turns, the wheel does not), so wheel-speed feedback misleads during reversals.
- Mitigations consistent with sources: keep the PD gains below the chatter threshold, use soft tires, avoid adding extra gear stages, and avoid frequent zero crossings. A small speed-loop bias or a lean setpoint tweak can keep the motor loaded on one side of the backlash (an inference, not sourced).

### Gaps
- No backlash figure for GA25-370 gearboxes was found. It can be measured by holding the motor shaft and rocking the wheel.

## 4. DRV8871 specifics (decay mode, ILIM, PWM frequency)

### Takeaway
The DRV8871 works from 6.5 to 45 V with a PWM input of up to 200 kHz, 565 mΩ R_DS(on) (HS+LS) and 220 ns dead time. TI recommends PWM between drive and brake (slow decay). The current limit is I_TRIP = 64 kV / R_ILIM, enforced by 25 µs slow-decay off-times. The coast state (0,0) puts the chip to sleep after 1 ms. 20 kHz slow decay is a correct, near-linear choice.

### Cited Findings (all from the [TI DRV8871 datasheet](https://www.ti.com/lit/ds/symlink/drv8871.pdf), retrieved and text-extracted)
- VM 6.5–45 V. Peak output 3.6 A. Typical R_DS(on) HS 307 mΩ, LS 258 mΩ (565 mΩ total) at 24 V, 1 A, 25 kHz.
- f_PWM 0–200 kHz. Input pulses need at least 800 ns (typically 400 ns), so at 200 kHz the usable duty range is 16–84%.
- Propagation delay t_PD 0.7 µs typ (1 µs max). Dead time t_DEAD 220 ns.
- Truth table: IN1=IN2=0 is coast/Hi-Z, and "sleep entered after 1 ms". 1/0 is forward. 0/1 is reverse. 1/1 is "Brake; low-side slow decay".
- "When using PWM, it typically works best to switch between driving and braking", for example forward with IN1=1 and IN2 PWM'd between 0 and 1. Coast offers "fast current decay".
- Current regulation: I_TRIP(A) = V_ILIM / R_ILIM, with V_ILIM = 64 kV typ (59–69 kV). Example: 32 kΩ gives 2 A. R_ILIM must be at least 15 kΩ. On trip, the chip enables both low-side FETs (slow decay) for t_OFF of about 25 µs. Without regulation, use 15–18 kΩ for up to 3.6 A peak for "a few hundred milliseconds". OCP or TSD causes a shutdown of about 3 ms (t_RETRY).
- UVLO: VM falling threshold 6.1 V typ (6.4 V max).
- The datasheet's design example uses 5 kHz PWM, I_TRIP 2.1 A and R_ILIM 30 kΩ.
- TI SLVA321: slow decay on a DC motor shorts the winding, "collapses the Back EMF" and gives a quick rotor stop. "Fast/slow" refer to current decay, not motor speed. — [TI SLVA321](https://www.ti.com/lit/SLVA321)
- TI E2E forum: slow decay gives higher average current, and so more torque, at the same duty. Fast decay (bipolar) gives about zero average voltage at 50% duty in continuous conduction and halves the resolution. In coast mode, higher duty is needed for the same rpm. — [TI E2E DRV8833 PWM control](https://e2e.ti.com/support/motor-drivers/f/motor-drivers-forum/251780/drv8833-pwm-control) (forum, informal)

### Inferences
- With slow decay and continuous current, average terminal voltage ≈ D·V_bat, so the speed-versus-duty relation is close to linear. Fast decay at low duty tends to give discontinuous current and a larger effective dead zone, so keep slow decay.
- R_ILIM must be checked on the car's board. With GA25 stall current around 1.3 A (per the listing), an R_ILIM above about 49 kΩ (I_TRIP below 1.3 A) would cap breakaway torque and could mimic the "needs 22% to start on the ground" symptom.
- If firmware writes 0/0 (coast) at zero command, the chip sleeps after 1 ms and needs wake time (t_ON in the datasheet). Prefer 1/1 (brake) at zero.
- A pulse of at least 0.8 µs at 20 kHz means about 1.6% duty is the minimum reliable command (about 58/3600). This is irrelevant above the dead zone.

### Gaps
- The exact wake time from sleep (t_ON) was not extracted. The car's R_ILIM value is unknown.

## 5. Battery voltage sag and compensation

### Takeaway
Motor torque at a given duty and stall speed both scale with V_bat. A 3S pack going from 12.6 V to 10.5 V loses about 17% of torque and top speed at a fixed duty, and about 29% at a 9.0 V cutoff. The standard fix is to measure V_bat (divider + ADC, low-pass filtered) and scale the duty by V_ref/V_bat.

### Cited Findings
- Li-ion 18650: 3.6–3.7 V nominal, 4.2 V full. The cutoff is 2.5 V (Panasonic NCR18650B), 2.75 V (Samsung ICR18650-26J) or 3.0 V (Sandia, applied-ee for LCO). — [Panasonic NCR18650B](https://e2e.ti.com/cfs-file/__key/communityserver-discussions-components-files/196/Panasonic-NCR18650B-datasheet.pdf); [Samsung ICR18650-26J](https://e2e.ti.com/cfs-file/__key/communityserver-discussions-components-files/196/ICR18650_2D00_26J_2D00_Samsung.pdf); [applied-ee cell ratings](https://applied-ee.github.io/embedded/docs/power-battery/li-ion-integration/cell-selection-and-ratings/)
- Sag = I·R_int. A fresh INR18650-25R (about 20 mΩ) drops about 100 mV at 5 A per cell. Aged cells at 60–80 mΩ drop 300–400 mV. — [applied-ee](https://applied-ee.github.io/embedded/docs/power-battery/li-ion-integration/cell-selection-and-ratings/)
- Crazyflie: the battery voltage is low-pass filtered, and PWM = max PWM × (required motor voltage / battery voltage). — [Bitcraze battery compensation](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/battery_compensation/)
- A motor sysid guide scales PWM by V_cal/V_now, for example 4.0/3.5 = 1.14×, and notes the need for an ADC divider. — [Óbuda motor sysid](https://www.aut.uni-obuda.hu/es/Embedded%20Systems/Reference/07-data-analysis/motor-sysid)
- A balancing-robot lab found that a 0.3 V drop made the difference between immediate failure and stable balancing, and recommends real-time voltage scaling of the PID output. — [Cornell MAE4190 lab 12](https://rdex499.github.io/mae4190/labs/lab12/) (search summary)
- Forum discussion on whether balancing PID values become obsolete as the battery drains. — [RobotShop community](https://community.robotshop.com/forum/t/does-balancing-robot-pid-values-become-obsolete-as-motor-battery-diminishes/12124)

### Inferences
- The DC motor gives τ_stall ∝ D·V/R and ω_0 ∝ D·V/Ke. From 12.6 V to 10.5 V, the loss is 1 − 10.5/12.6 = 16.7%. From 12.6 V to 9.0 V (3.0 V/cell), it is 28.6%. Under load the sag adds to this. Three cells × (0.1–0.4 V) at a few amps adds 0.3–1.2 V of transient dip.
- The PD gains in duty units are effectively multiplied by V_bat/12.6. Gains tuned on a fresh pack are therefore about 17–29% weaker when it is low. The dead-zone offset in duty terms also needs to grow as the voltage drops (offset_volts / V_bat).
- With no voltage sensing on this car, this is an uncontrolled gain variation. A resistor divider to an ADC pin with duty_cmd × (V_ref/V_bat) is the minimal fix, and it should be clamped so the duty cap still holds.

### Gaps
- The car's actual cells and internal resistance are unknown. The load sag at stall-level current was not measured.

## 6. Effect of a duty cap (for example 60%) on recoverable tilt and disturbance rejection

### Takeaway
Saturation directly shrinks the region of attraction: the controller can only recover tilts whose required torque or speed lies within the capped actuator range. A 60% cap removes about 40% of both stall torque and top speed.

### Cited Findings
- Fici & Ducard model the TWIP with input saturation of ±2.2 V and compute the region of attraction under that saturated LQR. Input saturation directly shapes the region of attraction, and Monte Carlo and hardware experiments matched it. — [arXiv 2607.07231](https://arxiv.org/pdf/2607.07231)
- Pololu: at top speed, a forward fall cannot be recovered. Too little speed or torque limits recovery manoeuvres. — [Pololu blog 662](https://www.pololu.com/blog/662/how-to-make-a-balboa-robot-balance-part-1-selecting-mechanical-parts)
- Vasudevan: insufficient actuator torque requires very large gains to stabilise. — [Vasudevan JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)

### Inferences
- For the car: max holdable static tilt is θ where m·g·l·sin(θ) = 2·τ_avail. τ_avail is about 0.6 × (V_bat/12) × τ_stall,12V minus friction, minus the speed-dependent loss (τ falls linearly to 0 at no-load speed, which is only about 0.27 m/s under the cap). With a 22% effective dead zone, only about 38% duty (22% to 60%) remains as useful control range. That is about 0.6 of the capped range, so roughly 0.38 of full actuator authority, before voltage sag.
- This combination explains the reported symptom. The car holds a lean at 10–12.5% duty and does not move until 22%, so it lacks fine authority near upright. When it does move, it hits the cap quickly. Raising the cap (for example to 80–90%, with a current limit via R_ILIM for safety) and adding voltage compensation would increase the region of attraction more than any gain tuning.

### Gaps
- No source quantifying "duty cap X% → recoverable angle Y°" for small balance cars was found. It depends on the car's mass, CoM height and wheel radius, which must be computed per car.
