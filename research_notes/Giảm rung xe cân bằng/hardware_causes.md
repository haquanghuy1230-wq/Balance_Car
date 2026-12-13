# Hardware causes of standstill jitter: mechanics, driver, IMU, power

Scope: the car in this repo. Blue Pill STM32F103, MPU6050 (GY-521) at 200 Hz, CF_ALPHA 0.997, GA25-370-class 130 rpm gear motors with motor-side hall encoders (~2050 counts per wheel rev, so **5.69 counts per degree of wheel rotation** and ~0.1 mm per count on a 65 mm wheel), DRV8871 at 20 kHz drive/brake (slow decay), 3S 18650, ST-Link attached and powering the MCU. Symptom after runs 54–58: no drift (±5 mm), pitch sd 0.4–0.5°, period ~0.33 s, duty changes sign ~8 times/s, wheels jerk a few mm, plus a 6–10 Hz component of 0.1–0.15°.

Facts checked in the repo (read-only):
- `Src/mpu6050.c:29`: `REG_CONFIG = 0x03`, so DLPF_CFG 3 (accel 44 Hz, gyro 42 Hz), gyro rate 1 kHz, SMPLRT_DIV 4 → 200 Hz. Gyro ±500 °/s, accel ±2 g.
- `Src/motor.c`, `Inc/motor.h`: duty > 0 sets IN1 = 1 with IN2 PWM'd (drive/brake = slow decay). **duty == 0 writes IN1 = IN2 = 0 (coast).** Full scale is ARR+1 = **3600**, and MOTOR_DUTY_MAX 2160 is a 60 % cap. The brief's "0–2160 full scale" is therefore the cap, not 100 %. The 93-duty friction is 2.6 % of full scale, and 120–160 duty is 3.3–4.4 %.
- `Src/balance.c:66-67`: when |u| ≥ 1 the deadband (100) is added, so the output jumps from 0 to ±101. duty == 0 (coast) happens only for |u| < 1, which is rare while armed.
- `Src/main.c:46,334`: complementary filter, CF_ALPHA 0.997 (τ ≈ 1.66 s, accel crossover ≈ 0.096 Hz), accel angle atan2(ax, az).
- Logger (`Src/main.c:135-141`): 200 Hz records of pitch (0.01°), duty, per-step encoder counts dl/dr, state and sp_off. `log_read.sh start` records 3 s without arming, so it can capture hand tests.
- README line 152: the MCU is powered from the ST-Link over a short cable, and this cable pulls on the car when it drifts.

## Q1. Gearbox backlash: size in cheap gear motors, how it drives the limit cycle, how to measure it, how to fix it

### Takeaway
I found no published backlash figure for GA25/JGA25-370 or JGB37-520 motors. Measured and estimated values for similar spur gear motors are **about 1.3° to "a couple of degrees"** at the output. That is the same size as this car's pitch swing (sd 0.45°, so a sine of about ±0.64°, or 1.3° peak to peak). Backlash is therefore the most likely hardware driver of the 0.33 s cycle. It costs nothing to measure with a hand-tilt test logged by the existing logger. The free fix (tighten the gearbox, mount and hub screws) should come before any motor swap.

### Cited Findings
- No backlash spec for the JGA25-370 appears in vendor listings. The only datasheet figure found is a Chinese 25GA-370 sheet listing "虚位" (play) as **0.05–0.5 mm**, a linear value whose measuring radius is not stated. — [search summary, 25GA-370 datasheet via rcdrone.top / seeedstudio listings](https://files.seeedstudio.com/Bazaar/product_pdf/114090046.pdf) (search summary; the figure was not seen in the full text)
- Pololu has "not characterized the backlash of our gearmotors". For the 37D class they "expect there to be a couple degrees of backlash on the output shaft". — [Pololu forum 7412](https://forum.pololu.com/t/backlash-for-gearmotor-37dx52l-mm-with-64-cpr-encoder/7412) (search summary)
- A balance-robot builder found that high output-shaft backlash on a 4-stage 25D 20.4:1 motor "was causing the controller to oscillate a lot". A 3-stage 37D 30:1 motor "simplified the controller design a lot". Pololu's advice: backlash grows with stage count, so a 34:1 (5-stage) motor "would probably result in a larger backlash". Also "you should definitely tighten the screws down", because loose gearbox screws give poor mesh, and check the pinion for damaged teeth. — [Pololu forum 14530](https://forum.pololu.com/t/dc-gearmotor-selection-for-balancing-robot/14530)
- Measured on a two-wheel balancing robot with 1:18 gear motors: **1.3° at the gear output (22° at the motor side)**. A linear LQR gave "violent oscillations" up to 0.4 rad p-p, and the PID oscillated "mainly due to the backlash effect". A hybrid controller that crosses the gap at full power halved the oscillation. — [Durdevic & Yang, IEEE SSRR 2013](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf)
- "Even if gains are chosen to be LQR stable, the robot exhibits limit cycling in both the wheel position and pendulum angular position. Friction and other non-linearities in the drive train contribute to this limit cycle." — [Vasudevan, Dollar & Morrell, ASME DSCC 2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf)
- High-ratio gearboxes add friction and backlash, "resulting in limit cycling and backlash chattering". Backlash chattering "limits the maximum achievable stable gain". — [Vasudevan, Dollar & Morrell, JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf)
- Backlash modelled as a nonlinear spring in a balancing system: for some gains, both the equilibria and a limit cycle are stable. — [Kollar, Stepan & Hogan 1999 (core.ac.uk)](https://core.ac.uk/download/9841124.pdf) (search summary)
- Backlash is a general source of "instability, limit cycles" in closed loops. Relay feedback can identify the gap. — [Backlash identification in two-mass systems, arXiv 1802.06246](https://ar5iv.arxiv.org/html/1802.06246) (search summary)
- Planetary gearboxes "typically" have lower backlash than spur gearboxes, which is recommended for balancing robots. Rigid chassis matters. — [SparkFun balance-bot write-up](https://sparkfun.com/news/2607) (search summary)
- Tight gears give less backlash but more friction ("harder to control"). — [Pololu blog 662, Balboa part 1](https://www.pololu.com/blog/662/how-to-make-a-balboa-robot-balance-part-1-selecting-mechanical-parts) (via earlier project notes)
- Backlash is measured at the output shaft with the input held rigid, in degrees or arcminutes. Radial and axial shaft play is a separate defect and should be measured separately. — [Oriental Motor: backlash vs lost motion](https://blog.orientalmotor.com/gear-basics-backlash-vs-lost-motion); [fabrico.io gearbox backlash measurement](https://www.fabrico.io/tr/blog/gearbox-backlash-measurement/) (search summary)
- A 2025 low-cost robot cancels gear backlash with a feed-forward "backlash bias", an opposing preload between two motors, and uses dither against stiction. — [AhaRobot, arXiv 2503.10070](https://arxiv.org/pdf/2503.10070) (search summary, via earlier project notes)

### Inferences
**Why backlash matches the symptom on this car.**
- The hall encoder sits on the motor shaft and the gearbox case is fixed to the body. With the wheel on the ground, the body can rotate relative to the wheel by the full output backlash b while the motor shaft, and so the encoder and the motor torque, stay disengaged. Inside the gap no torque reaches the ground, so the body falls freely through about b degrees, then the gears hit and the motor pushes back.
- b ≈ 1.3–2° gives a free pitch range of ±0.65–1°. The measured cycle is ±0.64° (1.3° p-p). The match is suggestive, not proof.
- Wheel jerks of "a few mm" are 20–50 counts, or 3.5–9° of output rotation. That is several times b, so the wheel does transmit real torque each half-cycle. This fits the earlier finding that the jitter is "a lightly damped loop excited by backlash" rather than a pure backlash relay cycle (`research_notes/Cấu hình tốt nhất và bộ lọc/control_optimization.md`).
- Duty flipping sign ~8 times/s at a 3 Hz cycle is about 2.7 flips per cycle. Each flip crosses the gap once, giving one impact per half-cycle plus extra chatter flips. This is the signature of zero-crossing through a dead zone.
- Additional lost motion to look for on top of the gearbox: wheel hub set screw on the D-flat, a hex coupler, or a loose wheel adaptor. In hobby builds these often add more play than the gears (an inference, no source found).

**Likelihood for this car: high.**

**Measurement procedures, cheapest first.**
1. *Hand rock, wheels up (5 min, no tools).* Motor unpowered (disarmed). Hold the body and rock one wheel gently with fingertip force between the two soft stops; the motor's friction and cogging hold the motor shaft. Mark the tyre against a fixed pointer, or measure rim travel with a ruler. b(°) = travel / (π·65 mm) · 360, so **1 mm at the rim ≈ 1.76°**.
   - Check with `watch.sh` or a live SWD read that enc_left/right do not change while rocking. If they change, the motor shaft turned, and the reading is not pure backlash.
   - Separately, wiggle the wheel radially and axially. That play is bearing or hub play, a different defect.
   - Do both wheels. A left/right difference also produces yaw chatter.
2. *On-ground tilt test, logged (10 min, best quantitative test).* Car disarmed on the floor, wheels chocked (books, or fingers pressing the tyres to the floor). Start `log_read.sh start` (3 s at 200 Hz) and slowly tilt the body by hand ±2–3° back and forth 1–2 times.
   - Plot cumulative dl (and dr) against pitch. The result is a hysteresis loop. Its flat part, where pitch changes and counts do not, has a width equal to the **output backlash in degrees**.
   - Built-in self-check: on the sloped part the gear train is engaged and the motor is back-driven, so the slope must be close to **5.69 counts per degree** (wheel fixed, body rotating). A different slope means the wheel rolled or slipped.
   - Caveat: back-driving a ~1:40-class gear motor through the body needs some force. Tilt slowly so the CF pitch is accurate (gyro-dominated, fine at <1 Hz).
3. *In the existing run logs (free, no hardware).* In run58/run59, after each duty sign change, count the steps in which dl/dr stay at 0 or small before a burst. Motor-side counts traversed at low torque before pitch responds give an estimate of the gap. This is indirect, because the encoder shows the motor crossing the gap quickly at low load. Use it only to cross-check method 2.
4. *Wheels-up reversal with `motor_test.sh`.* Run e.g. +150 duty for 300 ms, then −150. It measures motor-side stiction and reversal time but **cannot** see backlash, because there is no wheel-side sensor. A phone slow-motion video of a mark on the wheel next to the motor can add the wheel side (inference).

**Fixes (cost / effort / expected payoff).**
- *Tighten everything (free, 15–30 min, first step):* gearbox case screws (Pololu forum), motor mount screws, and wheel hub set screws. Put the set screw on the D-flat and add thread-locker. Re-measure with method 1 or 2 after each step.
- *Grease and run-in (cheap):* no source found on whether thicker gear grease reduces chatter. Treat it as a gap.
- *Keep the gear train loaded (firmware, user's decision):* an AhaRobot-style preload (left +b, right −b, below ground breakaway so the car does not spin) would keep each gear train on one flank. This is untested on a balance bot and risks yaw creep. The backlash-inverse "play operator" and gap-crossing methods were already simulated in the earlier notes (~20–30 % less duty, small pitch gain).
- *Replace the motors (≈$15–40 a pair, a day of work):* justified only if method 2 shows more than about 2° after tightening. Choose fewer gear stages (a lower ratio of the same family, if speed allows) or a planetary gearbox (SparkFun, Pololu forum). Re-tuning is needed afterwards.
- *Belt drive / anti-backlash gears:* no hobby-scale source with numbers was found. It is a frame redesign, with low payoff per hour for a student build.

### Gaps
- No manufacturer backlash figure for GA25/JGA25-370 or JGB37-520 was found. The 0.05–0.5 mm figure is from a search snippet with no stated radius.
- Whether this car's gearbox is 4 or 5 stages (and its exact ratio) is unknown. 2050 counts/rev with an 11-PPR × 4 hall gives a ratio near 1:47, but the hall PPR was not confirmed.
- No source quantifies how much tightening gearbox screws reduces backlash on these motors.

## Q2. Driver decay mode and PWM frequency (DRV8871): effect on low-speed torque linearity, deadband and reversals

### Takeaway
The current setup (20 kHz, drive/brake = slow decay) is what TI recommends and is the more linear choice at low speed. The driver's own dead time and minimum pulse are about 0.4 % and 1.6 % of the period, far below the 2.6–4.4 % friction dead zone. **Decay mode and PWM frequency are unlikely contributors.** The only oddity is that duty == 0 writes coast (0/0), which puts the chip to sleep after 1 ms. This rarely happens while armed, because the deadband jumps the output past zero.

### Cited Findings
- DRV8871 truth table: 0/0 = coast, outputs Hi-Z, "sleep entered after 1 ms". 1/0 = forward, 0/1 = reverse, 1/1 = "Brake; low-side slow decay". "When using PWM, it typically works best to switch between driving and braking". Coast offers "fast current decay". — [TI DRV8871 datasheet, bridge control](https://ti.com/document-viewer/DRV8871/datasheet/bridge-control-section-4)
- DRV8871 numbers (from the earlier project notes' text extraction of the datasheet):
  - f_PWM 0–200 kHz.
  - Minimum input pulse ~800 ns (400 ns typ).
  - t_PD 0.7 µs typ; dead time 220 ns.
  - R_DS(on) 565 mΩ (HS + LS).
  - I_TRIP = 64 kV / R_ILIM, with 25 µs slow-decay off-time on trip.
  - UVLO 6.1 V falling.
  — [TI DRV8871 datasheet](https://www.ti.com/lit/ds/symlink/drv8871.pdf) (via `research_notes/Tinh chỉnh xe cân bằng hai bánh/motor_nonlinearities_and_drivers.md`; this session could not re-extract the encrypted PDF)
- Adafruit's DRV8871 breakout ships with R_LIM = 30 kΩ, "~2A current limit". — [Adafruit learn guide](https://learn.adafruit.com/adafruit-drv8871-brushed-dc-motor-driver-breakout?view=all)
- Slow decay shorts the winding and "collapses the Back EMF", giving a quick rotor stop. — [TI SLVA321](https://www.ti.com/lit/SLVA321) (via earlier notes)
- Slow decay gives higher average current, and so more torque, at the same duty. In coast (fast-decay) mode, more duty is needed for the same rpm. — [TI E2E DRV8833 PWM thread](https://e2e.ti.com/support/motor-drivers/f/motor-drivers-forum/251780/drv8833-pwm-control) (forum, informal)
- Fast decay has the highest current ripple of the decay modes, and current falls much faster than in slow decay. — [TI DRV8881 datasheet, fast decay](https://www.ti.com/document-viewer/DRV8881/datasheet/mode-2-fast-decay-slvsd192383) (different chip, general context)

### Inferences
- **Linearity.** In drive/brake PWM with continuous current, the average terminal voltage is about D·V_bat whatever the current direction. The motor then behaves like a voltage source with back-EMF damping (k_e²/R). The car's wheels-up line, 93 duty + 0.77 duty per count/s, is consistent with this: linear plus a constant friction offset. In drive/coast, current goes discontinuous at low duty, the speed–duty curve bends, and back-EMF braking is lost during the off-time. That gives a larger effective dead zone and less natural damping, which is worse for a limit cycle. **Keep slow decay.**
- **Slow decay versus coast for jitter.** Slow decay adds speed-proportional electrical braking every off-period. That damping opposes the wheel freewheeling through the jitter, which helps. Coast would let the wheel spin freely across the gap.
- **The duty == 0 coast state** happens only when |u| < 1 while armed, which is rare. It matters at disarm and in `motor_test.sh` stops: the wheel coasts and the chip sleeps, and wake-up takes some time (t_WAKE not extracted). Writing 1/1 (brake) at zero would be marginally cleaner. Low priority, firmware, user's decision.
- **Current limit.** Standstill duty of a few hundred counts (≈10 % of 12 V ≈ 1.2 V) into a motor winding of a few ohms gives well under 1 A, below a ~2 A I_TRIP. Current chopping should not occur during jitter. It could only matter at hard reversals from speed. The winding resistance is assumed, not measured.
- **PWM frequency.** 20 kHz is inaudible and well inside the 0–200 kHz range. The 0.8 µs minimum pulse is 1.6 % duty (~58/3600), below the 101 deadband jump. A lower frequency (e.g. 5 kHz, as in the datasheet example) would only add audible noise and current ripple.
- **Likelihood: low.**
- **Measurement (10 min):** repeat the wheels-up `motor_test.sh` at 110, 150, 200, 300 and 400 duty in both directions, plus left and right separately. Check that counts/s against duty is a straight line with the ~93 offset and the same slope in both directions; the earlier notes already found the motor symmetric. A kink or asymmetry would point to the driver or a motor/gear defect on one side.
- **Fix:** none needed. Optionally write 1/1 at duty 0.

### Gaps
- DRV8871 wake-up time from sleep (t_WAKE / t_ON) was not retrieved, because the PDF is encrypted for text extraction here.
- The R_ILIM value on the car's actual DRV8871 modules is unknown. Read the resistor marking (Adafruit = 30 kΩ ≈ 2.1 A).
- No source measured decay mode against limit-cycle amplitude on a balance robot. The ranking above is from motor physics.

## Q3. IMU: mounting position, vibration isolation and DLPF choice

### Takeaway
The IMU is not the source of the 0.33 s jitter. It is healthy (0.01° noise), the accelerometer enters through a 0.1 Hz CF, and DLPF_CFG 3 (42 Hz gyro, 4.8 ms) is the recommended middle setting for a 200 Hz loop. Two smaller effects are worth knowing:
- Wheel acceleration leaks into the accel angle and adds roughly **0.1–0.2° of fake pitch at 3 Hz**, in phase with wheel velocity.
- An IMU on a flexible stand or loose board can turn a frame mode into gyro signal, which matters for the 6–10 Hz component.

Mounting height matters little after the CF.

### Cited Findings
- MPU-6000/6050 register 26 DLPF table (accel BW/delay; gyro BW/delay):
  - CFG2: 94 Hz/3.0 ms; 98 Hz/2.8 ms
  - **CFG3: 44 Hz/4.9 ms; 42 Hz/4.8 ms**
  - CFG4: 21 Hz/8.5 ms; 20 Hz/8.3 ms
  - CFG5: 10 Hz/13.8 ms; 10 Hz/13.4 ms
  - CFG6: 5 Hz/19.0 ms; 5 Hz/18.6 ms
  — [MPU-6000 Register Map RM-MPU-6000A](https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf) (via `research_notes/Cấu hình tốt nhất và bộ lọc/sensor_fusion_filtering.md`; the TDK copy returned HTTP 503 this session)
- A Tiva-C balancing robot used DLPF setting 3 as "moderate noise reduction while maintaining an acceptable latency" for a 250 Hz loop. — [IISc embedded lab report](https://labs.dese.iisc.ac.in/embeddedlab/?p=5864) (search summary)
- Laddach et al. ran an MPU6050 balancing robot with the DLPF disabled and filtered in software. They corrected the accelerometer using the encoder (translational motion) before fusion. — [Laddach et al., arXiv 2309.12169](https://arxiv.org/abs/2309.12169)
- "When the accelerometer is not located at the rotational axis, any angular acceleration results in a linear acceleration depending on the angles to be estimated". "The IMU should be placed close as possible to the rotational axis". On an e-scooter, moving the IMU from 0.12 m to 0.4 m caused sustained roll oscillations until the fusion gain was reduced. — [Off-axis IMU effects, arXiv 2502.03681](https://arxiv.org/html/2502.03681v2)
- Low-pass filtering the tilt signal causes delay and "a dynamic error" that "adversely affects the vertical stability". — [Chudzik, journals.pan.pl](https://journals.pan.pl//Content/118892/PDF/35_3217_Chudzik_sk.pdf) (search summary)
- Counter-view: "a lot of people go to lengths to mount the IMU as close to the wheel axis as possible, but that's not really necessary", provided the chassis is rigid. — [SparkFun](https://sparkfun.com/news/2607) (search summary)
- Gyro offset "comes largely from stresses placed on the chip when it is soldered". Re-calibrate at startup. — [Pololu blog 664, Balboa inertial sensors](https://www.pololu.com/blog/664/prod3575)

### Inferences
**Size of the accelerometer coupling on this car, CF τ = 1.66 s.**
- The CF passes the accel angle through 1/(1+sτ). Above 0.1 Hz this is about an integrator, so the pitch error ≈ ∫(a_h/g)dt/τ = Δv/(g·τ).
- *Wheel (base) acceleration.* For a ±3 mm wheel oscillation at 3 Hz, v ≈ 0.057 m/s, so the error is 0.057/(9.81·1.66) ≈ 0.0035 rad ≈ **0.2°** (0.1° for ±1.5 mm).
  - This is not noise. It is a velocity-proportional bias of about **3.5·10⁻⁴ ° per count/s**, i.e. ≈0.07 duty per count/s through kp 200. Compare kp·kv = 0.40.
  - So the CF acts as a hidden ~17 % extra speed-feedback term that the tuning already absorbed.
  - Changing CF_ALPHA (e.g. 0.998), or adding the encoder-acceleration correction described in the earlier notes, shifts the effective Kv. Re-check kv after such a change.
- *Tangential term from body rotation, h·θ̈.* For IMU height h = 0.1 m (assumed; measure it), ±0.64° at 3 Hz gives θ̈ ≈ 4 rad/s² and a_t ≈ 0.4 m/s². After the CF this is h·θ̇/(g·τ) ≈ 0.6 % of the rate, which is negligible. **Moving the IMU closer to the axle will not reduce this jitter.** It would matter only with a much larger accel weight.
- *Earlier work.* The earlier notes reached the same conclusion for the |a| gate and for encoder compensation: little benefit at standstill.

**DLPF choice.**
- Keep CFG3. CFG2 (98 Hz) puts the gyro corner near the 100 Hz Nyquist frequency of the 200 Hz sampling and risks aliasing motor and gear vibration (earlier notes). CFG4 (20 Hz) adds 3.5 ms of lag in a loop that is already phase-limited (kd 18 → 8 Hz chatter).
- The only defensible change is CFG4 with the 25 Hz software D-filter removed, for the same total lag. That is a filter rearrangement, not a jitter cure.
- The accel DLPF hardly matters because of the CF's 0.1 Hz corner.

**Vibration isolation.**
- With gyro noise at 0.04 °/s and an accel weight of 0.003, high-frequency vibration through the accelerometer is negligible.
- The risk is mechanical: a GY-521 on long header pins, jumper wires or a breadboard, or a tall stand, can rock relative to the body at tens of Hz. That makes the gyro read board motion, not body motion.
- Foam or rubber isolation adds its own low-frequency mount resonance. It is generally not advised for a control sensor that must track body angle (inference, no source with numbers found). **Rigid mounting (screws or stiff double-sided tape, short wires) is the right choice.**

**Likelihood and test.**
- Likelihood: low for the 3 Hz cycle; low to medium for the 6–10 Hz component, if the board is loosely mounted.
- *Test 1 (existing script).* Car on a stand, wheels free: `imu_motor_test.sh 200 1000` compares pitch, accel-pitch, gyro-integral and rate before, during and after ±200-duty spins. Rate sd or pitch shift during spins indicates motor-induced vibration or coupling.
- *Test 2.* Finger-tap the IMU board and the frame, disarmed, with `log_read.sh start`. If the pitch trace rings at 6–10 Hz when only the IMU board is tapped, the mount is the problem.
- *Test 3.* Run `imu_check.sh` while `motor_test.sh` spins the wheels. A drop in mpu_read_count against uwTick, or spikes and frozen frames, means I2C errors under motor noise (see Q5).

**Fixes.**
- Mount the GY-521 rigidly near the body centre line with short wires: free to $1, 30 min.
- Optionally CF_ALPHA 0.998 or encoder accel compensation (firmware, user's decision; re-check kv).
- No DLPF change recommended.

### Gaps
- No source with numbers on foam isolation versus rigid mounting for balance robots.
- The IMU height h above the axle and how the GY-521 is fixed on this car are not documented in the repo. The numbers above assume h = 0.1 m.
- No source directly compared DLPF 42 Hz with 98 Hz on a balance robot.

## Q4. Mechanical structure: CoM height, frame stiffness and resonance (6–10 Hz), tyres, motor mounts, ST-Link cable

### Takeaway
Raising the CoM (battery higher) slows the unstable pole as √L and is the one structural change with a plausible payoff on the 3 Hz cycle. With a fixed backlash angle, a slower fall builds less speed while the body crosses the gap. It is cheap to try, but needs a full re-tune (setpoint, kp, kd, kv).

The 6–10 Hz component grows with kd (kd 18 → "rè" 8 Hz) and so is at least partly a control-loop mode. A frame, mount or tyre compliance mode in the same band would make it worse. A tap test separates the two in minutes.

Loose motor mounts and the ST-Link cable are free to check and should be removed as variables before any tuning conclusion.

### Cited Findings
- The unstable pole of an inverted pendulum is about √(g/l), with time constant τ = √(l/g). A shorter pendulum is "more unstable and harder to control". — [arXiv 1606.03520](https://arxiv.org/pdf/1606.03520); [MIT pendulum notes](https://www.mit.edu/people/klund/papers/UNP_pendulum.pdf) (via earlier notes)
- ArduPilot: a CoG near the wheels topples quickly and "the motors may not keep up". A higher CoG falls more slowly but needs more torque. With slow, high-torque motors, raise the batteries. — [ArduPilot balance bot issues](https://ardupilot.org/rover/docs/balance_bot-issues.html)
- A Cornell robot with 130–150 rpm 12 V gear motors put the batteries "at the very top": "raising the center of gravity improves the stability of the robot". — [Cornell ECE4760 F2015](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2015/dc686_nn233_hz263/final_project_webpage_v2/dc686_nn233_hz263/)
- A RobotShop builder found that batteries at the top helped while driving but "led to more drifting" at standstill. — [RobotShop forum](https://community.robotshop.com/forum/t/diy-2-wheel-balancing-robot) (via earlier notes; mixed evidence)
- Durdevic & Yang report a ~35 Hz resonance on a light platform where "the gearing suffer[s] badly from backlash". — [Durdevic & Yang 2013](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf)
- Make the chassis "nice and rigid". IMU placement then matters less. — [SparkFun](https://sparkfun.com/news/2607) (search summary)
- Loose gearbox screws cause poor gear meshing. — [Pololu forum 14530](https://forum.pololu.com/t/dc-gearmotor-selection-for-balancing-robot/14530)
- Gear backlash vibrations appear "especially when the robot changes direction or stops and starts suddenly". — [Gear Technology: gear backlash in robotics applications](https://ik.imagekit.io/agmamedia/gt/issues/0324x/gear-backlash-in-robotics-applications.pdf) (search summary)

### Inferences
**CoM height.**
- τ for L = 8 / 12 / 15 cm is 90 / 111 / 124 ms (earlier notes).
- Moving the 3×18650 pack (~140–150 g) from near the axle to the top of a ~1 kg car might raise L by 3–5 cm, giving ~15–25 % slower dynamics.
- For a backlash-driven cycle, the body falls through the gap with angular acceleration ∝ g/L. Speed gained over a fixed gap scales as 1/√L, and so does the impact that sets the cycle amplitude. Expect a modestly smaller and slower cycle. This is an inference, not measured.
- Costs: more torque per degree, and the setpoint must be re-measured (the balance point moves).
- Likelihood of meaningful gain: medium. Cost: 1 h plus a re-tune session.

**6–10 Hz component.** Three candidates:
- (a) Control-loop mode from phase lag. The chain is DLPF 4.8 ms + 25 Hz D-filter + 5 ms sampling + speed filter, and the mode grows with kd. Evidence: kd 18 runs 44 and 46 had it; it stays at 0.12–0.15° at kd 14–16.
- (b) Drivetrain compliance resonance: body inertia on the gear mesh, tyre and hub stiffness, plus backlash rattle.
- (c) Frame or IMU-mount resonance: battery pack on standoffs, a tall deck, a GY-521 on pins.

A 6–10 Hz natural frequency is low for a small rigid frame unless something heavy sits on a flexible support, so (a) and (b) are more likely than (c).

*Tap test (15 min):* disarmed, car held lightly at the top with wheels on the floor, `log_read.sh start`. Tap (i) the top deck, (ii) the battery, (iii) the IMU board, (iv) a wheel. FFT or count the pitch ringing; dl/dr show whether the wheels move.
- A ring at 6–10 Hz with motors off is a mechanical mode. Stiffen the part that rings when tapped (bracing, shorter standoffs, strap the battery).
- No ring means it is loop-driven: keep kd ≤ 16, or cut lag (DLPF and D-filter arrangement).
- Repeat with the wheels lifted. If the ring frequency changes, ground and tyre contact is part of the mode.

**Tyres.** Soft rubber adds compliance in series with the backlash. Hard plastic gives impacts. No numbers found. The earlier finding that the balance point changes with floor position suggests floor or tyre contact varies. Test on one hard, flat surface (glass, tile) to remove that variable.

**Motor mounts.** A motor that can rock in its bracket adds lost motion exactly like backlash and shows up in the hand-rock test as wheel play with encoder still. Check by pushing the wheel up and down and sideways. Fix: tighten, add washers or thread-locker, free.

**ST-Link cable.**
- The README says the cable already pulls the car. A short, stiff cable is a position-dependent spring plus friction on the body. It can bias the balance point (the setpoint trim of −0.58 may partly compensate for cable pull) and add drag that interacts with the limit cycle.
- *Test:* repeat the standard 8 s logged run with the cable routed loosely from above (hung from a stand so it hangs vertically and slack) and compare pitch sd and mean. A shift of the mean pitch shows the cable is loading the car.
- *Fix:* see Q5 (battery-powered MCU). Likelihood: medium. It is cheap to rule out and is a precondition for trusting any sub-0.5° comparison.

### Gaps
- No measured CoM height, IMU height, frame layout or tyre type for this car is in the repo.
- No controlled study of jitter amplitude against CoM height at hobby scale. Builder reports conflict (driving vs standstill).
- No source gives typical structural mode frequencies for small acrylic or 3D-printed balance-bot frames.

## Q5. Power and grounding: ST-Link-only MCU power, ground bounce, battery sag at reversals

### Takeaway
Battery sag is negligible at standstill currents, under 1 % of 12 V. It matters for gain drift over a discharge, not for the 0.33 s jitter. The real power-side risks are (1) the ST-Link cable as a mechanical tether (Q4) and (2) motor-return currents sharing thin ground wires with the MCU and the MPU's I2C, which can corrupt samples. Both can be checked with existing scripts. A ~$2 buck converter from the pack to the Blue Pill (with ST-Link GND/SWD only) plus bulk capacitors on each DRV8871 is the right cheap fix, together with the planned fuse and switch.

### Cited Findings
- TI recommends a bulk capacitor on VM, sized by system testing, placed to minimise the high-current loop path. More capacitance is generally beneficial, at cost and size. — [TI DRV8871 bulk capacitance](https://www.ti.com/document-viewer/DRV8871/datasheet/bulk-capacitance-section-5); [TI DRV8871 layout guidelines](https://www.ti.com/document-viewer/DRV8871/datasheet/layout-guidelines-slvscy83135) (search summary)
- Battery sag = I·R_int. A fresh INR18650-25R (~20 mΩ) drops ~100 mV at 5 A per cell; aged cells (60–80 mΩ) drop 300–400 mV. — [applied-ee cell ratings](https://applied-ee.github.io/embedded/docs/power-battery/li-ion-integration/cell-selection-and-ratings/) (via earlier notes)
- A balance-robot lab found that a 0.3 V drop decided between failure and stable balancing, and recommends real-time voltage scaling. — [Cornell MAE4190 lab 12](https://rdex499.github.io/mae4190/labs/lab12/) (search summary, via earlier notes)
- A battery about 1 V low made a car unable to stand and caused resets on acceleration. MiniBalance cuts motors below 11.1 V. — (earlier notes, `research_notes/Thông số đứng yên xe cân bằng/hobby_balance_bot_practice.md`)
- DRV8871 UVLO is 6.1 V falling. — [TI DRV8871 datasheet](https://www.ti.com/lit/ds/symlink/drv8871.pdf) (via earlier notes)

### Inferences
**Sag at reversals.**
- Standstill duty swings of a few hundred counts and low wheel speed mean motor currents of a few hundred mA (inference: ~1–1.5 V across a few-ohm winding).
- With a 3S pack at ~0.06–0.24 Ω total, sag is about 20–100 mV, or 0.2–0.8 % of torque. **This is not a jitter cause.**
- Over a discharge from 12.6 V to 11.1 V, however, all motor gains fall by ~12 %. Tune and compare runs at similar pack voltage, and note V_bat in each run record.

**Ground bounce and I2C.**
- If the motor ground returns through the same jumper as the MCU and GY-521 ground, PWM edges (20 kHz, amps-level slews at reversals) shift the logic ground. This can cause I2C NACKs, stuck bus or corrupted frames.
- The firmware counts reads (mpu_read_count) and the logger records pitch at 200 Hz, so the effect is measurable. A single bad frame would show as a 1-sample spike in pitch or rate.
- Measure with `imu_check.sh 200` while `motor_test.sh 400 400 3000` runs, and compare read count against tick, spikes and frozen frames with motors off. Also scan run logs for single-sample pitch spikes coinciding with duty sign flips.
- Likelihood: low. The 0.01° noise was measured with motors off, so this check is still open.

**ST-Link power.**
- Powering the MCU from the PC through the ST-Link ties the car's ground to USB ground. If the battery side is also referenced elsewhere (e.g. a bench supply or charger connected), a ground loop forms.
- Its main jitter effect is the mechanical tether (Q4).
- *Fix:* buck converter (e.g. MP1584 or LM2596 module, ~$1–2) from the pack to the Blue Pill 5 V pin, plus the planned fuse and switch. Keep only SWDIO, SWCLK and GND to the ST-Link, not its 3.3 V, so two supplies do not fight.
- The RAM logger keeps its 8 s while the MCU stays battery-powered, so the ST-Link can be hot-plugged after a run (scripts already use `mode=HOTPLUG`) and the run read with no cable on the car during it.

**Bulk capacitance.** 220–470 µF low-ESR electrolytic (≥25 V) at each DRV8871 VM/GND, plus 100 nF ceramic, is common hobby practice (inference). TI gives no fixed value. Cost under $1.

**Likelihood for jitter: low.** Payoff is in reliability, safety and removing the cable as a confound.

### Gaps
- Actual pack voltage during the logged runs is unknown; there is no V_bat sensing.
- The car's ground wiring topology (star or daisy chain, wire gauge) is not documented.
- The motor winding resistance and stall current were not measured, so the standstill current estimate is an inference.

## Q6. Overall ranking: which hardware factors to check first, and which fixes pay off most

### Takeaway
The best order is: **measure backlash and tighten the drivetrain** (free, highest likelihood), **remove the ST-Link tether** with battery power for the MCU (cheap, removes a confound), **tap-test the 6–10 Hz mode**, then consider **raising the CoM**. Motor replacement only if measured backlash stays above ~2° after tightening. Decay mode, PWM frequency, DLPF and battery sag are already fine or negligible for this symptom.

### Cited Findings
- Backlash and friction are repeatedly named as the cause of residual limit cycles in balance robots, and gain tuning alone cannot remove them. — [Vasudevan 2013](https://www.eng.yale.edu/grablab/pubs/Vasudevan2013.pdf); [Durdevic & Yang 2013](https://vbn.aau.dk/ws/files/128471849/2013SSRR.pdf); [Pololu forum 14530](https://forum.pololu.com/t/dc-gearmotor-selection-for-balancing-robot/14530)
- Slow-decay drive/brake PWM is the TI-recommended mode. — [TI DRV8871](https://ti.com/document-viewer/DRV8871/datasheet/bridge-control-section-4)

### Inferences
Ranking for this car (likelihood × payoff ÷ effort):

| # | Factor | Likelihood | Cheap measurement (existing tools) | Fix, cost/effort | Expected payoff |
|---|---|---|---|---|---|
| 1 | Gearbox backlash + hub/coupling play | High | Hand rock wheels-up (1 mm rim ≈ 1.76°); on-ground tilt test with `log_read.sh start`, flat width of counts-vs-pitch loop, slope check 5.69 counts/° | Tighten gearbox, mount and hub screws, thread-lock: free, 30 min. New fewer-stage or planetary motors: $15–40, 1 day + re-tune | Tightening: unknown, possibly large if anything is loose. Motor swap: the only route to "near zero" jitter |
| 2 | ST-Link cable tether | Medium | Run with cable hung slack from above vs normal; compare mean pitch and sd | Buck converter to the Blue Pill, hot-plug ST-Link after runs: ~$2, 1 h | Removes bias and drag; makes later comparisons trustworthy |
| 3 | Load-dependent friction/stiction (93 duty wheels-up vs 120–160 on ground) | Medium–high | Car held upright on the floor, slow `motor_test.sh` duty steps 100→180, note first motion | Tightening the drivetrain may also cut friction. Otherwise firmware deadband shaping (user's decision) | Interacts with deadband 100 |
| 4 | 6–10 Hz: loop lag vs drivetrain/frame compliance | Medium | Tap test (deck, battery, IMU, wheel), motors off, `log_read.sh start` | Stiffen the ringing part, strap the battery, shorten standoffs: free–$2 | Removes the 0.1–0.15° component if mechanical |
| 5 | CoM height | Medium (payoff) | n/a: structural change | Move battery to top: 1 h + full re-tune | Slower dynamics, modestly smaller cycle (inference) |
| 6 | IMU mount rigidity | Low–medium | Tap IMU board; `imu_motor_test.sh` | Rigid mount, short wires: free | Only if the board is loose |
| 7 | Accel coupling from wheel acceleration | Low (already in the tuning) | n/a (computed: ~0.07 duty per count/s hidden speed term) | CF_ALPHA or encoder accel compensation (firmware; re-check kv) | Small |
| 8 | Ground bounce / I2C errors | Low | `imu_check.sh` during `motor_test.sh` | Star ground, short thick motor grounds, bulk caps: <$1 | Reliability |
| 9 | Decay mode / PWM frequency | Low | Wheels-up duty sweep linearity, both directions | None (optionally brake at duty 0) | None expected |
| 10 | Battery sag | Very low for jitter | Multimeter on VM during a run | Note V_bat per run; fuse + switch for safety | Run-to-run consistency only |

- **Reference for "fixed".** The firmware-only levers simulated earlier (kd, Kv, play operator) cut the jitter by about 15–35 %. A drivetrain whose backlash falls from ~2° to well under 1° should cut the backlash-driven part roughly in proportion. That is an inference from the free-gap argument in Q1, not a measurement.
- **Measure before buying.** If the tilt test shows backlash under ~1° on both sides after tightening, backlash is not the dominant cause. Attention then goes back to the loop's damping and the friction/deadband interaction (control-side notes).

### Gaps
- No experiment on this car yet separates backlash from friction/deadband as the dominant driver. Tests 1–3 in this table are designed to do that.
- No hobby-scale source quantified jitter reduction from a specific hardware fix (tightening, motor swap, CoM change) in degrees.
