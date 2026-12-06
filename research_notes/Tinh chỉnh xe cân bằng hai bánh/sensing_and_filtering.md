# Attitude sensing and signal filtering for an MPU6050 two-wheeled balancing robot

Car context: STM32F103, MPU6050 over I2C at 400 kHz, 200 Hz (SMPLRT_DIV 4), DLPF_CFG 3, ±500 dps, ±2 g. Complementary filter with alpha 0.99. The D term uses the raw, bias-corrected gyro rate. With kd = 15 the motors chatter; with kd = 8 there is a ~1 Hz oscillation. The balance point is uncertain by ~1–2°.

Note on sources: the MiniBalance (平衡小车之家) source code could not be retrieved; searches did not find their `balance()` / `control.c`. The full text of the arXiv filter-comparison paper (Laddach et al.) is a password-protected PDF and could not be read, so only its abstract is used. The official InvenSense register-map PDF URL returned only site navigation, so the DLPF table comes from a third-party driver that reproduces it.

## 1. Complementary vs Kalman vs Madgwick/Mahony: does it matter? Typical alpha / time constants

### Takeaway
For a single pitch axis, the main hobby and reference designs use either a complementary filter (alpha ≈ 0.98 at 100 Hz, so tau ≈ 0.5 s) or a simple 2-state Kalman filter with fixed gains. Pololu's Balboa uses no accelerometer at all while balancing. The choice of filter matters much less than tau, the gyro bias, and how the rate is fed to the D term. The car's alpha 0.99 at 200 Hz gives tau ≈ 0.5 s, which is the same as the textbook value.

### Cited Findings
- Colton's "Balance Filter" form is `angle = 0.98*(angle + gyro*dt) + 0.02*x_acc`. At 100 Hz (dt = 0.01 s) with 0.98, the time constant is ≈ 0.49 s. — [Scribd copy of "The Balance Filter"](https://www.scribd.com/doc/297658811/Filter)
- alpha = tau/(tau + dt). The same alpha at a higher loop rate gives a shorter tau: at 500 Hz, 0.98 gives tau = 0.098 s, which is more sensitive to accelerometer noise. The filter is only an approximation of a true complementary filter, but a good one when tau ≫ dt. — [applied-ee: Complementary Filters](https://applied-ee.github.io/embedded/docs/sensor-integration/sensor-fusion-and-filtering/complementary-filters/)
- A constant gyro offset produces a steady-state angle error of about offset × tau. — [Scribd copy of "The Balance Filter"](https://www.scribd.com/doc/297658811/Filter)
- Balanduino (TKJ Electronics), an open-source balancing robot:
  - Pitch = `kalman.getAngle(accAngle, gyroRate, dt)`, where `accAngle = atan2(accY - accYzero, accZ - accZzero)` (+PI, in degrees) and `gyroRate = (gyroX - gyroXzero)/131.0` (±250 dps).
  - dt comes from `micros()`, and the loop runs free.
  - The Kalman filter is initialised from the accelerometer angle.
  - — [Balanduino.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/Balanduino.ino)
- Balanduino's Kalman defaults are `Q_angle = 0.001`, `Q_bias = 0.003`, `R_measure = 0.03`, with the comment "these can also be tuned by the user". — [TKJ KalmanFilter Kalman.cpp](https://raw.githubusercontent.com/TKJElectronics/KalmanFilter/master/Kalman.cpp)
- Balanduino's EEPROM defaults are P = 9.0, I = 2.0, D = 3.0, targetAngle = 180.0 (upright, because of the +PI offset), Qangle 0.001, Qbias 0.003, Rmeasure 0.03. — [Balanduino EEPROM.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/EEPROM.ino)
- Pololu Balboa does not use the accelerometer in its balancer example:
  - The angle is gyro-only, integrated every 10 ms.
  - Drift is removed by pulling the angle toward zero, `angle = angle * 999 / 1000`, because "the robot must be near vertical on average". This gives an e-folding time of ~10 s at 100 Hz (the e-folding time is my own calculation).
  - Gyro zero is averaged at rest after a 1 s settle, and the resulting drift is "at most a few degrees in a minute".
  - — [Pololu Balboa 7.1 Sensor measurements](https://www.pololu.com/docs/0J70/7.1)
- Laddach, Łangowski and Zubowicz (2023) compare a Kalman filter, an α-β filter and a complementary filter for a two-wheeled balancing robot that uses a gyro, an accelerometer and an encoder. They first correct the measurements for deterministic disturbances. The abstract gives no numeric ranking. — [arXiv:2309.12169](https://arxiv.org/abs/2309.12169v1)
- Papers describe the complementary and α-β filters as popular "due to their simplicity and computational efficiency". The common choices are Kalman, α-β and complementary. — [arXiv:2309.12169 (via search snippet)](https://arxiv.org/pdf/2309.12169)
- A balancing-robot paper reports that higher-order accelerometer filters "cause a delay of the signal and a dynamic error in the measurement of the tilt angle, which adversely affects the vertical stability". — [Chudzik, PAN journal](https://journals.pan.pl//Content/118892/PDF/35_3217_Chudzik_sk.pdf)

### Inferences
- The car's alpha 0.99 at dt = 0.005 s gives tau = 0.99 × 0.005 / 0.01 ≈ 0.50 s, the same as Colton's 0.98 at 100 Hz. The filter therefore is not obviously mistuned. Reasonable ranges at 200 Hz:
  - alpha 0.98 gives tau ≈ 0.25 s.
  - alpha 0.995 gives tau ≈ 1 s.
- A residual gyro bias of 0.5 °/s after calibration gives an angle offset of only ≈ 0.25° with tau = 0.5 s. Bias is therefore unlikely to explain the 1–2° balance-point uncertainty unless the bias is much larger.
- Madgwick and Mahony are 3D attitude filters. For a single pitch axis they reduce to roughly a complementary filter, with gain beta or Kp playing the role of 1/tau. No balancing-robot source found here shows that they outperform a complementary filter for pitch. In a 1D Kalman filter with fixed Q/R, the gain converges to a constant, which is effectively a complementary filter plus bias estimation.
- The angle loop's D term should not depend on the fusion filter at all if it uses the gyro directly (see section 3). That makes the filter choice matter even less for chatter.

### Gaps
- No quantitative MSE comparison was readable (the paper PDF was locked).
- MiniBalance's angle source could not be confirmed. Many Chinese tutorials use the DMP or a Kalman/complementary filter, but this was not verified from source.
- No source gives an equivalent tau for the Balanduino Kalman Q/R values.

## 2. Accelerometer corruption from the robot's own horizontal acceleration

### Takeaway
An accelerometer measures gravity plus the robot's own acceleration. atan2(ax, az) is therefore biased by roughly atan(a_horizontal/g) whenever the wheels accelerate. The bias is also affected by the IMU's height, because of the tangential acceleration h·θ̈. The complementary filter's long tau is the main defence. Other mitigations are adaptive accelerometer gain (lower it when |a| ≠ 1 g), subtracting the encoder-derived acceleration, or (Pololu) dropping the accelerometer entirely.

### Cited Findings
- The accelerometer "measures the total external acceleration of the balancing robot", including gravitational and motion accelerations. Accelerometer-only tilt "is prone to error in the short term, due to horizontal acceleration of the robot". — [Cornell ECE4760 balancing robot](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2015/dc686_nn233_hz263/final_project_webpage_v2/dc686_nn233_hz263/); [Chudzik, PAN journal](https://journals.pan.pl//Content/118892/PDF/35_3217_Chudzik_sk.pdf)
- Complementary filtering: the gyro is high-pass filtered and the accelerometer is low-pass filtered. An adaptive variant lowers the accelerometer gain when external acceleration is detected, e.g. when |a| deviates from 1 g. — [arXiv:2309.12169 / search synthesis](https://arxiv.org/pdf/2309.12169); [Duke project](https://sites.duke.edu/junyanzhou/?p=46)
- Laddach et al. correct the gyro and accelerometer for "deterministic disturbances" before filtering and add an encoder to the measurement system. — [arXiv:2309.12169](https://arxiv.org/abs/2309.12169v1)
- Accelerometers suffer high-frequency noise from vibration, while gyros drift. — [Duke project](https://sites.duke.edu/junyanzhou/?p=46)
- Pololu Balboa sidesteps the problem by not using the accelerometer while balancing. It uses a gyro-only angle with a slow decay toward zero. — [Pololu 7.1](https://www.pololu.com/docs/0J70/7.1)

### Inferences
- Horizontal acceleration of 0.1 g (≈ 1 m/s², typical when correcting a fall) gives an accelerometer angle error of atan(0.1) ≈ 5.7°. At 0.3 g the error is ≈ 17°.
- With alpha 0.99 (tau 0.5 s), a short burst passes through attenuated by about dt/tau per sample. A 0.2 s burst at a 5.7° error shifts the fused angle by roughly 5.7° × (1 − e^(−0.2/0.5)) ≈ 1.9°. That is comparable to the car's 1–2° balance-point uncertainty.
- The sign matters. When the wheels accelerate forward to catch a forward fall, the accelerometer reads an apparent backward tilt, so the estimate under-reports the lean. This acts like positive feedback at low frequency and can feed a slow (~1 Hz) oscillation if tau is short.
- Practical mitigations, roughly in order of effort:
  1. Keep alpha high, i.e. tau 0.5–2 s.
  2. Skip or reduce the accelerometer update when |a| is outside about 0.9–1.1 g.
  3. Subtract the encoder-derived wheel acceleration (a = r·dω/dt) from ax before atan2.
  4. Mount the IMU close to the wheel axle so the h·θ̈ term is small.
- These numeric ranges are my own engineering estimates, not from a cited source.

### Gaps
- No source gives a measured accelerometer angle error for a real robot during wheel acceleration.
- No source gives the specific encoder-compensation formulas used on MPU6050 robots.

## 3. Should the D term use the raw gyro or a filtered rate? D-term LPF cutoffs, DLPF settings, phase lag

### Takeaway
Use the gyro rate, not the derivative of the fused angle, for D. The reference implementations, however, rely on the MPU6050's internal DLPF (CONFIG 3, about 42 Hz, 4.8 ms delay) rather than an extra filter. Balanduino is the exception: it differentiates the Kalman angle. If kd × gyro noise reaches full PWM, you can do one of two things:
- Lower the D bandwidth with DLPF 4 (20 Hz, 8.3 ms) or a 1st-order IIR at about 20–30 Hz on the D signal.
- Lower kd.

Each added ms of lag costs phase margin.

### Cited Findings
- MPU6050 DLPF table (reproduction of the register-map table):

  | DLPF_CFG | Accel BW | Accel delay | Gyro BW | Gyro delay |
  |---|---|---|---|---|
  | 0 | 260 Hz | ~0 ms | 256 Hz | 0.98 ms |
  | 1 | 184 Hz | 2.0 ms | 188 Hz | 1.9 ms |
  | 2 | 94 Hz | 3.0 ms | 98 Hz | 2.8 ms |
  | 3 | 44 Hz | 4.9 ms | 42 Hz | 4.8 ms |
  | 4 | 21 Hz | 8.5 ms | 20 Hz | 8.3 ms |
  | 5 | 10 Hz | 13.8 ms | 10 Hz | 13.4 ms |
  | 6 | 5 Hz | 19.0 ms | 5 Hz | 18.6 ms |

  Only CFG 0 allows 8 kHz gyro sampling; the others sample at 1 kHz. — [mpu6050-dmp crate config.rs](https://docs.rs/crate/mpu6050-dmp/latest/source/src/config.rs). The official register map PDF was not retrievable to cross-check.
- Balanduino setup:
  - SMPLRT_DIV = 1 (500 Hz), DLPF CONFIG = 0x03 (commented "44 Hz Acc filtering, 42 Hz Gyro filtering, 1 KHz sampling"), gyro ±250 dps, accel ±2 g, I2C 400 kHz.
  - Clock source: PLL with the X gyro.
  - — [Balanduino.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/Balanduino.ino)
- Balanduino's D term is `dTerm = (cfg.D/100) * (error - lastError)/dt`, with `error = restAngle - pitch`. This differentiates the Kalman angle, not the gyro. No extra low-pass is applied. `restAngle` is rate-limited to 1° per loop, which also limits derivative kick. — [Balanduino Motor.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/Motor.ino)
- Pololu Balboa uses the gyro rate directly as its "D" term: `risingAngleOffset = angleRate * ANGLE_RATE_RATIO + angle`, with ANGLE_RATE_RATIO = 140 found by experiment in their units. — [Pololu 7.2](https://www.pololu.com/docs/0J70/7.2)
- On noise: "angular velocity measurement is much less noisy than the angular position measurement". — [arXiv:2309.12169 (search snippet)](https://arxiv.org/pdf/2309.12169). This is a snippet only, not verified in the full text.
- ArduPilot balance bot:
  - It has separate filters on desired pitch, pitch error and the D-term error (ATC_BAL_FLTT/FLTE/FLTD).
  - "Very fast oscillations suggest D is too high"; "slow oscillations suggest I is too high"; P that is too high also causes oscillation.
  - Starting values are P 3, I 8, D 0.1, with PIT_FF 0.4.
  - — [ArduPilot Balance Bot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- A SparkFun builder says that a loop rate "much over 100 Hz is probably unnecessary since the low pass filter in the IMU" limits bandwidth anyway. This is anecdotal. — [SparkFun news 2607](https://sparkfun.com/news/2607)

### Inferences
- **Chatter at kd = 15.** At ±500 dps the scale is 65.5 LSB/(°/s). MPU6050 gyro noise after DLPF 42 Hz is typically a few tenths of °/s RMS at rest, but motor vibration can raise it to several °/s. If the D output is kd × rate in PWM counts, then 15 × a few °/s already gives tens of counts of noise. Peaks during vibration can saturate the output, especially if the units scale up. Duty that flips full-scale several times per second points to D-path noise or vibration, or to a loop delay that is too long for that gain. In ArduPilot's terms, "D too high → very fast oscillation".
- **Kd = 8 with a 1 Hz oscillation.** This fits too little damping relative to Kp, or a balance-point/accelerometer bias interaction (section 2), or the speed loop if one is present. It does not fit sensor noise.
- **Recommended experiment.** Keep the gyro rate for D, but add a 1st-order IIR: `rate_f += k*(rate - rate_f)`, with k = 1 − e^(−2π·fc·dt).
  - fc = 20–30 Hz at 200 Hz gives k ≈ 0.47–0.61, adding ~5–8 ms group delay.
  - Alternatively, switch DLPF to 4 (20 Hz, 8.3 ms).
  - Then re-test kd in 10–12. These are my own suggested values, not from a source.
- **Phase-lag budget.** Phase lag = 360° × f × T_delay. With the DLPF at 4.8 ms, plus half a sample at 2.5 ms, plus computation and PWM update of ~1–2 ms, T ≈ 9 ms. That costs ~3° at 1 Hz and ~32° at 10 Hz. Moving to DLPF 4 adds ~3.5 ms, about 13° more at 10 Hz. The angle-loop crossover of a small balance car is typically a few Hz, so 20 Hz filtering is usually tolerable. This is an inference, not from a cited source.

### Gaps
- No source found states numeric D-term LPF cutoffs for MPU6050 balance cars.
- ArduPilot default FLTD values in Hz were not on the tuning page.
- The MiniBalance DLPF setting could not be confirmed.

## 4. Sensor mounting, motor vibration, and loop-rate/latency budget

### Takeaway
The gyro reads the same pitch rate anywhere on a rigid body, so mounting height affects only the accelerometer: it adds tangential (h·θ̈) and centripetal terms. Vibration mainly hurts the accelerometer and, through D, the controller output, so reducing it mechanically is the first fix. At 200 Hz with I2C at 400 kHz, the sensor read is only about 0.4–0.5 ms. The DLPF group delay (4.8 ms at CFG 3) dominates the latency budget.

### Cited Findings
- Vibration from the vehicle drive is listed among accelerometer error sources. — [Chudzik, PAN journal](https://journals.pan.pl//Content/118892/PDF/35_3217_Chudzik_sk.pdf)
- "Anything you can do to reduce the vibration mechanically will make it easier on the code." Integration already acts as a low-pass, and an analog or first-order filter before sampling avoids aliasing. — [Parallax forum: Dealing with noisy IMU data](https://forums.parallax.com/discussion/comment/1322516)
- A SparkFun builder claims IMU mounting location "doesn't really matter". This is anecdotal and conflicts with the vibration advice above. — [SparkFun news 2607](https://sparkfun.com/news/2607)
- Balanduino reads 8 bytes per loop (accY, accZ, gyroX) rather than all 14 bytes, at 400 kHz I2C. — [Balanduino.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/Balanduino.ino)
- Pololu reads the gyro at 208 Hz but integrates every 10 ms (100 Hz). — [Pololu 7.1](https://www.pololu.com/docs/0J70/7.1)

### Inferences
- **I2C time.** A 14-byte burst read is ≈ 20 bytes on the wire including address and register bytes, at 9 bits per byte. At 400 kHz that is ≈ 0.45 ms, which is ~9% of a 5 ms period with blocking HAL. DMA or interrupt-driven reads, or reading only ax, az and gy (6 bytes plus overhead), cut this further.
- **Synchronisation.** Trigger the control loop from the MPU6050 data-ready INT pin (INT_ENABLE DATA_RDY), not from an unsynchronised timer. This avoids reading the same sample twice or skipping one, either of which shows up as rate jitter in D. The 21ic tutorial structure runs control in the MPU INT interrupt ([21ic forum](https://bbs.21ic.com/icview-3138748-2-1.html), from a search snippet only).
- **Mounting height.** An IMU at height h above the axle sees an extra tangential acceleration h·θ̈ along x. During a fast correction, θ̈ can reach tens of rad/s². At h = 0.1 m, 20 rad/s² gives 2 m/s², which is ≈ 0.2 g, i.e. ~11° of instantaneous accelerometer error. Mounting near the axle, or compensating, helps. These numbers are my own illustration.
- **Alignment.** If the IMU is tilted by δ in pitch on the chassis, the balance setpoint is simply offset by δ, which calibration absorbs. Cross-axis misalignment in yaw or roll mixes roll and yaw rate into the pitch-rate gyro during turns.
- **Vibration.** Use foam or rubber standoffs or double-sided foam tape, and tighten motor and wheel mounts. Check for vibration by logging the gyro at rest with the motors running at constant PWM.

### Gaps
- No measured vibration spectra for typical TT/N20/JGB37 gear motors were found.
- No source gave quantified mounting-height guidance for MPU6050 cars.

## 5. Finding the mechanical balance point (angle setpoint) and its drift

### Takeaway
Tutorials and ArduPilot treat the balance point as a calibrated trim. You can find it statically, as the angle where the car balances by hand or the midpoint of the tipping angles. You can also find it dynamically, by trimming until the car stops drifting forward or back. An outer speed/position loop or an integrator absorbs the remaining error. It shifts with battery and payload position, and the measured value shifts with residual accelerometer offset.

### Cited Findings
- ArduPilot BAL_PITCH_TRIM is the "default pitch angle at zero throttle, used to offset center-of-mass tilt". If the bot drifts forward, increase the trim in 0.1 steps; if it drifts backward, decrease it. — [ArduPilot Balance Bot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- Balanduino stores `cfg.targetAngle` in EEPROM (default 180.0 in its +180° convention) and subtracts accelerometer zero offsets accYzero/accZzero before atan2. It resumes balancing only when pitch is within ±10° of targetAngle, and stops beyond ±45°. When nearly stopped (|wheelVelocity| ≤ 40), it latches targetPosition to the current position (the position loop acts as an automatic trim). — [Balanduino.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/Balanduino.ino); [Motor.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/Motor.ino)
- Pololu's slow decay of the angle toward zero relies on the robot being vertical on average. In effect this lets the setpoint self-calibrate. — [Pololu 7.1](https://www.pololu.com/docs/0J70/7.1)
- A CSDN balance project hard-codes `balanceAngle = 1.55` (with kp 16, ki 0.03, kd 19). This is an example of a per-robot measured offset. — [CSDN](https://blog.csdn.net/zlqlz/article/details/147962196) (search snippet only)

### Inferences
Practical procedure (my synthesis):
1. **Static measurement.** With the motors off, hold the car by hand at the point where it neither falls forward nor back, and log the filtered pitch (average 1–2 s). Alternatively, slowly tilt forward until it tips, then backward until it tips, and take the midpoint.
2. **Dynamic trim.** Balance with the angle loop only, and watch the wheel drift. Adjust the setpoint by 0.1–0.2° until net drift is about 0, the ArduPilot method. Logging the mean PWM is equivalent: at the true balance point, the average duty is about 0.
3. **Automatic trim.** Add an outer speed loop or a very slow integrator, as in MiniBalance-style "velocity loop" and Balanduino's position hold. Remaining setpoint error then becomes a small steady wheel motion instead of a fall.
4. **Drift sources:**
   - Battery or payload position moves the CoM. Re-measure after rewiring.
   - Accelerometer zero offset and temperature drift of the MPU6050 accelerometer offset. Re-calibrate the gyro bias each boot (already done). Optionally calibrate accelerometer offsets once on a level surface.
   - A filter bias from section 2 if the car moves on average.

### Gaps
- No source quantifies MPU6050 accelerometer offset temperature drift in degrees of tilt.
- The exact MiniBalance procedure for 机械中值 (mechanical median) was not retrieved from a primary source.
