# Control architecture and gain tuning of hobby two-wheeled self-balancing cars (STM32/Arduino + MPU6050 + encoder DC gearmotors)

Source-access note: most CSDN pages (blog.csdn.net) returned HTTP 521 and Zhihu returned 403, so Chinese material comes from (a) GitHub READMEs that reproduce the MiniBalance / 平衡小车之家 code, (b) search-engine summaries of several CSDN posts that agree with each other, and (c) the Osoyoo, Pololu and ArduPilot English docs. Items taken only from search summaries are marked "(search summary)".

## 1. Cascade vs parallel ("直立环 + 速度环 + 转向环") architecture, sign conventions, which is more common

### Takeaway
The common Chinese MiniBalance-style firmware is written as a parallel sum: `PWM = Balance_PD + Velocity_PI ± Turn`. It is derived from a cascade (speed loop output = angle setpoint) and is algebraically the same thing, because the angle-loop P gain multiplies the setpoint. Its speed term looks like "positive feedback": when the car rolls forward it adds more forward PWM. The cascade form gives the same law with a negative sign on the setpoint offset. Western designs (Balanduino, ArduPilot, Pololu Balboa) also either shift the "rest angle" or sum speed/distance terms into the motor command. The only failure that makes the car run away instead of oscillating is a sign error in the speed/position term.

### Cited Findings
- STM32F103C8T6 + MPU6050 + TB6612 project (MiniBalance-derived). Loop: `Motor_Left = Balance_Pwm + Velocity_Pwm + Turn_Pwm; Motor_Right = Balance_Pwm + Velocity_Pwm - Turn_Pwm`, clamped to ±6900. The code comment reads "速度反馈是正反馈，就是小车快的时候要慢下来就需要再跑快一点" (velocity feedback is positive feedback: when the car is too fast, to slow down it must first run even faster). — [yhbfkp/www README](https://github.com/yhbfkp/www)
- The same README derives the parallel form from the cascade. The speed-loop output v1 is the target angle of the upright loop: `a = Kp(v − v1) + Kd·dv`, `v1 = Kp1·e + Ki·Σe`. Merging gives `a = Kp·v + Kd·dv − Kp[Kp1·e + Ki·Σe]`. It then states that "this cascade PID is really a PD controller plus a PI controller, which can be split into two loops each added to the motor PWM". The README also says "controlling speed effectively becomes controlling the car's tilt angle". — [yhbfkp/www README](https://github.com/yhbfkp/www)
- MiniBalance code (verbatim from the same repo):
  - Upright loop: `Angle_bias = Middle_angle - Angle; Gyro_bias = 0 - Gyro; balance = -Balance_Kp/100*Angle_bias - Gyro_bias*Balance_Kd/100;`. D acts on the raw gyro rate, not on the differentiated error.
  - Velocity loop: `Encoder_Least = 0 - (encoder_left + encoder_right); Encoder_bias *= 0.86; Encoder_bias += Encoder_Least*0.14; Encoder_Integral += Encoder_bias; Encoder_Integral += Movement; clamp ±10000; velocity = -Encoder_bias*Velocity_Kp/100 - Encoder_Integral*Velocity_Ki/100;`. The integral is cleared when the motors are switched off or the car is picked up.
  - The two minus signs cancel, so velocity PWM = +Kp·(filtered wheel-speed sum) + Ki·(travel). This is the "positive feedback".
  - — [yhbfkp/www README](https://github.com/yhbfkp/www)
- STM32F767 balance car (WHEELTEC/MiniBalance-style):
  - Upright loop: `Vertical_out = -Balance_Kp×(Mid_Angle − pitch) − Balance_Kd×(−gy)`.
  - Velocity loop: `Encoder_bias = 0.84·Encoder_bias + 0.16·Encoder_Least`, `Encoder_Integral` clamped ±8000, `PWM_out = Vertical_out + Velocity_out`.
  - The README warns that MPU axes, motor directions and encoder signs must match, or "错误符号会使纠偏形成正反馈" (a wrong sign turns the correction into positive feedback).
  - — [BGrowl/STM32F767-balance-car](https://github.com/BGrowl/STM32F767-balance-car)
- A WHEELTEC B570 port (vesperadev/Mini_Blance_Car) is reported to use `Velocity_Kp = 100`, `Velocity_Ki = 1` and to note that the velocity loop uses positive feedback on the encoder sum (search summary; the repo URL returned 404 on fetch). — search result for [vesperadev/Mini_Blance_Car](https://github.com/vesperadev/Mini_Blance_Car)
- Several CSDN tuning posts describe a speed-loop polarity check (search summary):
  - Remove the upright loop. Because the speed loop is positive feedback, turning one wheel by hand should make both wheels accelerate in the same direction to maximum.
  - Then re-add the upright loop and set Kp = 200·Ki.
  - — [CSDN Kejane](https://blog.csdn.net/Kejane/article/details/120990477), [CSDN weixin_39862871](https://blog.csdn.net/weixin_39862871/article/details/111744504), [Zhihu 608663954](https://zhuanlan.zhihu.com/p/608663954) (pages not directly fetchable)
- Pololu Balboa (Arduino, 32U4):
  - The control law is one summed motor-speed command: `motorSpeed += ANGLE_RESPONSE*(angleRate*ANGLE_RATE_RATIO + angle) + DISTANCE_RESPONSE*(distL+distR) + SPEED_RESPONSE*(speedL+speedR)`, run every 10 ms. ANGLE_RATE_RATIO = 140 in their units (millidegrees). The output is divided by about 10,000.
  - "Counterintuitively, the way to stop it from driving away in one direction is to accelerate even faster in the same direction, causing it to fall back toward where you want to be."
  - Without encoder terms, a balanced robot "will drive away until it bumps into something or falls down".
  - — [Pololu Balboa part 4](https://www.pololu.com/blog/666/how-to-make-a-balboa-robot-balance-part-4-a-balancing-algorithm)
- Balanduino (TKJ Electronics, Arduino) uses the cascade style. Wheel position and velocity modify `restAngle` (the PID setpoint):
  - `restAngle -= positionError/positionScaleA` (zone-based gains A–D);
  - `restAngle -= wheelVelocity/velocityScaleStop`;
  - restAngle is clamped to `cfg.targetAngle ± 10°` and slew-limited to ±1° per loop;
  - the angle PID has an I term clamped to ±100 (output in % of PWM, capped at 100).
  - — [Balanduino Motor.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/Motor.ino)
- Another STM32F407 project uses an explicit 3-level cascade:
  - position PID (out ±2) → speed PI (out ±10, as target pitch) → upright PD (out ±100 %);
  - angle error = `target_pitch − pitch`, speed error = `target_speed − avg_speed`.
  - — [cnblogs yu99999come](https://www.cnblogs.com/yu99999come/p/20143444)
- ArduPilot Rover balance bot uses a cascade: the speed controller commands pitch (BAL_PITCH_MAX limits the lean for full throttle), and a pitch PID drives the motors. — [ArduPilot balance-bot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- A cascade troubleshooting guide (blog-grade source) says a flipped outer-loop direction "produces a runaway rather than a slow oscillation". A robot "must lean against the commanded direction of change to slow down". — [IMD knowledge base](https://industrialmonitordirect.com/blogs/knowledgebase/tuning-cascade-pid-outer-loop-filter-input-or-lower-ki)

### Inferences
- Equivalence for the user's car:
  - Write the angle loop as duty = kp·(θ − θ_sp) + kd·ω, with D on the gyro as in MiniBalance, and θ_sp = −(kv·v + ki·x). Then duty = kp·θ + kd·ω + kp·kv·v + kp·ki·x.
  - So the user's cascade is exactly a parallel "positive-feedback" speed loop with equivalent gains Kv_par = 150·kv and Ki_par = 150·ki.
  - The ±3° clamp caps the speed loop's authority at 150 × 3 = 450 duty counts, which is 12.5 % of full PWM (3600). With the 60 % cap that is about 21 % of the usable range. MiniBalance-style code caps only the integral (±8000–10000 encoder-count units), not the total speed-loop output that tightly.
- Correct sign check for the cascade (forward lean = +pitch, forward speed = +v):
  - When the car rolls forward, θ_sp must move backward (negative).
  - The angle loop then sees a larger (θ − θ_sp) and pushes the wheels further forward. This tips the body back, and the car then decelerates.
  - A practical test, from the MiniBalance polarity check: lift the car and turn a wheel forward by hand. The total motor command should push that wheel forward, not brake it.
  - If the car "runs away forward" even with the speed loop active, a sign error is the first suspect. The second suspect is the clamp or integrator saturating; see section 3.
- The parallel form is more common in Chinese kits mainly because of the code template inherited from 平衡小车之家/WHEELTEC. Its advantages are no setpoint-clamp bookkeeping and simple integer math. Its drawback is the counter-intuitive sign. The cascade form is easier to reason about physically (lean angle limits in degrees) and is used by Balanduino and ArduPilot.

### Gaps
- Could not fetch the original 平衡小车之家 PDF manual or the CSDN posts directly, so the "Kp = 200·Ki" rule and the polarity test are known only via consistent search summaries.
- No source found comparing measured performance of cascade vs parallel on the same hardware.

## 2. Loop rates, speed filtering, integral limits / anti-windup, decimation

### Takeaway
The typical design reads the IMU at 200 Hz (5 ms MPU6050 INT) and runs the speed loop at 100 Hz (10 ms). Many MiniBalance ports run all control at 10 ms. Speed is the sum of the two encoders over the period, low-pass filtered with a coefficient of 0.14–0.2 new / 0.8–0.86 old (time constant about 60–70 ms at 10 ms). The position integral is clamped (±8000…±10000 counts) and cleared on stop or fall.

### Cited Findings
- yhbfkp (STM32F103, MiniBalance-derived):
  - The MPU6050 INT pin triggers every 5 ms. Attitude is updated every 5 ms ("更高的采样频率可以改善卡尔曼滤波和互补滤波的效果": a higher rate improves the filter).
  - A toggle flag makes balance/velocity/turn control run every 10 ms ("10ms控制一次").
  - Speed is filtered with 0.86/0.14. The integral is clamped ±10000, and the comment says "积分出位移 积分时间：10ms" (integrating gives displacement, integration step 10 ms).
  - The integral is cleared when the motors are off or the car is lifted.
  - The README says the speed loop is low-pass filtered so that it changes "slowly and gently" to reduce interference with the upright loop.
  - — [yhbfkp/www](https://github.com/yhbfkp/www)
- STM32F767 variant: 100 Hz loop target, filter 0.84/0.16, integral clamp ±8000. A `Movement` ramp of 1.5 per cycle smooths speed commands. — [BGrowl/STM32F767-balance-car](https://github.com/BGrowl/STM32F767-balance-car)
- STM32F407 cascade:
  - single 5 ms period (`dt = 0.005f`);
  - integral limits: upright 50, speed 5, position 1;
  - speed taken directly from encoder deltas without a filter.
  - — [cnblogs yu99999come](https://www.cnblogs.com/yu99999come/p/20143444)
- A 2016 paper on double-cascade control of a two-wheeled vehicle says the speed loop uses PI with a 10 ms execution period, the outer output is kept smooth, and the inner loop responds rapidly (per search summary of the paper). — [Zhang 2016, JAMP](https://doi.org/10.4236/jamp.2016.44069)
- Pololu Balboa: everything runs every 10 ms, and encoder-derived speed is only valid "if integrateEncoders() is called on a regular period". — [Pololu part 3](https://www.pololu.com/blog/665/how-to-make-a-balboa-robot-balance-part-3-encoders), [part 4](https://www.pololu.com/blog/666/how-to-make-a-balboa-robot-balance-part-4-a-balancing-algorithm)
- Balanduino: the restAngle change is slew-limited to ±1° per loop and bounded to ±10°. The angle I term is clamped ±100. — [Balanduino Motor.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/Motor.ino)
- Generic cascade guidance (blog-grade):
  - Run the outer loop every N = 10–20 inner passes, with outer bandwidth about 20× lower.
  - Compute speed over the outer period to reduce quantization.
  - A first-order speed filter adds phase lag of atan(f_x/fc); its corner must sit between the outer crossover and the inner oscillation frequency.
  - Lowering Ki does not remove ripple passed through Kp.
  - Clamp the outer output to a tilt range the inner loop can follow.
  - — [IMD knowledge base](https://industrialmonitordirect.com/blogs/knowledgebase/tuning-cascade-pid-outer-loop-filter-input-or-lower-ki)

### Inferences
- MiniBalance's filter coefficient 0.14 at 10 ms gives τ ≈ 10 ms / 0.14 ≈ 66 ms. 0.2 gives about 45 ms. The user's τ ≈ 100 ms is somewhat slower, so it adds more phase lag in the speed loop. This is acceptable only if the speed gains are small.
- Proven kits use a 2:1 rate ratio (5 ms / 10 ms), not 10–20:1. The heavy low-pass filter plus the small speed gains provide the separation, not decimation.
- Quantization at the user's encoder resolution: 130 rpm × 2050 counts/rev ≈ 4,440 counts/s, which is about 22 counts per 5 ms or 44 per 10 ms at full speed. Near zero speed only a few counts per window are seen, which supports filtering or a 10 ms window.

### Gaps
- No primary source found stating the exact decimation used in the original 平衡小车之家 V1 (some versions are said to run the speed loop at 40 ms or 100 ms; not verified).

## 3. Tuning order, procedure, gain ratios and example values

### Takeaway
The consensus order is:
1. Find the mechanical zero.
2. With the speed and turn loops off, raise angle Kp until the car oscillates at low frequency, then raise Kd until high-frequency jitter appears.
3. Back both off to about 0.6× of those maxima.
4. Check the speed-loop polarity with the angle loop off.
5. Add speed PI with Ki ≈ Kp/200 (MiniBalance rule, i.e. 0.005), tuning Kp so the car holds still.
6. Add turning last.

Absolute numbers are not portable. They depend on PWM range, angle units, encoder counts per sample and the /100 scalings.

### Cited Findings
- Tuning rules from CSDN/Zhihu posts (search summary):
  - Turn off the speed and turn loops first, establish the Kp polarity, then increase Kd until high-frequency oscillation appears when touched.
  - Multiply the found maxima by 0.6 ("根据工程经验，平衡小车的理想参数为最大参数乘以0.6"). The jitter disappears but standing gets worse until the speed loop is added.
  - Speed loop: set Kp = 200·Ki and tune only Kp. Goal: the car balances with speed close to zero.
  - The mechanical zero is the angle at the forward/backward tipping boundary, read on the OLED.
  - — [Zhihu 608663954](https://zhuanlan.zhihu.com/p/608663954), [CSDN Kejane](https://blog.csdn.net/Kejane/article/details/120990477), [CSDN D_SEngineer](https://blog.csdn.net/D_SEngineer/article/details/109304634)
- An EEWorld reference design is summarised as setting speed Ki ≈ 0.005 × Kp, warning that with wrong polarity it "will never be adjusted properly" (search summary; page returned empty on fetch). — [EEWorld reference design](https://en.eeworld.com.cn/Reference_Designs/detail/81973)
- Osoyoo balance car (Arduino kit), worked example in the kit's units:
  - Angle Kp 10 too slow, 20 insufficient, 40 gives "a large amount of low frequency jitter" when pushed.
  - Kd 0.3 removes most low-frequency jitter, 0.5 is better, 0.8 gives high-frequency shaking ("Long-time high-frequency jitter can damage the drive and the motor").
  - Use Kp = 40 and Kd = 0.6 as maxima.
  - Speed loop: Ki_speed 0.1 returns the car to position, 0.4 overshoots. Kp_speed 1.0 → 2.5 → 4.0 improves push rejection. Demo values: Ki_speed = 0.25, Kp_speed = 5.2.
  - Note: Osoyoo tunes speed Ki before Kp, and its ratio is about 1/20, not 1/200.
  - — [Osoyoo lesson](https://osoyoo.com/?p=16122)
- STM32F767 MiniBalance-style, PWM period 21599 (±21599):
  - upright Kp = 800, Kd = 4.8 (angle in degrees, raw gyro);
  - speed Kp = 300, Ki = 1.5 (ratio 1/200), on raw encoder sums;
  - turn Kp = 200, Kd = 5;
  - Mid_Angle default −7°.
  - Tuning order: check directions with wheels raised → calibrate midpoint and upright → speed → turn. "Change one parameter group at a time."
  - — [BGrowl/STM32F767-balance-car](https://github.com/BGrowl/STM32F767-balance-car)
- STM32F407 cascade, TB6612/TB67H450, MOTOR_PWM_MAX 1000, output in %:
  - upright PD Kp = 45, Kd = 1.2 (out ±100 %);
  - speed PI Kp = 5, Ki = 0.1 (out ±10°, target pitch);
  - position PID 1 / 0.05 / 0.1 (out ±2);
  - typical ranges: upright Kp 30–80, Kd 0.5–3; speed Kp 3–10, Ki 0.05–0.5.
  - Tuning order: upright (Kp up until it stands but wobbles, then Kd), then speed, then position.
  - — [cnblogs yu99999come](https://www.cnblogs.com/yu99999come/p/20143444)
- Arduino MiniBalance port reportedly uses Velocity_Kp = 2, Velocity_Ki = 0.01 (ratio 1/200). WHEELTEC B570 port: Velocity_Kp = 100, Velocity_Ki = 1 (with /100 scaling in code) (search summary). — [51hei Minibalance for Arduino](http://www.51hei.com/BBS/forum.php?mod=viewthread&tid=90091), [vesperadev/Mini_Blance_Car](https://github.com/vesperadev/Mini_Blance_Car)
- ArduPilot balance bot:
  - Tune pitch P until it oscillates, then I until it wobbles, then D.
  - Starting values ATC_BAL_P = 3, I = 8, D = 0.1.
  - ATC_BAL_IMAX = 1.
  - Pitch feed-forward ATC_BAL_PIT_FF ≈ 0.4.
  - D "if too high can lead to very fast oscillations"; I "if set too high could lead to slow oscillations".
  - — [ArduPilot balance-bot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- Balanduino: angle PID with I term (I·100·error·dt, clamped ±100) and D scaled by /100. The output is in % of PWM. — [Balanduino Motor.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/Motor.ino)

### Inferences
- Normalising to "% full-scale PWM per degree" (approximate, because the gyro and encoder units differ):
  - F767: 800/21599 ≈ 3.7 %/°.
  - F407: 45 %/° (as written; the units may be radians or the output limit may be applied differently, so unverified).
  - User's car: 150/3600 ≈ 4.2 %/°, which is in the same range as the MiniBalance-style F767 car.
- Kd scaling: MiniBalance Kd multiplies the raw gyro (LSB). At ±2000 °/s the sensitivity is 16.4 LSB/(°/s), so F767's Kd 4.8/LSB ≈ 79 PWM per °/s ≈ 0.36 % per °/s, giving Kd/Kp ≈ 0.1 s. The user's kd = 11 duty per (°/s) (if gyro is in °/s) is 0.31 % per °/s, with Kd/Kp ≈ 0.073 s. This is comparable, so the user's kd is not unusual. Verify the user's gyro units before relying on this.
- The 0.6 back-off rule suggests that if kd = 15 is the chatter limit, about 9–10 would be the textbook choice. kd = 8 gives the slow growing oscillation, so the usable window is narrow. That points to other limits: gyro noise or filter lag, motor deadband or backlash, or the 60 % duty cap.

### Gaps
- No verified absolute default values from the official 平衡小车之家/WHEELTEC manual (7200-count PWM version). The commonly quoted Balance_Kp ≈ 300, Kd ≈ 1, Velocity_Kp ≈ 80, Ki ≈ 0.4 could not be confirmed from a fetchable source.
- Units (deg vs rad, gyro LSB vs °/s) are not stated in several sources.

## 4. Why a P-only speed loop drifts; handling angle setpoint (mechanical zero) error

### Takeaway
Any error in the balance angle (mechanical zero offset, IMU mounting, complementary-filter bias) requires a constant lean to hold still. With only a speed P term that constant correction can only come from a constant speed error, so the car rolls steadily in one direction. A position or integral term (Σspeed = travel) supplies the constant offset and returns the car to its start. Designs also calibrate the mechanical zero explicitly (Middle_angle / Mid_Angle / BAL_PITCH_TRIM / cfg.targetAngle).

### Cited Findings
- Pololu: "If your definition of 90° is even slightly off-balance, the robot will need to keep accelerating", and without encoders "your robot will gradually drift in one direction or the other". Their fix is to add both speed and distance terms. — [Pololu part 3](https://www.pololu.com/blog/665/how-to-make-a-balboa-robot-balance-part-3-encoders), [part 4](https://www.pololu.com/blog/666/how-to-make-a-balboa-robot-balance-part-4-a-balancing-algorithm)
- MiniBalance velocity loop: the integral of speed is displacement ("积分出位移"), clamped ±10000. — [yhbfkp/www](https://github.com/yhbfkp/www)
- STM32F767: Mid_Angle defaults to −7° and must be re-determined after any change to MPU mounting, frame, camera bracket or battery position. — [BGrowl/STM32F767-balance-car](https://github.com/BGrowl/STM32F767-balance-car)
- ArduPilot: if the bot drifts forward, increase BAL_PITCH_TRIM in 0.1° steps; if it drifts backward, decrease it. The drift is attributed to the centre of mass being off-centre. — [ArduPilot balance-bot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- Balanduino: the position error is fed through zone-scheduled gains into restAngle, limited to targetAngle ± 10°. — [Balanduino Motor.ino](https://raw.githubusercontent.com/TKJElectronics/Balanduino/master/Firmware/Balanduino/Motor.ino)
- "Lag or drift in the angle estimate shifts the balance point; the outer loop then compensates with a standing speed error" (blog-grade). — [IMD knowledge base](https://industrialmonitordirect.com/blogs/knowledgebase/tuning-cascade-pid-outer-loop-filter-input-or-lower-ki)
- Tuning blogs determine the mechanical zero as the tipping-point angle read on the OLED before tuning (search summary). — [Zhihu 608663954](https://zhuanlan.zhihu.com/p/608663954)

### Inferences
- With P-only speed feedback, a zero error Δθ gives a steady-state speed v_ss = Δθ / kv (cascade units). In the user's form, the ki·travel term should cancel this.
- The ±3° clamp, though, bounds the total correction. If Δθ plus the lean needed to decelerate exceeds 3°, the offset saturates. The travel term then keeps growing (windup) while the car keeps accelerating, which matches "still runs away forward".
- Proven designs use ±10° (Balanduino) or effectively large limits (MiniBalance integral ±10000 counts × Ki).
- Suggested checks for the user:
  1. Calibrate the mechanical zero first, by hand-balancing and reading the pitch, so the speed loop starts near zero.
  2. Log setpoint_offset. If it sits at −3° or +3° during the runaway, it is saturation or windup. Freeze the travel integration while clamped (conditional integration) and widen the clamp.
  3. If the offset moves the wrong way, it is a sign error.

### Gaps
- No source quantified how many degrees of mechanical-zero error a typical kit has. The only data point is F767's −7° default, which includes the IMU mounting offset.

## 5. Symptom → cause mapping

### Takeaway
- Low-frequency, growing, large-amplitude oscillation: too little damping (Kd too low relative to Kp) or Kp too high.
- High-frequency chatter or jitter: Kd too high (gyro noise amplified), often aggravated by motor deadband or saturation.
- Slow drift or steady rolling: wrong mechanical zero plus a weak or P-only speed loop.
- Runaway that accelerates until it falls: wrong speed-loop sign, a saturated or wound-up outer loop, or no speed loop at all.
- Slow swinging back and forth around the start point: speed or position integral too large.

### Cited Findings
- Angle Kp too high gives large low-frequency jitter when pushed; Kd fixes it; Kd too high gives high-frequency shaking that can damage the driver and motor. — [Osoyoo](https://osoyoo.com/?p=16122)
- ArduPilot: pitch P too high → oscillation; I too high → slow oscillations; D too high → "very fast oscillations". — [ArduPilot balance-bot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- Speed Ki too high (0.4) → overshoot and shocks returning to position; increase speed Kp to stabilise. — [Osoyoo](https://osoyoo.com/?p=16122)
- Without encoder terms the car balances but "drive[s] away until it bumps into something or falls down". — [Pololu part 4](https://www.pololu.com/blog/666/how-to-make-a-balboa-robot-balance-part-4-a-balancing-algorithm)
- Wrong signs between MPU axes, motors and encoders turn correction into positive feedback. — [BGrowl/STM32F767-balance-car](https://github.com/BGrowl/STM32F767-balance-car)
- A wrong outer-loop direction gives runaway, not slow oscillation. Integrator swing appears as a slow swing of the target tilt. Inner-loop ringing leaks into the speed estimate; fix the inner loop before the outer loop. TargetTilt "pinned at the output limit" indicates windup or saturation (blog-grade). — [IMD knowledge base](https://industrialmonitordirect.com/blogs/knowledgebase/tuning-cascade-pid-outer-loop-filter-input-or-lower-ki)
- The speed loop must change "slowly and gently" (heavy low-pass filter) to avoid disturbing the upright loop. — [yhbfkp/www](https://github.com/yhbfkp/www)

### Inferences (mapping the user's symptoms)
- kd 8 → about 1 Hz growing oscillation: classic under-damping. Kd is below the stability margin for kp 150, or the effective D is reduced by complementary-filter or gyro lag. It is consistent with the "Kp too high / Kd too low" pattern.
- kd 15 → duty flipping full-scale several times per second: Kd at or above the high-frequency limit, combined with the 60 % saturation turning it into bang-bang chatter. Gyro noise, motor deadband and gearbox backlash (GA25-370) lower that limit. A light low-pass filter on the D term (ArduPilot has ATC_BAL_FLTD for exactly this) or a slightly lower kp could widen the window.
- kd 11 → stands but drifts and falls: angle loop OK. Drift comes from mechanical-zero or IMU-bias error with no effective position or speed feedback.
- Speed loop added but still runs away forward: the leading causes, in order, are:
  1. Sign of the speed term. Apply the polarity test from section 1.
  2. ±3° clamp saturation plus travel-integral windup. Log the offset and check whether it is pinned.
  3. Too much lag. τ = 100 ms filter plus small kv gives a speed loop too weak to counter the zero error before the car leaves the clamp range.
  4. Mechanical-zero error larger than 3°.
  - Proven kits fix the zero first, then rely on a speed PI whose integral is clamped in encoder counts, not in degrees.

### Gaps
- No source gives a quantitative Kd lower and upper bound as a function of motor time constant or filter delay for small DC-gearmotor robots. LQR-vs-PID comparisons (university notes) were not reached within the tool-call budget.
