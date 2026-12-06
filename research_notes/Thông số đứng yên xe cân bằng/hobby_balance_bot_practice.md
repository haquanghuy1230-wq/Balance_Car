# Hobby/educational two-wheeled balancing robots: parameters and tuning for standing still

Our car for reference: STM32F103, 200 Hz, PWM full scale 3600, kp 150 (4.17 % duty/deg), kd 12 (0.333 % duty per deg/s), Kd/Kp = 0.08 s, duty cap 60 %, deadband offset ±100 (2.8 %), GA25-370 130 rpm, ~2050 counts/rev, 3S.

Conversion rule used below: % duty = gain / PWM_full_scale x 100. Gyro unit assumptions are stated each time; they are the biggest source of uncertainty.

## 1. MiniBalance / 平衡小车之家 / WHEELTEC-style cars: gains, units, ratios, loop structure, sign

### Takeaway
The MiniBalance family uses PD on angle (5 ms) plus a velocity PI on the encoder sum (5-40 ms) that is **added in parallel to the PWM**, not cascaded through a separate target-angle loop with its own dynamics. Upright gains land at about **4.6-5.9 % duty/deg** and **0.15-0.35 % duty per deg/s** (our kp/kd sit inside this range). The velocity loop uses **Ki = Kp/200**, a **0.7/0.3 (or 0.8/0.2) first-order filter** on the encoder sum, and an integral clamp. Its polarity is "positive feedback": the term pushes the wheels further in the direction they are already turning.

### Cited Findings
- **MiniBalance for Arduino (official 平衡小车之家 code)**: `Balance_Kp=15, Balance_Kd=0.4, Velocity_Kp=2, Velocity_Ki=0.01` (`ki = kp/200`). PWM full scale is 255, clamped at 250. Angle is Kalman-filtered (`Q_angle=0.001, Q_gyro=0.005, R_angle=0.5, dt=0.005`). The balance PD runs every 5 ms. The velocity PI runs every 40 ms on `encoder_left+encoder_right`, filtered `Encoder = 0.7*Encoder + 0.3*new`. The integral of the filtered speed (= displacement) is clamped at ±21000. When there is no RC command, the integral is pulled toward zero by 200 per step once it exceeds ±300. The outputs are combined as `Motor1 = Balance_Pwm - Velocity_Pwm + Turn_Pwm` and the integral is cleared when the motors are off. Motors are shut off below 11.1 V or beyond ±40°. — [cnblogs copy of MiniBalance Arduino source](https://www.cnblogs.com/pengwenzheng/p/7804851.html)
  - Conversion: Kp 15/255 = **5.9 % duty/deg**. Kd 0.4/255 = **0.157 % per deg/s**, assuming `KalFilter.Gyro_x` is in deg/s (likely, but not verified in the library). Kd/Kp = 0.027 s.
- **STM32F1 clone of a Bilibili open-source car (MiniBalance style)**: `balance_UP_KP = 600*0.6` (=360), `balance_UP_KD = -1.8*0.6` (=-1.08, on raw gyro), `velocity_KP = -720, velocity_KI = -3.6` (Ki = Kp/200), velocity every 10 ms, same 0.7/0.3 filter, integral clamped and zeroed on fall (|angle|>70°). That builder's mechanical zero was -2.2°, and they say that without it "the car can hardly come to rest". — [iotword](https://www.iotword.com/10594.html)
  - Conversion (assumes the common 7200 ARR at 10 kHz, see the next item, and ±2000 dps gyro = 16.4 LSB/(deg/s); both unverified for this clone): Kp 360/7200 = **5 %/deg**. Kd 1.08 x 16.4 / 7200 = **0.25 % per deg/s**. Kd/Kp ~ 0.05 s.
- STM32 tuning write-up: "usually choose Kp so that motors reach max speed at ±10°; with 10 kHz PWM, kp ranges 0-720", which implies 7200 full scale and at most 10 %/deg. — [2048ai / 微光feng](https://2048ai.net/681da907a5baf817cf49f166.html)
- **MiniBalance chassis + STM32F1 (Red_Point)**: Kp raised to 550 (large low-frequency oscillation) and Kd to 2.5 (high-frequency jitter), then x0.6 gives **Kp 330, Kd 1.5**. — [cnblogs Red_Point](https://www.cnblogs.com/tureno/articles/19138807)
  - Conversion (same 7200 / 16.4 LSB assumptions): **4.6 %/deg**, **0.34 % per deg/s**, Kd/Kp ~ 0.075 s. This is very close to our 4.17 %/deg and 0.33 % per deg/s.
- **野火 (Fire) open-source STM32 car**: Kp found at -320 (oscillating) and Kd -1.7 (jitter starts at -1.8), giving final Kp = -192, Kd = -1.02 after x0.6. The builder still had back-and-forth motion and blamed the mechanical zero. — [firebbs](https://www.firebbs.cn/forum.php?extra=page%3D1&mod=viewthread&tid=30341)
- **WxxGreat/STM32-Balance-Car** (F103C8T6, Mahony, 10 ms loop, velocity every 20 ms): output is `Balance_PID_Result + Velocity_PID_Result`, applied to the angle with a trim (`imu.Roll + 0.3f`). The author derives that a cascaded velocity -> target-angle loop is algebraically the same as adding the velocity PI directly to the PWM: `a = Kp*θ + Kd*θ' − Kp*[kp1*Err_v + ki1*ΣErr_v]`. The author used **Ki = Kp/100** instead of /200 and scaled upright Kp, Kd by **x0.8** before adding the velocity loop. — [GitHub WxxGreat](https://github.com/WxxGreat/STM32-Balance-Car)
- **Velocity-loop polarity**: several sources say the speed loop must be "positive feedback". Test it with the upright loop disabled: turn one wheel by hand and both wheels should keep accelerating in that direction to max speed. If they decay to zero or one wheel turns the other way, the encoder phase or sign is wrong. The reasoning: to stop forward motion the body must tilt back, which requires driving the wheels forward harder first. — [cnblogs Red_Point](https://www.cnblogs.com/tureno/articles/19138807); [CSDN Youngmember](https://blog.csdn.net/Youngmember/article/details/133758651); [firebbs](https://www.firebbs.cn/forum.php?extra=page%3D1&mod=viewthread&tid=30341)
- The speed filter coefficient "is generally 0.3, an empirical value, to prevent the car from running away", and "Kp = 200 Ki". — [CSDN Youngmember](https://blog.csdn.net/Youngmember/article/details/133758651)

### Inferences
- **Velocity gain in our units** (MiniBalance Arduino, approximate): Velocity_Kp = 2 per (L+R count per 40 ms) = 0.78 % duty per sum-count/40 ms. If MiniBalance counts ~390 per wheel rev (13-line hall x 30:1, single-edge interrupt; *unverified, could be 780*), then 1 sum-count/40 ms = 12.5 counts/s per wheel = 0.032 rev/s. That gives **Kv ≈ 24 % duty per wheel rev/s** (±2x), or about **0.012 % duty per count/s with our 2050-count encoder (≈ 0.43 duty units of 3600 per count/s)**. Ki = Kp/200 per 40 ms integration step gives **≈ 3 % duty per wheel revolution of displacement** (±2x), or about **0.054 duty units per count of displacement**. Wheel diameter and motor speed also differ, so treat these only as an order-of-magnitude starting point.
- MiniBalance runs the velocity PI 8x slower (40 ms) than the balance PD and filters it heavily (τ ≈ 0.1 s). The velocity term is therefore a slow, small correction. At standstill it adds at most a few % duty, versus a balance term of ~5 %/deg.
- Our failed cascade made 1-2 s swings worse. Plausible causes, all consistent with these sources: (a) wrong velocity-loop sign. It must push in the direction of motion, which looks like "positive feedback", and a sign-flipped loop gives slow divergent swings. (b) Velocity Kp too large relative to the upright loop. The sources say a large speed Kp "weakens the upright loop" and causes swaying, and fix it by lowering speed Kp and raising upright Kd. (c) Upright Kp/Kd not de-rated (x0.6-0.8) before adding the velocity loop.

### Gaps
- No primary STM32 MiniBalance / WHEELTEC source file was retrieved. CSDN and download pages blocked fetching. Figures from memory such as `Balance_Kp=300, Kd=1, Velocity_Kp=80, Ki=0.4` or WHEELTEC `25500/135` with a /100 scale could **not** be verified and are excluded.
- MiniBalance encoder counts per rev, gyro LSB scale, and the Kalman library Gyro_x units were not confirmed.

## 2. Other projects: loop structures and values

### Takeaway
Arduino DC-motor kits (Elegoo Tumbller, MiniBalance Arduino) use the same pattern: PD balance at 200 Hz plus PI speed at 25 Hz, summed into the PWM. Stepper bots (YABR, B-ROBOT) output speed or acceleration instead of duty. They fight drift with a slowly adapting angle setpoint (YABR) or a speed PI producing the target angle (B-ROBOT). ArduPilot uses a PID on pitch plus a pitch trim parameter for drift.

### Cited Findings
- **Elegoo Tumbller** (Arduino Nano, 7.4 V, TB6612): `kp_balance = 55, kd_balance = 0.75; kp_speed = 10, ki_speed = 0.26; kp_turn = 2.5, kd_turn = 0.5`. Balance PD = `kp*(kalman.angle-0) + kd*Gyro_x` every 5 ms. Speed PI every 40 ms on `(L+R)*0.5` counts, filter `0.7*old + 0.3*new`, integral clamped ±3000. Output `pwm = balance - speed_output ± rotation`, constrained to ±255. Kalman `Q_angle=0.001, Q_gyro=0.005, R_angle=0.5, K1=0.05`. — [Bowreso (code excerpts)](https://bowreso.com/balanced-control/); [Medium, Tom Wilson](https://medium.com/@tomw3115/programming-the-elegoo-tumbller-self-balancing-robot-part-4-9d207eefc2e9); [Arduino forum](https://forum.arduino.cc/t/elegoo-tumbller-robot-code-what-do-each-ring-mean/1155778)
  - Conversion: Kp 55/255 = **21.6 %/deg**, Kd 0.75/255 = **0.29 % per deg/s** (if Gyro_x is in deg/s). Ki_speed/Kp_speed = 1/38, much larger than 1/200. The very high Kp likely reflects the low-voltage motors and small wheels (inference).
- Elegoo's explanation of the speed loop: the measured angle always deviates from the true vertical, so the car "will accelerate towards the inclined direction". A speed loop is needed "so that the balanced car can stay still". — [Arduino forum](https://forum.arduino.cc/t/elegoo-tumbller-robot-code-what-do-each-ring-mean/1155778)
- **YABR (Joop Brokking, steppers, 250 Hz)**: `pid_p_gain = 15, pid_i_gain = 1.5, pid_d_gain = 30` (D is on error difference per 4 ms loop), output clamped ±400 and mapped nonlinearly to stepper pulse interval.
  - **Output deadband**: `if (pid_output < 5 && pid_output > -5) pid_output = 0;`. Brokking: this "prevents the nervous behavior when the robot is in balance".
  - **Self-trimming setpoint**: when no command is given, `self_balance_pid_setpoint += 0.0015` if output < 0, and `-= 0.0015` if output > 0, every loop. "It's almost impossible to perfectly balance the robot and make it come to a complete standstill... the robot will constantly adapt its position until it comes to a complete standstill."
  - **Brake term**: `if (|pid_output|>10) pid_error_temp += pid_output*0.015`.
  - **Complementary filter**: `angle_gyro = angle_gyro*0.9996 + angle_acc*0.0004` at 250 Hz.
  - **Yaw-pitch cross-coupling compensation**: `angle_gyro -= gyro_yaw*0.0000003`, for an IMU mounted slightly out of square.
  - Sources: [Arduino forum code copy](https://forum.arduino.cc/t/comprehension-questions-self-balancing-robot/679395); [Brokking.net code video notes](http://www.brokking.net/Video_78.html); [YABR Q&A](http://www.brokking.net/yabr_qanda.html)
- **B-ROBOT EVO2 (jjrobots, steppers, ~100 Hz)**: `KP 0.32, KD 0.050, KP_THROTTLE 0.080, KI_THROTTLE 0.1`, plus `KP_RAISEUP 0.1, KD_RAISEUP 0.16` for the stand-up phase.
  - True cascade: `target_angle = speedPIControl(estimated_speed_filtered, throttle, ...)`, clamped ±max_target_angle. `control_output += stabilityPDControl(angle, target_angle, Kp, Kd)`. The accumulation means the PD commands motor **acceleration**, and the stepper speed is the integral.
  - Speed filter `0.9*old + 0.1*new`.
  - The D term acts on the measurement (`input - input_old`) plus a limited setpoint-change term.
  - Sources: [BROBOT_EVO2.ino](https://github.com/jjrobots/B-ROBOT_EVO2/blob/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino); [Control.ino](https://raw.githubusercontent.com/jjrobots/B-ROBOT_EVO2/master/Arduino/BROBOT_EVO2/Control.ino)
- **ArduPilot Rover balance bot**: pitch controller tuned first in Manual mode.
  - Docs list starting values P = 3, I = 8, D = 0.1 (as returned by the page fetch; worth re-checking), `ATC_BAL_PIT_FF 0.4`, `ATC_BAL_IMAX 1`, `MOT_THST_EXPO -0.5` "for stable pitch at both small and large angles".
  - Order: increase P until it oscillates, then I until it wobbles back and forth, then D for responsiveness.
  - Symptoms: high P gives oscillation, high I gives **slow** oscillation, high D gives **very fast** oscillation.
  - Drift: adjust `BAL_PITCH_TRIM` in 0.1 steps.
  - Source: [ArduPilot balance bot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- An ArduPilot developer found tuning "seems to require large ATC_BAL_D", but overshoot remained when D was too high. Moving speed feed-forward to a lean-angle feed-forward allowed lower gains and less bobbing. — [ArduPilot forum (search summary)](https://discuss.ardupilot.org/t/rover-3-5-0-rc1-available-for-beta-testing/35032?page=2)
- Low-quality source to discount: a cnblogs "两轮平衡车PID闭环控制系统" article (upright Kp 45, Kd 1.2, speed Kp 5, Ki 0.1, 5 ms) runs on **simulated** sensor data, so its values are not hardware-validated. — [cnblogs yu99999come](https://www.cnblogs.com/yu99999come/p/20143444)

### Inferences
- If ArduPilot's P acts on pitch error in radians with throttle in -1..1 (my understanding of AR_AttitudeControl, not confirmed on the page), then P = 3 is about **5.2 % throttle/deg**, consistent with MiniBalance.
- Two ways to stop drift recur:
  - (1) A slow integral on wheel displacement (MiniBalance/Tumbller Ki), effectively a position hold.
  - (2) A slowly self-adjusting angle setpoint (YABR: 0.0015° per 4 ms = 0.375 °/s max slew; ArduPilot: manual trim). Option (2) is a very low-gain I term on output sign and is mechanically simple to add on top of PD.

### Gaps
- Joop Brokking's own YABR text has no explicit discussion of gain units in % duty, because steppers have no duty. B-ROBOT gains are not convertible to % duty.
- Sainsmart and ODrive/brushless balancer values were not found within the tool budget.

## 3. Tuning order and symptoms of each gain

### Takeaway
The consensus order is: **mechanical zero -> upright Kp (polarity, then increase to large low-frequency oscillation) -> upright Kd (increase to small high-frequency jitter) -> multiply both by 0.6 (some use 0.6-0.9, or 0.8) -> encoder polarity -> velocity loop polarity (positive feedback) -> velocity Kp with Ki = Kp/200 -> trim upright Kd if it still sways -> deadband.** Slow, large rocking points to Kp too high, Kd too low, the velocity loop too strong, or the wrong zero. Fast small jitter points to Kd too high.

### Cited Findings
- **Mechanical zero**: hand-tilt the car forward to the tipping point and read the angle, do the same backward, and average the two. "Whatever loop, the car must first be able to stand briefly by itself; otherwise tuning any parameter is pointless." Reported values: -2.2°, -2.5°. "One or two degrees of error matter a lot, especially when the IMU is mounted high." — [iotword](https://www.iotword.com/10594.html); [cnblogs Red_Point](https://www.cnblogs.com/tureno/articles/19138807); [2048ai](https://2048ai.net/681da907a5baf817cf49f166.html); [firebbs](https://www.firebbs.cn/forum.php?extra=page%3D1&mod=viewthread&tid=30341)
- **Upright Kp**: with other gains zeroed, increase Kp until "low-frequency oscillation that persists a while". **Kd**: increase until the car stands and pushing it causes high-frequency jitter (switch motors off quickly at that point). Then "by engineering experience multiply Kp and Kd by 0.6". — [iotword](https://www.iotword.com/10594.html); [CSDN Youngmember](https://blog.csdn.net/Youngmember/article/details/133758651)
- With the upright loop only, "the car will not fall but runs off in one direction". This is normal, and the speed loop is what makes it stand still. Sign of a good PD alone: it "can hold steady for about 5 s". — [iotword](https://www.iotword.com/10594.html); [2048ai](https://2048ai.net/681da907a5baf817cf49f166.html)
- **Velocity loop**: tune Kp only, with Ki = Kp/200. Target: after release the car "moves little and stops quickly". Speed Kp too small: the car still "sprints in a straight line". Too large: "the integral action exceeds the upright loop, the car charges one way or oscillates". If it sways at the end, slightly raise upright Kd. — [iotword](https://www.iotword.com/10594.html); [cnblogs Red_Point](https://www.cnblogs.com/tureno/articles/19138807); [CSDN Youngmember](https://blog.csdn.net/Youngmember/article/details/133758651)
- WxxGreat: a larger speed Kp stops running away but weakens the upright loop and causes "wobbling to a stop". The fix is to lower speed Kp and raise upright Kd. — [GitHub WxxGreat](https://github.com/WxxGreat/STM32-Balance-Car)
- 2048ai: increase the speed loop until the car jitters, then back off. "Slowly swinging back and forth in place means the speed loop is about right." Final upright gains are x0.6-0.9 of the found limits. — [2048ai](https://2048ai.net/681da907a5baf817cf49f166.html)
- ArduPilot: high P causes oscillation, high I slow oscillation, and very high D very fast wobble. Low D also causes wobbling. — [ArduPilot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html); [ArduPilot issues](https://ardupilot.org/rover/docs/balance_bot-issues.html)

### Inferences
- Our symptoms are slow 1-2 s swings with PD only, sometimes stable. In these sources' terms this is the "large low-frequency" mode. Typical causes are a wrong mechanical zero (the PD has no I, so a 1° zero error is a constant 4 % duty push, and the car runs off and recovers) and the missing or ill-signed speed loop. Kp 150 (4.2 %/deg) is already in the normal range, so blindly raising Kp is not indicated.
- Our Kd/Kp (0.08 s) is at the high end of the computed examples (0.027-0.075 s). That is consistent with the "x0.6 of the jitter limit" practice, if no high-frequency jitter is visible.

### Gaps
- No source gives a quantitative criterion such as phase margin. Everything is visual and heuristic.

## 4. Mechanical and electrical factors for standstill

### Takeaway
The sources repeatedly name gearbox backlash, motor deadzone, CoG height and battery voltage. Deadzone compensation has a sweet spot: too low gives rocking and drift, too high gives jitter. Tires, PWM frequency and driver decay mode are rarely discussed with numbers.

### Cited Findings
- **Backlash**: "gear play makes fine balancing hard. Change motors to get backlash as low as possible." — [ArduPilot issues](https://ardupilot.org/rover/docs/balance_bot-issues.html)
- **CoG / battery placement**: a low CoG topples quickly, and weak motors may not keep up. Raising the batteries needs more motor torque. Use batteries closer to the wheels with fast, low-torque motors, and raise them with slow, high-torque motors. — [ArduPilot issues](https://ardupilot.org/rover/docs/balance_bot-issues.html)
- **Minimum throttle / deadzone**: too low and "the bot rocks back and forth, struggles to balance, may drift". Too high and it "balances but wobbles". — [ArduPilot issues](https://ardupilot.org/rover/docs/balance_bot-issues.html)
- STM32 deadzone tuning: if, after tuning both loops, the swing is large or you feel the restoring force only after 2-3° of tilt, add a deadzone offset to the PWM. Increase it until jitter appears, then back off. — [2048ai](https://2048ai.net/681da907a5baf817cf49f166.html)
- **Battery**: a battery about 1 V low made the car unable to stand regardless of Kp and caused resets on acceleration. MiniBalance cuts the motors below 11.1 V on 3S. — [2048ai](https://2048ai.net/681da907a5baf817cf49f166.html); [MiniBalance Arduino source](https://www.cnblogs.com/pengwenzheng/p/7804851.html)
- **Motor-to-motor mismatch**: MiniBalance adds a `DIFFERENCE` constant to one motor "to compensate motor and mounting differences". — [MiniBalance Arduino source](https://www.cnblogs.com/pengwenzheng/p/7804851.html)
- **Output deadband** (YABR): zero the output when |output| < 5 of 400 (1.25 % of range). This removes "nervous behavior" at balance. — [Brokking.net](http://www.brokking.net/Video_78.html)
- **IMU mounting**: a slightly tilted IMU couples yaw into pitch, and the robot drifts while turning. YABR compensates with `gyro_yaw*0.0000003`. — [YABR Q&A](http://www.brokking.net/yabr_qanda.html)
- **Pick-up detection** (MiniBalance): if the encoders run at max with the angle near 0 and az is high, stop the motors and clear the integral. This matters once an encoder integral is added. — [MiniBalance Arduino source](https://www.cnblogs.com/pengwenzheng/p/7804851.html)

### Inferences
- With a ±100 (2.8 %) deadband offset and Kp 4.2 %/deg, the deadband corresponds to ~0.7° of tilt. If the offset under-compensates, the car must lean that much before the wheels move, which produces a slow limit cycle. ArduPilot's "too low min throttle -> rocking" matches.
- The short ST-Link tether can exert a torque comparable to a ~1° zero error on a light car. It should be considered when re-measuring the mechanical zero, and the zero re-measured after the tether is removed.

### Gaps
- No source with numbers was found on soft vs hard tires, PWM frequency choice (beyond "10 kHz -> ARR 7200"), DRV8871 decay mode, or battery-voltage feed-forward compensation of duty in hobby projects.

## 5. Sensor and filter settings

### Takeaway
Hobby projects use either the "Kalman" class from MiniBalance/Tumbller (Q_angle 0.001, Q_gyro 0.005, R_angle 0.5) or a complementary filter with a **much heavier gyro weight** than ours. YABR uses 0.9996 at 250 Hz, a τ of about 10 s, versus our 0.99 at 200 Hz, a τ of about 0.5 s. All of them use the **gyro rate directly as the D input** rather than differentiating the angle (except YABR, which differentiates its error each loop).

### Cited Findings
- MiniBalance Arduino and Tumbller: Kalman `Q_angle=0.001, Q_gyro=0.005, R_angle=0.5, C_0=1, dt=0.005, K1=0.05`. D term = `Gyro_x` from the filter (gyro rate). — [MiniBalance Arduino source](https://www.cnblogs.com/pengwenzheng/p/7804851.html); [Bowreso](https://bowreso.com/balanced-control/)
- YABR: integrates raw gyro (`*0.000031` = 1/(131*250)), then corrects with `0.9996/0.0004`. The accelerometer angle is clamped to ±8200 raw. "Because the corrections are so small the accelerometer peaks caused by vibrations will stay unnoticed." — [Arduino forum code copy](https://forum.arduino.cc/t/comprehension-questions-self-balancing-robot/679395); [Brokking.net](http://www.brokking.net/Video_78.html)
- B-ROBOT: an extra 0.99/0.01 low-pass on the angle (only within ±15°). Speed estimate low-passed 0.9/0.1. D on measurement. — [BROBOT_EVO2.ino](https://github.com/jjrobots/B-ROBOT_EVO2/blob/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino)
- WxxGreat STM32 car: Mahony AHRS, with a few seconds of self-calibration at power-up before enabling the PID. — [GitHub WxxGreat](https://github.com/WxxGreat/STM32-Balance-Car)
- A YABR-based builder reportedly fixed a non-balancing robot by adding Kalman/complementary filtering rather than changing gains. — [Arduino forum (search summary)](https://forum.arduino.cc/t/self-balancing-robot-cant-keep-balance/563517)

### Inferences
- Our alpha 0.99 at 200 Hz gives the accelerometer a ~0.5 s time constant. The wheels' horizontal acceleration during a 1-2 s swing then leaks into the angle estimate, which biases the angle toward the direction of acceleration. This can sustain slow rocking. Raising alpha to ~0.995-0.998 (τ 1-2.5 s) is closer to common practice, provided the gyro bias is calibrated at startup.

### Gaps
- No project's MPU6050 DLPF register setting (CONFIG 0x1A) was confirmed. The B-ROBOT MPU6050.ino fetch was truncated before the init values.
