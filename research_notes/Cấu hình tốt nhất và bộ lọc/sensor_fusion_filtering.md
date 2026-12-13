# Sensor fusion and noise filtering for this two-wheel balance car (STM32F103 + MPU6050, 200 Hz)

Car parameters used below (from the task brief, not re-measured): dt = 5 ms; CF pitch = 0.997*(pitch + rate*dt) + 0.003*atan2(ax, az), so tau = dt*0.997/0.003 = 1.66 s and crossover f_c = 1/(2*pi*tau) = 0.096 Hz. DLPF_CFG = 3 (44/42 Hz). D-term gyro LPF alpha 0.44, so tau about 6.4 ms (about 25 Hz). Speed LPF alpha 0.2, so tau about 22 ms. Encoder: 2050 counts/rev and about 0.1 mm/count, so wheel circumference is about 205 mm and **r is about 32.6 mm** (derived). The jitter is +/-1.2 deg at a 0.3-0.6 s period, i.e. **1.7-3.3 Hz**.

## Q1. Complementary vs 1-D Kalman (angle + bias) vs Mahony/Madgwick vs EKF: accuracy, tuning, CPU cost, and the value of online bias estimation

### Takeaway
For single-axis pitch on a balancing robot, the published experiments find **no meaningful accuracy gain from a Kalman filter over a well-tuned complementary filter**. One paper on a real MPU6050 balancing robot calls the KF "average at best". On this car, the KF's online bias estimation would remove at most about 0.05 deg of steady pitch error. **Switching filter is not worth it, and it would not touch the +/-1.2 deg jitter.**

### Cited Findings
- TKJ Electronics / Lauszus (2012) 1-D KF: state x = [angle, gyro_bias]. Defaults are **Q_angle = 0.001, Q_bias (Q_gyroBias) = 0.003, R_measure = 0.03**, which the author says "works perfectly for most IMUs". Tuning advice: raise Q_bias if the angle drifts, lower Q_angle for faster response, and note that a larger R_measure gives a slower response. The author admits the complementary filter is simpler and that others built working balancing robots with a fine-tuned CF. His claim that the CF "is not as accurate" is stated without measurements. — [TKJ blog, 2012](https://blog.tkjelectronics.dk/2012/09/a-practical-approach-to-kalman-filter-and-how-to-implement-it/)
- TKJ `Kalman.cpp` constructor uses the same defaults (0.001f / 0.003f / 0.03f). Per `getAngle()` call it does about **12 float multiplications + 2 float divisions** plus about 10 add/subtract. — [TKJElectronics/KalmanFilter Kalman.cpp](https://github.com/TKJElectronics/KalmanFilter/blob/master/Kalman.cpp)
- Laddach, Łangowski, Zubowicz (Bull. Pol. Acad. Sci. 2022; arXiv 2023) built a real two-wheeled balancing robot with an **MPU6050** (+/-250 deg/s, +/-2 g, DLPF not used) and an encoder as the angle reference. They compared Kalman, alpha-beta and complementary filters at sample periods of 2/5/10/20 ms. Conclusion: "the performance of both considered Kalman filters is average at best… the tests carried out indicate that in the case under consideration these [KF] assumptions have not been met… considering either of the non-Kalman filters results in comparable estimate precision." They also found MPU6050 gyro bias over 2 h (5x10^6 samples) varied only between about -1.42 and -2.46 deg/s with small long-horizon relative change. So "an approach based on single value bias estimation remains competitive", i.e. a one-time boot calibration is adequate. — [Laddach et al., arXiv:2309.12169](https://arxiv.org/abs/2309.12169)
- Chudzik (Int. J. Electronics & Telecom., 2021): balancing vehicle, STM32F303 at a 100 Hz loop, encoder-referenced tests of a CF and a linear KF. Conclusion: "Due to the small tilt angles … there is no significant nonlinearity in the model, so it is sufficient to use a complementary or linear Kalman filter." The vehicle-stability tests were run with the **complementary** filter. — [Chudzik 2021](https://journals.pan.pl//Content/118892/PDF/35_3217_Chudzik_sk.pdf)
- Higgins (IEEE TAES, 1975): a complementary filter is a **steady-state Kalman (Wiener) filter** for this class of problem. Once its gain converges, a fixed-gain KF is a CF. (Seen via search excerpt and secondary citations only; full text not read.) — [Higgins 1975 PDF](https://allaboutcircuits.com/uploads/articles/A_comparison_of_complementary_and_kalman_filtering.pdf)
- Büscher et al. (Sensors, 2021) ran full 3-D fusion on a **Cortex-M0+ at 48 MHz without an FPU**. Time per sample in 32-bit float: **EKF 3.963 ms, Madgwick 1.142 ms, Mahony 0.758 ms, complementary 0.782 ms**. 32-bit fixed point cut all of these by about 50%. Mean orientation error was nearly identical across filters (float: KF 1.557 deg, Madgwick 1.657, Mahony 1.588, **complementary 1.489**). The complementary filter was the most accurate or tied. — [Büscher et al. 2021, PMC8069451](https://pmc.ncbi.nlm.nih.gov/articles/PMC8069451)
- Madgwick (2010 internal report): the IMU version needs **109 scalar arithmetic operations per update** (277 for MARG). (From search snippet of the report.) — [Madgwick 2010 report](https://courses.cs.washington.edu/courses/cse466/14au/labs/l4/madgwick_internal_report.pdf)
- MPU6050 datasheet (Rev 3.1, 2011): gyro ZRO initial tolerance +/-20 deg/s and ZRO variation over -40..+85 C of +/-20 deg/s. Total RMS noise is 0.05 deg/s-rms (DLPF 100 Hz) and rate noise density is 0.005 deg/s/sqrt(Hz). This is consistent with the car's measured 0.04 deg/s noise. — [InvenSense PS-MPU-6000A Rev 3.1](https://cdn.sparkfun.com/datasheets/Components/General%20IC/PS-MPU-6000A.pdf)

### Inferences
- **Steady-state error from residual gyro bias in this CF is bias x tau = 0.01-0.03 deg/s x 1.66 s = 0.017-0.05 deg.** The online bias estimate of a KF (or the integral term in Mahony) can only remove this. That is 25x smaller than the 1.2 deg jitter and 20x smaller than the 1 deg/hour balance-point shift. A KF with bias estimation is "not worth it" for drift.
- Mahony and Madgwick are 3-D quaternion filters. For one axis with small roll they collapse to a complementary filter: Mahony's PI version is exactly a CF plus a bias integrator, the same structure as TKJ. They add cost (Madgwick's 109 ops vs about 6 for the CF) and no benefit for pitch-only balance. **Not worth it.**
- A full EKF is about 5x the CPU of a CF (Büscher) and is no more accurate. **Not worth it.**
- CPU cost of the TKJ 1-D KF on the F103: roughly 25-30 soft-float operations. This is my estimate of cycle counts, not a measurement: at about 30-100 cycles per soft-float op it comes to roughly 1-3k cycles, i.e. 15-40 us at 72 MHz, or <1% of the 5 ms budget. CPU is **not** a reason to avoid it. The `atan2f` already in the loop probably costs more. It can be checked with the DWT cycle counter.
- An equivalent upgrade costs one line instead of a KF: add a slow bias integrator to the CF (Mahony-style): `bias += Ki*(acc_pitch - pitch)*dt`. Even this buys only about 0.05 deg here, so it is optional.

### Gaps
- No source gave measured cycle counts for the 1-D TKJ filter or the CF on a Cortex-M3 without an FPU. The figure above is an estimate.
- The Laddach Table 2 MSE numbers were garbled by PDF extraction (column alignment lost), so I quote only the authors' written conclusion, not per-filter MSE values.

## Q2. Compensating accelerometer contamination from horizontal acceleration (wheel-accel subtraction, |a| gating)

### Takeaway
Encoder-based subtraction of the car's linear acceleration is the principled fix and is used in the literature. Magnitude gating (|a| ≠ g) is nearly **blind to horizontal acceleration**: a 1 deg error changes |a| by only 0.015%. On this car the CF's 1.66 s time constant already suppresses accel contamination at the jitter frequency to about 5%, and **constant-speed cruising has no horizontal acceleration at all**. So the ~1 deg cruising offset is not accelerometer contamination.

### Cited Findings
- Laddach et al. correct the accelerometer measurements using the **encoder** (translational motion) before filtering. They describe the correction layer as rejecting the interference caused by robot motion ("the interference caused by changes in the angle of tilt … has been rejected by the correction"). They also fitted 5th-order polynomial scale corrections per axis, which reduced accel MSE from 0.048 to 0.027 m/s² (x) and from 0.035 to 0.029 m/s² (y). — [Laddach et al., arXiv:2309.12169](https://arxiv.org/abs/2309.12169)
- An adaptive complementary filter on an MPU6050 balancing robot (Duke student blog, undated; figures from about Dec 2025) lowers the accelerometer weight when external acceleration is detected. A fixed-gain CF "showed overshoot oscillations … during acceleration". Results are **qualitative only**: no numbers, formula or thresholds given. Treat as weak evidence. — [Zhou, Duke blog](https://sites.duke.edu/junyanzhou/?p=46)
- B-ROBOT EVO2 (jjrobots, open source) uses a plain complementary filter and no accel compensation. — [B-ROBOT_EVO2 source](https://raw.githubusercontent.com/jjrobots/B-ROBOT_EVO2/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino)

### Inferences (calculations for this car)
- **Size of the contamination:** a sustained horizontal acceleration a_h gives an accel-angle error of about a_h/g rad. A 1 deg error needs a_h = 0.17 m/s².
- **Why |a| gating fails here:** a horizontal acceleration is orthogonal to gravity, so |a| = g*sqrt(1 + (a_h/g)²), which is about g*(1 + 0.5*(a_h/g)²). At a_h = 0.17 m/s², |a| changes by **0.015%**. That is undetectable under +/-2 deg vibration noise and dwarfed by the sensor's own 3% scale error. Gating only catches vertical bumps and shocks. Gating against 1.000 g would also misfire on this sensor, because it reads 0.968 g at rest; it would have to compare against the calibrated rest magnitude.
- **The CF already filters most of it:** accel leakage gain is |1/(1 + j*omega*tau)|. At 2 Hz this is 1/(2*pi*2*1.66) = **0.048**. During the jitter the sensor (mounted at height h above the axle) sees tangential acceleration h*theta_ddot. For +/-1.2 deg at 2 Hz, theta_ddot is about 3.3 rad/s². With h = 0.1 m (assumed) that is 0.33 m/s², i.e. about 1.9 deg of accel-angle error, which leaks as about **0.09 deg**. This is negligible and **does not produce the 1.2 deg jitter**.
- **Where compensation would matter:** a speed change Δv over a time much shorter than tau shifts the CF pitch by about Δv/(g*tau). Examples: Δv = 0.3 m/s gives about 1.05 deg (decaying with tau = 1.66 s), and Δv = 0.05 m/s gives about 0.18 deg. So compensation helps **start/stop transients and speed-command steps**, and helps standstill balance very little.
- **Cheap implementation:** the accel path is low-passed at 0.1 Hz, so the noisy double-differentiated encoder signal is fine. Use `acc_pitch_corr = atan2(ax - a_wheel/g, az)` with a_wheel = (v_k - v_{k-1})/dt from the already-computed wheel speed (in m/s, sign per axis convention). The quantization step is huge per sample (0.1 mm/(5 ms)² = 4 m/s² per count), but the 0.003 weight averages it out. Equivalently, subtract Δv*(1-alpha)/(g*dt) from the pitch each step.
- **Cruising offset (~1 deg below standstill):** at constant speed a_h = 0, so contamination is zero. The offset is most likely a **real lean** that the controller needs to hold drive torque against rolling and gear friction (torque balance m*g*l*sin(theta) = tau_drive), or speed-loop structure. This is a control and physics effect, not a sensor error, and it is consistent with the wheels-up test ruling out sensor bias.

### Gaps
- I found no source with **quantified** before/after benefit (e.g. deg RMS) of encoder-based accel compensation on a hobby balance bot.
- The IMU height h above the axle was not given. The 0.09 deg leakage figure scales linearly with h.

## Q3. MPU6050 configuration: DLPF bandwidth vs lag at 200 Hz, DMP, accelerometer calibration (3% error)

### Takeaway
DLPF 44/42 Hz (CFG=3) is the right choice for a 200 Hz sample rate. It anti-aliases below the 100 Hz Nyquist frequency at a cost of 4.8 ms delay. Going to 20 Hz adds 3.5 ms, and 10 or 5 Hz add 9-14 ms, which would cost balance phase margin for no pitch benefit. The **3% |a| error is within datasheet tolerance and largely cancels in atan2(ax, az)**. A 6-point calibration would improve sensor numbers but not the jitter. The DMP offers nothing this CF doesn't already do.

### Cited Findings
- MPU-6000/6050 register 26 (CONFIG) DLPF table. Each entry is accel BW / delay; gyro BW / delay:
  CFG0: 260 Hz / 0 ms; 256 Hz / 0.98 ms (gyro Fs 8 kHz)
  CFG1: 184 / 2.0; 188 / 1.9
  CFG2: 94 / 3.0; 98 / 2.8
  **CFG3: 44 / 4.9; 42 / 4.8**
  CFG4: 21 / 8.5; 20 / 8.3
  CFG5: 10 / 13.8; 10 / 13.4
  CFG6: 5 / 19.0; 5 / 18.6
  Sample rate = gyro output rate / (1 + SMPLRT_DIV), with gyro output rate 1 kHz when DLPF is enabled. — [MPU-6000 Register Map (RM-MPU-6000A)](https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf)
- Temperature: T(C) = TEMP_OUT/340 + 36.53. — [MPU-6000 Register Map](https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf)
- Accelerometer specs: sensitivity initial calibration tolerance **+/-3%**, sensitivity change vs temperature +/-0.02 %/C, nonlinearity 0.5%, cross-axis +/-2%, zero-g initial tolerance +/-50 mg (X, Y) and +/-80 mg (Z). **Zero-g change over 0..+70 C: +/-35 mg (X, Y), +/-60 mg (Z).** Noise PSD 400 ug/sqrt(Hz). — [MPU-6000/6050 datasheet Rev 3.1](https://cdn.sparkfun.com/datasheets/Components/General%20IC/PS-MPU-6000A.pdf)
- DMP: "Typically, motion processing algorithms should be run at a high rate, often around 200 Hz… The DMP can be used… to minimize power, simplify timing… and save valuable MIPS on the host processor." In other words it offloads timing and computation; no accuracy advantage is claimed. — [MPU-6000/6050 datasheet Rev 3.1, §7.9](https://cdn.sparkfun.com/datasheets/Components/General%20IC/PS-MPU-6000A.pdf)
- B-ROBOT EVO2 does **not** use the DMP. Its header says "Angle estimation using complementary filter", with control at 100 Hz. — [B-ROBOT_EVO2 source](https://raw.githubusercontent.com/jjrobots/B-ROBOT_EVO2/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino)
- Laddach et al. ran the MPU6050 **without** the internal DLPF on a balancing robot (1.5 ms sampling) and filtered in software instead. — [Laddach et al.](https://arxiv.org/abs/2309.12169)

### Inferences
- **DLPF choice:** the accel channel goes through the CF's 0.1 Hz low-pass, so accel DLPF bandwidth hardly matters for pitch: vibration noise is already rejected. The gyro DLPF matters for the D-term and loop delay. The current chain is gyro DLPF 4.8 ms + software 25 Hz LPF about 6.4 ms, so **about 11 ms total**. A cleaner equivalent is DLPF CFG4 (20 Hz, 8.3 ms) with the software D-term LPF removed. That gives about 8 ms total with similar noise rejection. This is a small, optional change, worth trying only if D-gain tuning is lag-limited. Do **not** go to 10 or 5 Hz (13-19 ms).
- **DLPF CFG2 (94/98 Hz)** with a 200 Hz sample rate puts the corner near Nyquist (100 Hz), which risks aliasing motor/gear vibration into the 5 ms samples. Avoid it.
- **3% |a| error:** a common scale error on ax and az cancels in atan2(ax, az). Only differential scale (spec allows about 2% cross-axis and per-axis differences) and zero-g offsets bias pitch. A constant offset is absorbed in the balance-point trim. A 6-point calibration would make |a| read 1.000 g and reduce the pitch error at large tilt angles, but **it changes nothing in the 1.7-3.3 Hz jitter band and nothing in a constant balance offset**. Low priority. It is only worth doing if |a| gating is implemented, since gating needs the correct rest magnitude.
- **Balance point drifting about 1 deg per hour:** a plausible sensor cause is accel zero-g **temperature drift**. The spec of +/-35 mg over 70 C is about 0.5 mg/C worst case, i.e. about 0.03 deg/C of pitch, so 1 deg would need about 35 C of warming at worst-case drift. Typical parts are better, so temperature alone probably explains only part of it. Other candidates are battery voltage sag (changing motor gain and the speed-loop equilibrium) and mechanical creep. **Cheap diagnostic: log TEMP_OUT (reg 0x41/0x42) alongside pitch and the balance point over an hour.** If they correlate, a 1st-order temperature compensation of the ax offset (or of the balance setpoint) is the fix. A better filter is not.
- **DMP:** it gives a quaternion at up to 200 Hz, but it needs a firmware blob upload over I2C and offers no accuracy gain over this CF. **Not worth it.**

### Gaps
- The register map revision/date was not visible in the extracted text.
- I found no measured typical (as opposed to max) MPU6050 zero-g temperature coefficient.
- I found no source quantifying DMP latency.

## Q4. Encoder speed estimation at low speed (M/T, timing-based, Kalman / alpha-beta observer)

### Takeaway
The M/T method (pulse count + edge timing) eliminates low-speed quantization and is standard in motor drives. But on this car the quantization (2 cm/s per count per 5 ms, about 0.6 cm/s rms before filtering) is already well filtered, and the speed loop's job is low-frequency. **Gearbox backlash, not quantization, decouples the motor-shaft encoder from the wheel**, and no estimator recovers wheel motion inside the backlash. A cheap and genuinely relevant fix is to **remove the body-rotation component from the encoder speed**, as B-ROBOT does.

### Cited Findings
- M method (fixed time window, count pulses) degrades at low speed through position quantization. The T method (time between edges with a fast clock) is accurate at low speed but suffers time quantization at high speed. M/T combines both and is "widely used". At very low speed M/T still suffers delay and missing pulses near the critical velocity. Observer and Kalman estimators exist but typically need a plant model. (Synthesised from search excerpts of several academic papers; individual papers not read in full.) — [Electronics 2019, 8(3):361](https://mdpi.com/2079-9292/8/3/361); [UCC thesis](https://cora.ucc.ie/bitstreams/4f10a085-f75d-4b41-86fa-8d431d4dfe69/download)
- B-ROBOT EVO2 speed estimate: `actual_robot_speed = (speed_M1 + speed_M2)/2; angular_velocity = (angle - angle_old)*25.0; estimated_speed = -actual_robot_speed + angular_velocity; estimated_speed_filtered = 0.9*estimated_speed_filtered + 0.1*estimated_speed` at 100 Hz, i.e. **alpha 0.1 at 10 ms, tau about 95 ms**. It explicitly adds the body pitch rate to the wheel-relative speed. — [B-ROBOT_EVO2 source](https://raw.githubusercontent.com/jjrobots/B-ROBOT_EVO2/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino)
- Laddach et al. include an encoder in the measurement system and use alpha-beta filters as cheap alternatives to KF, finding comparable precision. — [Laddach et al.](https://arxiv.org/abs/2309.12169)

### Inferences (numbers for this car)
- **Quantization level:** 1 count per 5 ms = 0.1 mm / 5 ms = **2 cm/s** step. The uniform rms error of one difference sample is about 2/sqrt(12) = 0.58 cm/s. The noise of a position difference is high-pass (e_k - e_(k-1)), so the alpha = 0.2 LPF removes most of it; the residual is roughly 0.1-0.2 cm/s rms (estimate). The **position loop sees no quantization noise beyond 0.1 mm**. Quantization is therefore an unlikely driver of a 0.3-0.6 s jitter.
- **Body-rotation artifact:** the encoders measure wheel rotation **relative to the body**, so v_ground = r*(omega_wheel_rel + theta_dot) (sign depends on convention). During the jitter (+/-1.2 deg = 0.021 rad at omega of about 14 rad/s), theta_dot is about 0.29 rad/s, so r*theta_dot is about 0.0326 x 0.29 = **+/-0.95 cm/s of spurious speed**. That is about half a quantization step and sits exactly in the jitter band. It feeds the pitch oscillation back into the speed loop. **Adding r*gyro_rate (already available, already filtered) to the wheel speed is a one-line change that removes a feedback path at the jitter frequency.** This is the only estimation change in this list with a plausible direct effect on the jitter. It needs a test: compare the jitter amplitude with and without it.
- **M/T or timer-capture speed:** possible on the F103 (encoder-mode timer plus a capture timestamp), but it gives a cleaner low-speed signal that the slow speed loop does not need. **Low value** unless the speed-loop gain is raised a lot.
- **Kalman / alpha-beta wheel-speed observer:** this would fuse encoder position with commanded PWM or acceleration. It cannot see through backlash: when the gears are in the dead band the motor encoder moves while the wheel doesn't, or the reverse. **Not worth it** for the jitter problem.

### Gaps
- I found no balance-bot-specific source comparing M vs M/T vs observer speed estimates with numbers.
- The gearbox ratio and backlash angle were not available, so the size of the backlash dead band in encoder counts cannot be computed.

## Q5. Filtering the D-term and the speed signal: lag vs noise trade-offs and typical choices

### Takeaway
The current choices are in the normal range. D-term: gyro rate directly (not a differentiated angle), DLPF 42 Hz + 25 Hz software LPF, about 11 ms total. Speed: tau about 22 ms, faster than B-ROBOT's about 95 ms. The gyro is clean (0.04 deg/s), so the D-term LPF mostly fights vibration. Retuning these filters can shave a few ms of lag but **will not remove backlash-driven jitter**.

### Cited Findings
- B-ROBOT EVO2: speed LPF 0.9/0.1 at 100 Hz (tau about 95 ms). A separate 0.99/0.01 angle filter is used only for telemetry. — [B-ROBOT_EVO2 source](https://raw.githubusercontent.com/jjrobots/B-ROBOT_EVO2/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino)
- Chudzik notes that filtering, "especially with higher-order filters, causes a delay of the signal and the occurrence of a dynamic error in the measurement of the tilt angle. This error adversely affects the vertical stability." — [Chudzik 2021](https://journals.pan.pl//Content/118892/PDF/35_3217_Chudzik_sk.pdf)
- MPU6050 gyro total noise is 0.05 deg/s-rms at a 100 Hz DLPF, so the sensor-noise contribution to the D-term is tiny. — [Datasheet Rev 3.1](https://cdn.sparkfun.com/datasheets/Components/General%20IC/PS-MPU-6000A.pdf)
- Chinese 平衡小车 tutorial practice (a first-order 0.8/0.2 speed filter is often quoted) could not be confirmed from a primary source in this search. Forum posts confirm a first-order CF on the MPU6050 is the norm, but they give no numbers. — [21ic forum thread](https://bbs.21ic.com/icview-3138748-2-1.html)

### Inferences
- **D-term delay budget:** at the 2.2 Hz jitter frequency, 11 ms of delay is 8.7 deg of phase. At a balance-loop crossover of, say, 5-10 Hz (not measured), it is 20-40 deg, which is significant. Removing one of the two cascaded gyro low-passes (or using DLPF 20 Hz alone) saves about 3 ms, i.e. 5-10 deg of phase at crossover. That margin helps if D-gain is being limited by oscillation. **Small potential benefit; try it only with logging.**
- **Speed LPF:** with tau = 22 ms the filter adds 15.7 deg of phase at 2 Hz. A slower filter (tau 50-100 ms, B-ROBOT-like) would give the speed loop less authority in the 2-3 Hz jitter band. That could help if the speed loop is exciting backlash, as the brief suspects, but it slows disturbance rejection, so the 4-7 cm drift could grow. This is a **control-tuning experiment, not a sensing improvement**. Pair it with the body-rotation correction from Q4.
- **Speed-loop notch or band-stop at the jitter frequency:** I found no sources for this. It is speculative and listed only as an option to test, not as a recommendation.

### Gaps
- No primary Chinese tutorial (e.g. 平衡小车之家 manual) was fetched, so their exact filter constants are unverified.
- The balance-loop crossover frequency of this car is unknown, so the phase-margin figures are illustrative.

## Q6. For each option: will it reduce the +/-1.2 deg jitter or the drift on THIS car? Ranked recommendation

### Takeaway
The estimator is **not** the bottleneck. At 1.7-3.3 Hz the CF pitch is about 95-99% gyro, and the gyro noise (0.04 deg/s) and bias error (0.05 deg) are tiny, so the +/-1.2 deg jitter is real body motion and not estimation noise. No fusion algorithm will remove it. Only two changes plausibly touch the jitter: (a) removing body rotation from the speed signal, and (b) reducing speed-loop authority or lag in the 2-3 Hz band. For the hour-scale balance shift, the useful step is a diagnostic (temperature logging), not a new filter.

### Cited Findings
- Real MPU6050 balancing-robot experiments find Kalman, alpha-beta and complementary filters give comparable precision, with KF "average at best". — [Laddach et al.](https://arxiv.org/abs/2309.12169)
- A CF or linear KF is sufficient at small tilt angles. — [Chudzik 2021](https://journals.pan.pl//Content/118892/PDF/35_3217_Chudzik_sk.pdf)
- 3-D fusion filters give nearly identical accuracy, with the CF the cheapest or tied and the EKF about 5x the CPU. — [Büscher et al. 2021](https://pmc.ncbi.nlm.nih.gov/articles/PMC8069451)
- A CF equals a steady-state KF. — [Higgins 1975](https://allaboutcircuits.com/uploads/articles/A_comparison_of_complementary_and_kalman_filtering.pdf)

### Inferences: ranked list (estimates; none has been tested on this car)

| Rank | Option | Effect on +/-1.2 deg jitter | Effect on drift / balance shift | Cost | Verdict |
|---|---|---|---|---|---|
| 1 | Add body pitch rate to encoder speed: v = r*(omega_rel + theta_dot), as B-ROBOT does | **Plausible reduction.** It removes a +/-0.95 cm/s artifact that sits exactly in the jitter band | Neutral | 1 line, gyro rate already available | **Do it, A/B test** |
| 2 | Log MPU TEMP_OUT with pitch / balance point over 1 h | None | **Diagnoses** the 1 deg/h shift (temperature vs battery vs mechanical) | Few lines | **Do it** (diagnostic) |
| 3 | Speed-loop filtering/gain in the 2-3 Hz band (slower speed LPF, tau 50-100 ms) | Possible reduction if the speed loop excites backlash | May **worsen** the 4-7 cm initial drift | Parameter change | Experiment, with logging |
| 4 | Cut D-term lag: DLPF 20 Hz and drop the 25 Hz software LPF (or keep DLPF 42 and the software LPF, not both) | Indirect. About 3 ms less lag, slightly more phase margin | None | 2 lines | Optional, try if D-gain is limited |
| 5 | Encoder-based accel compensation (subtract Δv/dt from ax) | None (CF already rejects at 2 Hz) | Reduces start/stop transients (about 1 deg per 0.3 m/s step); minimal at standstill | ~3 lines | Only if moving/driving matters |
| 6 | Temperature compensation of accel offset or balance setpoint | None | Fixes the hour-scale shift **if** rank 2 shows correlation | Small + calibration run | Conditional on rank 2 |
| 7 | 6-point accel calibration | None | None for a constant trimmed offset; corrects |a| to 1 g | Calibration procedure | Low priority (needed only for |a| gating) |
| 8 | CF + Mahony-style bias integrator | None | Removes at most 0.05 deg | 1 line | Not worth it |
| 9 | TKJ 1-D Kalman (Q_angle 0.001, Q_bias 0.003, R 0.03) | None | Removes at most 0.05 deg | About 30 lines, <1% CPU | **Not worth it** |
| 10 | |a|-gated accel weight | None | None (blind to horizontal accel: 0.015% |a| change per 1 deg) | Small | **Not worth it** |
| 11 | Madgwick / Mahony quaternion, EKF, DMP | None | None | Medium to high | **Not worth it** |
| 12 | M/T or capture-based speed, Kalman wheel-speed observer | Unlikely (backlash is invisible to the motor encoder) | Marginal | Medium (timer capture) | Not worth it now |

Additional inferences:
- **Why the filter can't be the cause of the jitter:** CF accel leakage at 2 Hz is 4.8%. Even the worst-case +/-2 deg of vibration noise on the accel angle leaks as at most +/-0.1 deg, and much less for vibration at motor frequencies. The gyro path is clean. So the estimated pitch faithfully shows a real +/-1.2 deg oscillation. This is consistent with the brief's backlash + friction + speed-loop hypothesis, which is a mechanical and control issue.
- **The 4-7 cm initial drift** is set by the speed and position loops and the initial balance-point error. A 0.05 deg sensor bias produces a negligible steady lean force. Better fusion will not change it.
- **Sensor numbers are already at datasheet level** (0.04 deg/s noise vs 0.05 spec, 0.01 deg pitch std at rest). Any filter upgrade would only improve already-good numbers.

### Gaps
- No source measured how jitter amplitude in a hobby balance bot depends on speed-signal body-rotation compensation. Rank 1 is reasoned from B-ROBOT's code and kinematics, not from a published A/B result.
- Backlash magnitude, the balance-loop crossover frequency and the IMU mounting height were not available, so the effect sizes above are order-of-magnitude.
