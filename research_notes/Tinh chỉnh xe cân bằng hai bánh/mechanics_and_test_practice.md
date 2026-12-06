# Mechanical design factors and test/diagnosis practice for small two-wheeled balance robots

Context assumed for the calculations: GA25-370 130 rpm (12 V) gearmotors, 3S 18650 pack (about 12.6 V full, 11.1 V nominal), a total mass of about 1–1.5 kg, CoM 8–15 cm above the axle, and 65 mm wheels. The wheel diameter is **assumed**, not confirmed. Re-run the numbers with the real wheel size and CoM height.

## 1. Centre-of-mass height, fall time constant, battery placement, wheel diameter and grip

### Takeaway
Raising the CoM makes the body fall more slowly: the unstable pole is about sqrt(g/L) and the time constant is tau = sqrt(L/g). That gives the controller more time. The cost is more wheel travel, more wheel speed and more motor reaction torque per degree of lean. The practical rule (ArduPilot) is: fast, low-torque motors → battery low near the wheels; slow, high-torque motors → battery high. This car has slow 130 rpm motors, which points to a high battery, but its limited top speed is a competing constraint (see section 2).

### Cited findings
- For the upright pendulum, the pole has a positive real part, and "as the stick length decreases… the magnitude of the pole increases, and thus, the system is more unstable and harder to control." With a cart, the pole is ±sqrt((M+m)g/(M·l)). The simple form sqrt(g/l) ignores the cart mass. — [Understanding Robust Control Theory via Stick Balancing (arXiv 1606.03520)](https://arxiv.org/pdf/1606.03520)
- MIT control notes define the pendulum time constant as tau = sqrt(l/g), so the unstable pole is at about ±1/tau. — [MIT, Lundberg, inverted pendulum notes](https://www.mit.edu/people/klund/papers/UNP_pendulum.pdf)
- Tall pendulums fall more slowly than short ones, because angular acceleration is inversely proportional to length. — [Wikipedia: Inverted pendulum](https://en.wikipedia.org/wiki/Inverted_pendulum)
- A University of Utah lab handout has students try a shorter pendulum to see whether it is harder to control. Its notes say to make the pendulum longer for easier control. — [Utah ECE3510 Inverted pendulum lab](https://my.ece.utah.edu/~ece3510/Lab_Invpend_S19.pdf)
- ArduPilot's balance-bot troubleshooting page says a CoG near the wheels makes the vehicle topple quickly, so the motors may not keep up. A higher CoG falls more slowly but needs more motor torque. With fast, low-torque motors, keep the batteries close to the wheels. With slow, high-torque motors, raise them. — [ArduPilot Balance Bot: Common Issues and Fixes](https://ardupilot.org/rover/docs/balance_bot-issues.html)
- A Cornell ECE4760 robot (130–150 rpm 12 V gearmotors rated 5.6 lb-in, 3" rubber wheels) put the batteries "at the very top", saying "raising the center of gravity improves the stability of the robot." It chose rubber tires for grip on smooth surfaces. — [Cornell ECE4760 F2015 self-balancing robot](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2015/dc686_nn233_hz263/final_project_webpage_v2/dc686_nn233_hz263/)
- An arXiv build report also places the battery at the top to keep the CoG high. It is a single build, not a controlled comparison. — [Simple Two-wheel Self-Balancing Robot Implementation (arXiv 2303.12067)](https://arxiv.org/pdf/2303.12067)
- Forum builders' experience varies. One Arduino forum user put a 2200 mAh LiPo at the highest point "to decrease the angular acceleration." A RobotShop builder found that moving both batteries to the top helped stability while driving but "led to more drifting" when standing still. — [Arduino forum: Balance Bot PID Tuning](https://forum.arduino.cc/t/balance-bot-pid-tuning/430431/2); [RobotShop forum: balancing robot question](https://community.robotshop.com/forum/t/yet-another-balancing-robot-question/69222) (both via search snippets, not fully read)
- General robotics guidance (UF design lab) says that for statically stable robots a high CG increases tipping under acceleration. This is the opposite intuition, and it does not apply to an actively balanced inverted pendulum. — [UF Design Lab: Center of Gravity](https://web.mae.ufl.edu/designlab/Class%20Projects/Background%20Information/Center%20of%20gravity.htm)
- Wheel size: the ground force is F = tau_motor / r_wheel, so a larger wheel gives less thrust per unit of torque. — [On the Control of Self-Balancing Unicycles (arXiv 1511.04171)](https://arxiv.org/pdf/1511.04171) (via search summary)
- Pololu Balboa: for gear ratio, "torque is approximately proportional to the gear ratio and speed is inversely proportional." It recommends 80×10 mm wheels, with 90 mm and 70 mm as options. It warns that as the battery drains, the motor supply voltage drops, "which will make the motors slower." — [Pololu Balboa 32U4 user guide](https://www.pololu.com/docs/0J70/all)
- Sample parameter set for a small robot: mass 1.12 kg, wheel radius 0.045 m, CoG height 0.1 m, gear ratio 34. — [arXiv 2309.14086, PID via LQR for a two-wheeled balancing robot](https://arxiv.org/pdf/2309.14086)

### Inferences
- Numbers for tau = sqrt(L/g), point-mass model: L = 8 cm → 90 ms; 12 cm → 111 ms; 15 cm → 124 ms; 25 cm → 160 ms. A real body with distributed mass has an effective length I_pivot/(m·l) that is somewhat larger than l, so these figures are slightly pessimistic. In the linear model a small error grows by a factor e every tau, so 0.1° → 2° takes about 3·tau, roughly 0.3–0.4 s. Going from 2× to 4× L gains only √2 in time.
- The loop rate needs to be much faster than tau. The usual 5–10 ms loop (Pololu uses 10 ms) is 10–20× faster than tau, which is adequate. Filter latency matters much more: Cornell found that an IIR-filtered angle made balancing "impossible" until they switched to a complementary filter.
- Battery as the heaviest part: moving a 3×18650 pack (about 140–150 g) from the axle to the top raises the CoM noticeably on a car of about 1 kg. Expect the angle setpoint ("mechanical median", 机械中值) to change whenever the battery moves. The setpoint must be re-measured after any mechanical change.
- Grip: rubber tires on a hard, clean floor are the norm. Slippery tires break the assumption that wheel motion equals ground motion, so recovery from large pushes fails first. Carpet has the opposite problem: it adds rolling resistance that can mask poor tuning (section 4).

### Gaps
- No controlled hobby-scale study measured success rate against CoM height. The evidence is physics plus builder anecdote, and the anecdotes partly conflict: high battery = more stable while driving but more drift when standing (RobotShop).
- The real wheel diameter of this car was not given. All speed numbers below assume 65 mm.

## 2. Motor speed and torque headroom vs CoM height and wheel size

### Takeaway
For a car of about 1.2 kg with GA25-370 130 rpm motors, wheel speed limits recovery, not torque. At a 60% duty cap the wheel top speed (about 0.25–0.3 m/s with 65 mm wheels) is about what a 10° recovery needs. That matches the observed "recovers from about 10° but not more." Slow 130 rpm motors are on the low side for this job.

### Cited findings
- GA25-370 130 rpm 12 V vendor data disagrees between sellers, and there is no official datasheet. Kitsguru lists a 45:1 ratio, rated torque 1 kg·cm, stall torque 3.6 kg·cm, stall current 1.3 A. The Aslong 25D 12 V 130 rpm listing says 1 kg·cm. — [Kitsguru 25GA370 130 RPM](https://kitsguru.com/products/25ga370-dc-12v-130rpm-reduction-motor-high-torque); [RobotShop Aslong 25D 12V 130RPM](https://www.robotshop.com/products/aslong-motor-25d-12v-130rpm-1kgcm-brushed-dc-gear-motor-w-encoder)
- ArduPilot: "toppling at higher speeds" happens because the motors lack torque at speed, and the fix is to lower cruise speed or the maximum pitch. It also uses a pitch limiter that reduces the allowed pitch when throttle passes a threshold, "to reduce the chance of falling over from throttle saturation." — [ArduPilot issues](https://ardupilot.org/rover/docs/balance_bot-issues.html); [ArduPilot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- Cornell robot: without encoders, it gradually built up speed until "the motor speed saturates" and then fell. — [Cornell ECE4760](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2015/dc686_nn233_hz263/final_project_webpage_v2/dc686_nn233_hz263/)
- Pololu: once balanced, a robot without position/speed terms "will drive away until it bumps into something or falls down." Also: "the way to stop it from driving away in one direction is to accelerate even faster in the same direction." — [Pololu blog: Balboa balance part 4](https://www.pololu.com/blog/666/how-to-make-a-balboa-robot-balance-part-4-a-balancing-algorithm)
- Lower battery voltage makes the motors slower (Pololu). Low battery voltage is a common reason a robot stops balancing (Arduino forum). — [Pololu 0J70](https://www.pololu.com/docs/0J70/all); [Arduino forum thread](https://forum.arduino.cc/t/balance-bot-pid-tuning/430431/2)

### Inferences (own calculations, not from a single source)
- **Top wheel speed**: v = rpm/60 · π · D. With 130 rpm and 65 mm wheels, v ≈ 0.44 m/s at the rated 12 V with no load. At 11.1 V nominal it is about 0.41 m/s, at a 60% duty cap about 0.25 m/s, and lower still under load and with a sagging battery.
- **Holding acceleration**: to stop the lean from growing at angle θ the base must accelerate at a ≈ g·tanθ. At 5° that is 0.86 m/s², at 10° 1.73 m/s², at 15° 2.6 m/s². This does not depend on CoM height.
- **Torque check**: for m = 1.2 kg at 10°, the force is m·a ≈ 2.1 N, about 1.04 N per wheel. With r = 32.5 mm that is about 0.034 N·m ≈ 0.35 kg·cm per wheel, well below the rated 1 kg·cm. Wheel and rotor inertia add some, but torque is not the main limit at these angles.
- **Speed needed**: in the linearised fall from rest at θ0, the CoM's horizontal speed relative to the wheel reaches about θ0·sqrt(g·L)·sinh(t/tau). Just to match it at t ≈ tau, the wheel needs about 1.2·θ0·sqrt(g·L). For L = 0.12 m that is about 0.22 m/s at 10° and 0.33 m/s at 15°. To get the wheel back under the CoM, the base must exceed that speed. In practice add 1.5–2× margin for loop delay, deadband and slip. So at a 60% cap, about 0.25 m/s is roughly the 10° limit, which is consistent with the symptom.
- **Effect of height**: the required speed scales with sqrt(L), so a taller robot needs more top speed for the same recovery angle even though it falls more slowly. The required reaction torque on the body scales with m·g·L·sinθ. This is why ArduPilot says a higher CoG "requires more torque."
- **Effect of wheel size**: speed ∝ D and force ∝ 1/D. Since speed is the binding constraint here, larger wheels (for example 80–85 mm) or a faster gear option (for example 280 rpm) would raise recoverable angle and runaway headroom. Raising the 60% duty cap also helps if the driver and battery allow it.
- **Runaway**: a lean bias (wrong setpoint, uneven mass) means the car must accelerate continuously to stay up. It reaches the speed cap within a second or two and then falls. That fits the "runs away in one direction and falls" symptom. The fixes are the speed/position loop (encoders) and a correct setpoint, not more angle gain.

### Gaps
- There is no measured torque-speed curve for the specific GA25-370 130 rpm unit used. Vendor figures conflict, so measure no-load rpm at battery voltage and the stall current.
- I found no published rule of thumb (for example "wheel top speed ≥ N × sqrt(gL)") from a primary source. The numbers above are first-principles estimates.

## 3. External disturbances during testing: cables, hands, surface, and how builders avoid them

### Takeaway
No source measured the effect of a USB/debugger cable on balance. But builders consistently tune with the robot fully free on a hard floor, use wireless links or on-board controls for gains and telemetry, and note that surfaces such as carpet can hide problems. An ST-Link cable that has already been seen restraining the car should be treated as an uncontrolled external force. Its data is suspect until the test is repeated untethered.

### Cited findings
- ArduPilot tunes balance bots live over a **telemetry radio**, not a cable: GCS_PID_MASK=4, Mission Planner "Tuning" graph of piddesired/pidachieved/P/I/D, and a raised PID_TUNING message rate. — [ArduPilot Tuning the Balance Bot](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- Cornell's robot avoided reprogramming during tuning: three potentiometers set Kp/Ki/Kd live and an LCD showed the values. A push-button zeroed the tilt setpoint "to compensate for uneven loads." Programming used a PICKit 3 over USB. — [Cornell ECE4760](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2015/dc686_nn233_hz263/final_project_webpage_v2/dc686_nn233_hz263/)
- Cornell also found that a 12 V 3 A wall adapter "seemed to shut down when the motors jittered or suddenly switched direction at maximum speed." This shows that bench/tethered power differs from battery power. — same source
- STM32 balance-car projects in Chinese use an HC-05 Bluetooth module with a PC 上位机 (host program) that plots waveforms of each PID loop for live tuning. — [CSDN STM32 balance car](https://blog.csdn.net/wyc0701/article/details/138082334); [21ic F28035 balance car](https://bbs.21ic.com/icview-3491322-1-1.html) (via search summaries)
- PiTeR tuning guide: "Tune on a hard surface. Carpet can make a robot appear to stand still when tuning isn't complete." — [PiTeR balance tuning](https://github.com/Guzunty/Pi/wiki/PiTeR-balance-tuning)
- Pololu recommends running the Balboa on soft surfaces such as carpet and adding a bumper cage, to **protect electronics from falls**. This is for protection, not for tuning quality. — [Pololu 0J70](https://www.pololu.com/docs/0J70/all)
- Generic robotics point: tethering during development "is not the bandwidth; it is the elimination of the variable." This refers to communications reliability, not mechanical force. — [Kentino build guide](https://kentino.com/blogs/build-guide/robot-networking-wi-fi-tethers-5g-and-why-latency-matters)
- Synthiam's SainSmart balance-robot guide recommends starting with USB for simplicity, then moving to Bluetooth. — [Synthiam Balance Robot](https://synthiam.com/Support/Hardware/Balance-Robot)

### Inferences
- Ways to remove the cable for this car, cheapest first:
  - **(a)** Keep ST-Link connected only for flashing. Run tests on battery with the cable unplugged, and log to RAM or a ring buffer. Read the buffer over SWD after the run with the car lying still.
  - **(b)** HC-05/HC-06 or an ESP32 on a spare UART for streaming angle, gyro, PWM and encoder data at 50–200 Hz.
  - **(c)** If a cable is unavoidable, hang it slack from overhead (a loop from above the car's height, following it). Run A/B tests with and without the cable to check it.
- ST-Link V2 clones can also supply 3.3 V or 5 V. Make sure the MCU is not partly powered or grounded through the PC during motor runs. This was not verified from a source; treat it as a check item.
- Hand-holding near the car adds force through the air flow and the cable. A safety string should be slack, from above, and only catch the car after a fall begins.

### Gaps
- I found no quantitative source on how much force or torque a USB/SWD cable applies, or on a measured "with vs without tether" comparison. Recommend the A/B test above.
- I could not access MiniBalance/平衡小车之家 original documentation. The 21ic page was captcha-protected, so Chinese-community specifics come from search summaries.

## 4. Can an inverted pendulum stand still while leaning, with motors pushing and wheels not turning?

### Takeaway
On a hard floor with negligible rolling resistance, no. If the wheels and body are motionless, the horizontal ground force is zero, so the net wheel torque is zero, so the body gets no restoring torque against gravity. The CoM must then be exactly above the axle. A steady, seconds-long stillness at a reported 1.5–2° lean beyond setpoint therefore means one of the following:
- **(a)** The setpoint or IMU offset is wrong, and the CoM really is over the axle at that reading, with 12% duty inside the motor deadband.
- **(b)** An external force, such as the ST-Link cable, a hand, or a wall.
- **(c)** A large rolling-resistance or contact moment from a soft surface, such as carpet.

Gearbox static friction alone cannot hold it, because it is internal between body and wheel.

### Cited findings
- **Mechanical median (机械中值)**: defined as the body angle at which the car, with motors not turning and lightly held, balances by itself for a short time. The upright-loop target is set around this angle. — [CSDN article via search summary](https://blog.csdn.net/A4581FDSDSE)
- DC gearmotors have a dead zone from static friction and gearbox losses (two-wheeled robot paper, gear ratio about 49.86). Static friction at the actuator produces a dead zone that generates limit cycles in an inverted pendulum. — [Search summary of Yale GRAB lab / Waterloo papers](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf); [Campbell, Waterloo, friction & inverted pendulum](https://math.uwaterloo.ca/~sacampbe/preprints/fric2.pdf)
- Drive-train friction, rolling friction, backlash and sensor bandwidth are known causes of limit cycles in balancing wheeled robots. Friction compensation reduces but does not eliminate them. — [Vasudevan et al. JMR 2015](https://www.eng.yale.edu/grablab/pubs/Vasudevan_JMR2015.pdf) (via search summary)
- Cornell robot: motors have "a minimum PWM duty cycle threshold below which they do not move," which caused a minor wobble. — [Cornell ECE4760](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2015/dc686_nn233_hz263/final_project_webpage_v2/dc686_nn233_hz263/)
- ArduPilot: if minimum throttle (deadband compensation) is too low, the vehicle rocks back and forth, may drift and topple. If it is too high, it stays up but wobbles. Gearbox backlash adds wobble, and the only fix listed is lower-backlash motors. — [ArduPilot issues](https://ardupilot.org/rover/docs/balance_bot-issues.html)
- Carpet can make a robot appear to stand still when tuning is incomplete (PiTeR). — [PiTeR](https://github.com/Guzunty/Pi/wiki/PiTeR-balance-tuning)
- If the CoM is offset from zero pitch, the vehicle is not in equilibrium and drifts. ArduPilot fixes this with pitch trim, and accelerometer calibration is invalidated by bumps, crashes or changed connections. — [ArduPilot issues](https://ardupilot.org/rover/docs/balance_bot-issues.html)

### Inferences (physics argument, first principles)
- **Free-body argument**, with the body and wheels motionless:
  1. *Whole system, horizontal*: F_ground + F_external = 0. With no external force, F_ground = 0.
  2. *Wheel, moments about the axle*: τ_motor (+ gearbox friction torque) = F_ground·r + N·e, where e is the forward offset of the normal force. That offset is the rolling-resistance arm, and it is about 0 on hard floor with firm tires. So τ_motor ≈ 0 + N·e.
  3. *Body, moments about the axle*: τ_motor = m·g·l·sinθ_true.
  4. Combining: m·g·l·sinθ_true = N·e (+ external moment). On a hard floor, e ≈ 0, so θ_true ≈ 0. The CoM is over the axle whatever the IMU says.
- **How much contact offset a lean needs**: for m = 1.2 kg, l = 0.10 m and θ = 2°, m·g·l·sinθ ≈ 0.041 N·m. That needs e ≈ 3.5 mm of normal-force offset (N ≈ 11.8 N). Rubber on a hard floor (rolling-resistance coefficient about 0.01–0.02, r ≈ 32 mm) gives only about 0.3–0.6 mm. Thick carpet or very soft tires might approach a few mm. An external cable can easily supply the equivalent force: about 0.041/0.10 = 0.4 N applied near the CoM height, roughly 40 g-force.
- **Most likely explanations, in order:**
  - **(1) Setpoint/IMU-offset error.** The controller's "0" is not the true balance angle, so the car really is balanced (CoM over axle) at a reading of +1.5–2°. 12% duty sits inside the GA25-370 deadband, so the wheels do not turn. Several seconds of stillness is then possible only because the remaining error is tiny, and it would still tend to diverge. Check: measure the mechanical median by hand, motors off, and compare it with the setpoint. Check MPU6050 mounting tilt and accelerometer offset.
  - **(2) Cable support.** The ST-Link cable is already known to restrain the car. The car "standing" at a lean is exactly what an external horizontal force produces. Check: repeat untethered.
  - **(3) Surface.** Carpet or a soft mat.
  - **(4) Integral term in the deadband**, also a symptom. If an angle-I or speed-I term exists, it should keep integrating the constant error until duty leaves the deadband. If duty stays flat at 12% for seconds, either there is no I, I is clamped, or the error the integrator sees is zero. The last case would again point to a setpoint mismatch.
- **Gearbox static friction or non-backdrivability**: this torque acts between body and wheel, exactly like motor torque. Per step 2, the wheel still needs a ground reaction to pass it on, so it cannot hold a lean on a hard floor. On a free-standing car, stiction only creates a deadband, which produces limit cycles and lurches, not a stable lean.
- **Deadband compensation**: practitioners add a minimum PWM offset in the direction of the command (ArduPilot "minimum throttle"). Measure the start-up duty of each motor separately with wheels in the air and on the ground. They often differ; Cornell saw one wheel faster at low speed.

### Gaps
- I found no source that analyses this exact "frozen at a lean" symptom. The free-body argument is mine; it follows from Newton's laws but was not checked against an experiment.

## 5. Systematic tuning workflow, test rig, logging, reading logs, safety

### Takeaway
Experienced builders work in this order:
1. Verify sensors, direction, polarity and deadband with the wheels in the air.
2. Find the true balance angle (mechanical median).
3. Tune the inner angle loop (PD) until the car catches itself and oscillation is fast and small.
4. Add the outer speed/position loop (encoders) to stop runaway.
5. Only then add I.

Everything is logged at loop rate. A tilt-cutoff kills the motors past about 30–45°.

### Cited findings
- **PiTeR ordered procedure**:
  1. With Ki = Kd = 0, raise Kp until the robot resists and follows a finger push. Keep raising until it overshoots vertical, then back off. Note the lower and upper bounds.
  2. Set Kp at the middle of the bounds and add Ki until it stands. If it oscillates widely, zero Ki and raise Kp a step.
  3. Add Kd to shorten settling. If it gets jittery, go back to Ki.
  4. If oscillation grows, restart.
  - Test method: repeated clean releases from the setpoint, timing how long it stands. Use a hard floor.
  - Growing wobble can mean either too little or too much energy, and this "is hard to distinguish from behaviour or telemetry."
  - Kd amplifies sensor noise, which shows up as jitter.
  — [PiTeR balance tuning](https://github.com/Guzunty/Pi/wiki/PiTeR-balance-tuning)
- **ArduPilot symptom→gain map**: oscillation that starts as P rises means P is too high; slow back-and-forth oscillation means I is too high; very fast oscillation means D is too high; too-low D also causes wobble. Tuning is judged on a plot of desired vs achieved pitch. Drift forward or backward is corrected with pitch trim in 0.1° steps after accelerometer calibration. Be ready to catch the vehicle in early tuning. — [ArduPilot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html); [ArduPilot issues](https://ardupilot.org/rover/docs/balance_bot-issues.html)
- ArduPilot warns that a "disconnected, stalled, or reverse-wired encoder will still be treated as available" and can drive output to saturation. Verify each wheel's encoder sign and rate before enabling wheel-rate or speed control. — [ArduPilot tuning](https://ardupilot.org/rover/docs/balance_bot-tuning.html)
- **Chinese STM32 cascade structure**: upright loop = PD (inner), speed loop = PI (middle), position loop outer. Turn loop output = coefficient × gyro Z rate. One motor's encoder must be sign-inverted because the motors are mounted mirrored. The signs (polarity) of upright Kp and Kd must be confirmed. — [cnblogs two-wheel balance car PID](https://www.cnblogs.com/yu99999come/p/20143444); [21ic 平衡小车制作](https://bbs.21ic.com/icview-3138748-2-1.html); [CSDN STM32 balance car](https://blog.csdn.net/wyc0701/article/details/138082334) (via search summaries)
- BLDC self-balancing note: the upright loop usually starts as PD, and a small I is added only after it is stable, because I causes windup. — [damodev CSDN](https://damodev.csdn.net/6af3a20ce5f4ca4eff8fb488.html) (via search summary)
- **Pololu Balboa** combines angle and rate into a "rising angle offset" (angleRate·140 + angle in their units) and adds distance and speed terms; "Two additional terms are enough to get it to come back to its starting point." It runs every 10 ms. Gyro integration should "drift at most a few degrees in a minute" once calibrated. Each wheel's distance difference is used to correct motor mismatch at low speed. — [Pololu blog part 4](https://www.pololu.com/blog/666/how-to-make-a-balboa-robot-balance-part-4-a-balancing-algorithm); [Pololu 0J70](https://www.pololu.com/docs/0J70/all)
- **Ziegler–Nichols use**: raise Kp with Ki = Kd = 0 until sustained oscillation, record Ku and the period Pu, then apply the table. This is used by some academic balancing-robot papers. Final gains are still usually found by trial and error; arXiv 2303.12067 reports Kp = 1150, Kd = 157.5, Ki = 0.12 "in a trial and error manner." — [UGM IJEIS paper](https://journal.ugm.ac.id/ijeis/article/download/7157/5604); [arXiv 2303.12067](https://arxiv.org/pdf/2303.12067)
- Cornell: gyro bias was calibrated by averaging 1000 samples at start-up while lying still. The best result was with very low D, effectively PI. Their chassis lifts the wheels off the ground after a fall as passive safety, and they had no automatic tilt shutoff. — [Cornell ECE4760](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2015/dc686_nn233_hz263/final_project_webpage_v2/dc686_nn233_hz263/)
- Accelerometer tilt is corrupted by horizontal acceleration in the short term, so a tilt cutoff should use the fused angle, not raw accel. — [Cornell ECE4760](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2015/dc686_nn233_hz263/final_project_webpage_v2/dc686_nn233_hz263/)
- Monitor battery voltage: SparkFun's author ruined batteries by over-discharging. Gear backlash "causes a real problem in a balancing robot," and planetary gearboxes reduce it. — [SparkFun news 2607](https://sparkfun.com/news/2607) (via search summary)
- Kd:Kp ratio heuristics (0.05–0.15, or Kp:Kd 10–20:1) appear only in low-quality, possibly machine-written guides. Do not rely on them. — [industrialmonitordirect](https://industrialmonitordirect.com/blogs/knowledgebase/self-balancing-robot-pid-tuning-fixing-oscillation-issues)

### Inferences: practical workflow for this car
1. **Wheels-up bench checks** (car on a stand, ST-Link allowed):
   - Positive lean gives the correct-direction wheel spin.
   - Encoder signs agree, with forward = positive on both.
   - Measure the start-up PWM per motor and direction (deadband).
   - Confirm the 60% cap and the PWM frequency.
   - Gyro bias calibrated at rest.
   - Log angle at rest for 60 s to see drift and noise.
2. **Mechanical median**: motors off, balance the car on the floor by fingertip and record the angle reading. Repeat after every battery or mount change. A 1.5–2° discrepancy against the coded setpoint would directly explain the "frozen lean" and part of the runaway.
3. **Angle loop only (PD)**, untethered, hard floor, on battery, logging to RAM or Bluetooth:
   - Raise Kp until it catches itself, then add Kd to damp.
   - Read the log:
     - High-frequency buzz/jitter (several Hz or more, small amplitude, noisy PWM): D too high or gyro noise.
     - Medium oscillation that grows: Kp too high relative to D.
     - Slow wandering or large slow swings: I too high, or the outer speed loop sign/gain is wrong.
     - Duty sitting at the cap during a fall: actuator saturation. Mechanics or speed are the limit, not gains.
     - Duty flat in the deadband with angle off-setpoint: setpoint error or external support.
4. **Speed loop** (encoders, PI, much slower than the angle loop):
   - Check its sign first. A wrong sign gives runaway in one direction. In the common Chinese cascade, the speed-loop output intentionally adds lean in the direction of motion (Pololu's "accelerate even faster in the same direction").
5. **Push tests**: repeatable taps of known size, for example a pendulum striker or the same finger push. Log the peak angle, recovery time and max duty. Find the recovery-angle limit and compare it with the speed estimate in section 2.
6. **Safety**:
   - Tilt cutoff on the fused angle (commonly about 40–60°) that latches the motors off until the car is set upright.
   - Pick-up detection (wheels spinning freely, encoder speed high with low load) to cut the motors.
   - Hardware power switch within reach.
   - Fuse on the battery line (about 3–5 A for two GA25 motors with about 1.3 A stall each).
   - Battery undervoltage cutoff (about 3.2–3.3 V per cell).
   - Slack overhead catch-string only.
   - These thresholds are common practice, not taken from one source.

### Gaps
- There is no authoritative quantitative map from oscillation frequency to gain for this specific plant. The ArduPilot slow/fast mapping is qualitative.
- The MiniBalance/平衡小车之家 tuning manual (standard Chinese procedure: find 机械中值, tune upright Kp until low-frequency shaking, ×0.6, then Kd until high-frequency shaking, ×0.6, then speed loop) is widely cited in Chinese blogs from memory, but **I could not access a primary copy to verify**. Treat it as unverified.
- Numbers for tilt-cutoff angle, fuse rating and undervoltage cutoff are engineering judgement, not cited.
