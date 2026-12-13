# Review of all logged balance runs (12-52): which parameter configuration is best for standstill

Method. Runs 42a-52 come from the raw `.hex` logs: 1600 records × 5 ms from the moment of arming. The ring starts at index 0 because log mode 1 stops at 1600 samples. Record 0 matches the first row of each `.txt` (run49: 0x66 = 1.02 deg). Runs 31-41 have only the `.txt` summaries, which cover the last 8 s of each run (500 ms windows plus 50 ms rows for the last 1.5 s). The scripts are in this folder:
- [run_review.py](<run_review.py>): all metrics, with an assert self-check on the FFT period estimator. Output in [out_run_review.txt](<out_run_review.txt>).
- [run_review_extra.py](<run_review_extra.py>): balance point in still windows, and spectral band shares. Output in [out_run_review_extra.txt](<out_run_review_extra.txt>).
- [run_review_cmp.py](<run_review_cmp.py>): like-for-like jitter comparison of runs 40/41 with the hex holds. Output in [out_run_review_cmp.txt](<out_run_review_cmp.txt>).

Definitions:
- **pos**: cumulative mean-wheel count since arming, + = forward. 1 count ≈ 0.1 mm (user's conversion). The measured drifts of 445-750 counts match the 4-7 cm the user saw in runs 49-51.
- **Settled**: from the last moment |pos − median(pos over the final 3 s)| > 50 counts (5 mm) to the end of the log.
- **pitch p-p / sd, duty p-p, period**: taken over the settled part. The period is the FFT peak in 1.2-20 Hz.

Controller identity used below, read from [balance.c](<../../Src/balance.c>): u = kp·(pitch − sp) + kp·kv·speed + kp·ki·travel + kff·speed + kd·rate_f. So **kff·speed enters with the same sign as kp·kv·speed**: kff is extra speed gain, not a separate mechanism (only sp_lim clamps the kv part).

## Q1. Per-run table, runs 31-52

### Takeaway
Only five free-car runs reach a true hold: r40 and r41 (last-8-s logs), r46, r49, r50 and r51. A sixth, r42a, holds only for its last 1.5 s, after a near-fall. Three runs settle reliably from arming: r49-51, all with the firmware default ki 0.0015. They settle at 3.3-4.9 s after 5.0-7.5 cm of forward drift, then hold ±3.5-4.4 mm with pitch jitter sd 0.8 deg (p-p 2.4-2.7 deg) at 0.31-0.32 s. The smallest jitter is in r40/r41 (sd 0.36-0.38 deg in 50 ms rows) and r46 (sd 0.41 deg, but with 8 Hz chatter). None of those three has a position integral.

### Cited Findings
Runs 31-41: `.txt`, last 8 s before trip or lay-down. Drift is measured inside the window only; the drift at arming was not logged. — [run31](<../Thông số đứng yên xe cân bằng/data/run31.txt>) … [run41](<../Thông số đứng yên xe cân bằng/data/run41.txt>), [out_run_review.txt](<out_run_review.txt>)

| run | params (kp,kd,sp,kv,ki,kff,lim,db) | drift in window (counts / cm) | settled pos band | pitch in hold | period | duty range | outcome |
|---|---|---|---|---|---|---|---|
| 31 | 150,12,3.2,0,0,0,3,100 | stuck at +56 for 2 s (duty 121-131, wheels 0), then −758…+344 | – | – | – | – | runaway to err 19-23 deg (fail) |
| 32 | 150,12,2.4,0,0,0,3,100 | +575 / 5.8 in 3.5 s | – | err rising to 5.2 | ~1.2 s (prior notes) | – | fail |
| 33 | 150,12,2.4,.003,0,0,5,100 | +1747 / 17.5; held 1726-1776 for 2.5 s at err 0.9, then +2331 | – | – | 0.33 | – | runaway (fail) |
| 34 | 150,12,1.9,.003,0,0,5,100 | +1162 / 11.6 | – | swing err 10.7 | 0.345 | – | fail |
| 35 | 200,12,1.9,.003,0,0,5,100 | −409…+1794 | – | err 11.9-12.9 | – | – | runaway (fail) |
| 36 | kv .006 | −714…+80 (slow ~3 s cycle at ±520-570 counts/s) | – | median win max\|err\| 2.4, amp 1.55 | 0.335 | ~1900 | no hold |
| 37 | kv .008 | −351…+314 | – | max\|err\| 2.9-4.2, amp 2.18 | 0.37 | – | oscillating |
| 38 | kv .007 | +1828 surge, then 783-997 | – | max\|err\| ~3.0, amp 2.23 | 0.375 | – | oscillating |
| 39 | kd14 kv .007 | −759…+262 | – | max\|err\| 2.5-2.9, amp 1.76 | 0.34 | – | oscillating |
| 40 | 200,14,1.9,.0053,0,0,5,100 | backward creep −286 / −2.9, then hold | −296…−326 for 5.5 s (30 counts = 3 mm) | max\|err\| 0.6-0.8; 50 ms rows sd 0.38, p-p 1.28 | 0.31 | 920 (median 500 ms window) | **good hold** |
| 41 | same, db 50 | 0…+34 for 6.5 s (the drift the user saw came before the window) | 34 counts | max\|err\| 0.6-0.8; rows sd 0.36, p-p 1.33 | ~0.30 (autocorr.) | 868 | **good hold** |

For r32-r39 the periods and amplitudes ("amp" = sine amplitude in deg) come from [run_data_reanalysis.md](<../Suy luận lại thông số đứng yên/run_data_reanalysis.md>). For r40/r41 the rows are the bounded spans before lay-down (−1400…−450 and −1400…−550 ms) — [out_run_review_cmp.txt](<out_run_review_cmp.txt>)

Runs 42a-52: `.hex`, 8 s from arming, full metrics. — [run42a.hex](<../Thông số đứng yên xe cân bằng/data/run42a.hex>) … [run52.hex](<../Thông số đứng yên xe cân bằng/data/run52.hex>), [out_run_review.txt](<out_run_review.txt>), [out_run_review_extra.txt](<out_run_review_extra.txt>)

| run | change vs previous | peak drift (counts / cm) | settle time | settled pos band (counts) | pitch p-p (p5-95, sd) deg | mean pitch in hold | period s | duty p-p (rms) | outcome |
|---|---|---|---|---|---|---|---|---|---|
| 42a | = r40 (200,14,1.9,.0053,0,0) | +1953 / 19.5 | 6.5 s | 88 (last 1.5 s only) | 2.00 (1.57, 0.52) | 1.90 | 0.372 | 1301 (342) | near-fall: 13.6 deg p-p swing at 5-6 s, 1.9 % of samples at the clamp, recovered |
| 43 | kd 18 | +1626 / 16.3 | never | – | whole log 38.9 | – | ~0.58 | 4320, clamp 21 % | **FELL** forward at 6.25 s (pitch → 62 deg) |
| 44 | kv .0022, kff .8 (kd 18, sp 1.9) | +1672 / 16.7 | never | – | whole log 9.2 | – | 0.368 | 4320 | no hold, 9 deg swing at the end |
| 45 | sp 1.3 | +1379 / 13.8, still moving | never | – | ≤2.4 | (cruise 0.63-0.69) | 0.78 | 1764 | no hold |
| 46 | sp 0.65 (kd 18, ki 0) | +284 / 2.8 | 1.6 s | 94 (slow creep +85 counts over 6.4 s ≈ 1.3 mm/s) | 1.96 (1.34, **0.41**) | 0.66 | 0.320, plus **8 Hz: 29 % of pitch power** | 1605 (349), 12.2 duty flips/s | **stands, no drift**, chatter |
| 47 | kd 14 | +962 / 9.6, still moving | never | – | ≤4.1 | (cruise ~0.5) | 0.35 | 1962 | steady creep, mean 120 counts/s |
| 48 | ki .0005 | +926 / 9.3, still moving (185 counts/s in last s) | never | – | ≤2.5 | (cruise 0.3-0.45) | 0.37 | 1562 | steady creep |
| 49 | ki .0015 (firmware default) | +497 / 5.0 | 3.3 s | 70 (±3.5 mm) | 2.73 (2.28, 0.80) | −0.10 | 0.314 | 1782 (410), 6.4/s | **settled, holds** |
| 50 | same, from flash | +753 / 7.5 | 4.5 s | 87 | 2.43 (2.08, 0.80) | −0.49 | 0.322 | 1704 (411), 5.1/s | **settled, holds** |
| 51 | sp 0.2 | +519 / 5.2 | 4.9 s | 72 | 2.42 (2.19, 0.82) | −0.58 | 0.311 | 1724 (417), 6.8/s | **settled, holds** |
| 52 | PD only 150,12,0.0 | −45…+1668 | never | – | whole log 25.1 | – | ~0.78 (FFT); swings grow | 4196 | no hold, swings to ±13 deg |

- Like-for-like jitter, 50 ms-subsampled pitch sd in the hold:
  - r40 0.38 and r41 0.36; median 500 ms window duty range 920 and 868.
  - r42a 0.53, r46 0.40.
  - r49 0.80, r50 0.80, r51 0.83; duty ranges 1162 (r42a), 1227 (r46) and 1410-1437 (r49-51).
  - Subsampling does not bias the sd: full-rate and 50 ms values agree within 0.01. — [out_run_review_cmp.txt](<out_run_review_cmp.txt>)
- Spectral make-up:
  - In r49-51, 88-96 % of the pitch power (1-25 Hz) is in 2.5-4 Hz, a clean ~3.2 Hz limit cycle.
  - In r46 the split is 47 % at 2.5-4 Hz and 29 % at 6-10 Hz. r44 (also kd 18) shows 42 % and 30 %. Every kd 14 run has 1-5 % in 6-10 Hz.
  - This confirms the user's "8 Hz chatter at kd 18". — [out_run_review_extra.txt](<out_run_review_extra.txt>)
- Release conditions vary, and they do not predict the drift. Pitch error at arming: r46 +2.3, r47 +1.8, r49 +0.4, r50 **−1.3**, r51 +0.9 deg. r50 started leaning *back* and still drifted the furthest forward of the ki .0015 runs. — [run50.hex](<../Thông số đứng yên xe cân bằng/data/run50.hex>), [out_run_review.txt](<out_run_review.txt>)
- All 11 hex runs end with net forward travel. Mean speed over the log is +46 to +260 counts/s. — [out_run_review_extra.txt](<out_run_review_extra.txt>)
- User observations confirmed by the logs:
  - r49-51 "±1.2 deg jitter": p-p 2.4-2.7.
  - "period 0.3-0.6 s": 0.31-0.32 s.
  - "stopped after 4-7 cm": 5.0-7.5 cm peak, 4.5-7.0 cm at the moment of settling.
  - r46 "no drift": 2.8 cm in the first 1.6 s, then about 1 mm/s creep. — [out_run_review.txt](<out_run_review.txt>)

### Inferences
- Duty swing in a hold scales with pitch jitter: about 900 duty per 500 ms window at sd 0.37 and about 1430 at sd 0.8. That is roughly 25-40 % of full scale reversing every 0.16 s, which is wear and noise but not saturation (no clamp in any holding run).
- r42a and r40/r41 share one configuration, yet r42a drifted 19.5 cm and nearly fell before settling. Its good hold in r40/r41 therefore says nothing about robustness at arming: those logs show only the end of a run.

### Gaps
- Runs 31-41: drift from arming and settle time are unknown (last-8-s logs).
- r53 (ki 0.001): no log; the hex file is empty, 0 bytes. Only the user's note that it drifted forward.
- 1 count ≈ 0.1 mm is the user's figure. I did not check the wheel diameter.

## Q2. Best configuration, runner-up, and the ki and setpoint questions

### Takeaway
- **Best tested configuration: the firmware default** (kp 200, kd 14, kv 0.0022, ki 0.0015, kff 0.8, sp_lim 5, deadband 100), run 3 times (r49, r50, r51). It settled every time (3/3) with 0 falls and held ±3.5-4.4 mm. Its drift is fully explained by the setpoint error divided by ki. Its cost is the largest steady jitter of any holding configuration: sd 0.8 deg, about 2× r40/r46.
- **Runner-up: the r46 set** (same, but kd 18 and ki 0). 1 run only. It has the lowest drift (2.8 cm) and jitter sd 0.41, but 8 Hz chatter, and it has no defence against a setpoint error.
- The ki trade-off is clearly visible on the drift side. The setpoint 0.2 vs 0.65 comparison is not visible, because the balance point moved more than the setpoint did.

### Cited Findings
- **Drift = (setpoint − balance point) / ki.** At standstill sp_off = −ki·travel, and travel = pos. The integrator stops when sp + sp_off equals the balance point. Settled sp_off and the drift it implies against the measured peak drift:

  | run | settled sp_off (deg) | implied drift (counts) | measured peak drift (counts) | final pos (counts) |
  |---|---|---|---|---|
  | r49 | −0.72 | 480 | 497 | 470 |
  | r50 | −1.12 | 747 | 753 | 762 |
  | r51 | −0.78 | 520 | 519 | 519 |

  Mean pitch in the hold equals sp + sp_off within 0.03 deg: r49 −0.10 vs −0.07; r50 −0.49 vs −0.47; r51 −0.58 vs −0.58. — [out_run_review.txt](<out_run_review.txt>)
- **ki trade-off, drift side.** All of these runs had a setpoint error:
  - ki 0 (r47): never stops, creeping at ~120 counts/s ≈ 1.2 cm/s. At that speed (kp·kv + kff)·v ≈ 150 duty plus deadband 100 roughly matches the ~185 duty the motors need (93 + 0.77·v), so the motor friction sets the creep speed. After 8 s: 9.6 cm.
  - ki 0.0005 (r48): 9.3 cm after 8 s, still moving at 185 counts/s.
  - ki 0.0015 (r49-51): stops 3/3 at 5.0-7.5 cm within 3.3-4.9 s.
  - ki 0.001 (r53): no log; the user says it drifted forward.
  - [run47.hex](<../Thông số đứng yên xe cân bằng/data/run47.hex>), [run48.hex](<../Thông số đứng yên xe cân bằng/data/run48.hex>), [out_run_review.txt](<out_run_review.txt>)
- **ki trade-off, jitter side: not measurable.** r47 and r48 never held still, so no settled jitter exists to compare. While cruising, their 1 s pitch p-p was 0.24-0.85 deg, smaller than any hold, because the wheels never reverse through static friction. — [out_run_review.txt](<out_run_review.txt>)
- **Setpoint 0.2 (r51) vs 0.65 (r49, r50).** The hold-mean balance point moved −0.10 → −0.49 → −0.58 deg over r49 → r51. The setpoint error was 0.75, 1.14 and 0.78 deg, and the drift followed it (497, 753, 519 counts). Lowering the setpoint by 0.45 deg was offset by the balance point moving down by 0.48 deg (r49 → r51). — [out_run_review.txt](<out_run_review.txt>)
- **Effective speed gain and damping.** The pitch rate leaks into encoder speed at 5.69 counts/deg (2050 counts/rev), so kd_eff ≈ kd − 5.69·(kp·kv + kff) (prior derivation, kff added here because it enters with the same sign):
  - r40/41/42a: kp·kv = 1.06 → kd_eff 8.0.
  - r46 (and r44): 0.44 + 0.8 = 1.24 → kd_eff 10.9.
  - r47-51: kd_eff 6.9.
  - r43: 12.0, but no kff.

  The ~3 Hz jitter falls as kd_eff rises. Its 2.5-4 Hz component is about 0.28 deg sd in r46 (0.41 × √0.47). r40/41 total sd is 0.36-0.38 and r42a 0.52. In r49-51 it is about 0.76 (0.8 × √0.9). The prior study found the same kv dependence in r33-r41 (amplitude 0.47 → 2.2 deg as kv went 0.0053 → 0.008). — [run_data_reanalysis.md](<../Suy luận lại thông số đứng yên/run_data_reanalysis.md>), [balance.c](<../../Src/balance.c>), [out_run_review_extra.txt](<out_run_review_extra.txt>)
- **Why r46 held without ki.** Its hold-mean pitch 0.66 sat within 0.01 deg of its setpoint 0.65. With ki 0 there is no restoring position term, so a 0.25 deg mismatch gives an endless ~1 cm/s creep, as in r47 one run later. The same kd 18 / kff 0.8 set at sp 1.9 (r44) and sp 1.3 (r45) drifted 16.7 and 13.8 cm. — [out_run_review.txt](<out_run_review.txt>)
- **kd 18 is not robust on its own.** kd 18 with kv 0.0053 (r43) fell after 10-16 deg swings and 21 % clamp time. That is 1 run, with the setpoint 1.9 already ~1 deg off by then (see Q4). — [run43.hex](<../Thông số đứng yên xe cân bằng/data/run43.hex>)
- **PD alone fails on a free car.** r31 and r32 ran or crept forward. r52 (kp 150, kd 12, sp 0) wandered over 17 cm with pitch p-p 25 deg and swings to ±13 deg. — [run52.hex](<../Thông số đứng yên xe cân bằng/data/run52.hex>), [run31](<../Thông số đứng yên xe cân bằng/data/run31.txt>), [run32](<../Thông số đứng yên xe cân bằng/data/run32.txt>)

### Inferences
- **Ranking, tested configurations only:**
  1. **Default ki 0.0015 set (r49-51).** It is the only configuration with n ≥ 2 that always ends in a hold. Whatever the setpoint error, it converges, and the error only scales the drift: 1 deg ↔ 6.7 cm. Weakness: the largest jitter, because kd_eff is the lowest (6.9).
  2. **r46 set (kd 18, ki 0).** Best combined drift and jitter, but only 1 run. Its good drift needed the setpoint to match the balance point, which r47 shows lasted only one run. It adds 8 Hz chatter: 12 duty flips/s vs 5-7.
  3. **r40/41 set (kd 14, kv 0.0053, kff 0, ki 0).** Best hold (sd 0.37, band ≤3.4 mm, duty range ~900). But on its only arming-to-settle log (r42a) it drifted 19.5 cm and swung 13.6 deg p-p, and with kd 18 (r43) it fell.

  Everything else (r31-39, r44, r45, r47, r48, r52) never reached a hold.
- **Single best recommendation: the firmware default, with the setpoint re-measured** as the hold-mean pitch of the last run (−0.58 deg at r51). With the setpoint right, the drift goes to ~0 by the identity above. Keeping ki covers the next shift. **Runner-up: the r46 set**, only if the setpoint is re-measured before every run.
- An **untested** candidate the data point to: default + kd 16-18, or default with kff lowered (e.g. kff 0.3, which gives kd_eff ≈ 9.6 at kd 14). Either would raise kd_eff toward the r40/r46 range and cut the 3 Hz jitter, while ki keeps the drift bounded. The 8 Hz chatter at kd 18 argues for kd 16 or for a lower kff rather than for kd 18. This is an extrapolation from the kd_eff trend, not a measurement.

### Gaps
- Every configuration except the default is n = 1 (r46, r47, r48, r51 setpoint, r43, r52) or n = 3 with a contradicting run (r40/41/42a). The kd 18 vs 14 effect in r46 vs r47 is confounded with the balance-point drift between those two runs.
- No run tested ki > 0.0015. So the upper limit (a slow position oscillation) and whether ki adds to the jitter are unknown. r49-51 show no position overshoot beyond ±20 counts after settling.
- No run combined ki 0.0015 with kd 18 or a lower kff.

## Q3. The cable era (runs 12-30): what it shows and why it is not comparable

### Takeaway
PD-only kp 150 / kd 12 / sp 3.2 "stood still" in runs 23, 25 and 28-30 because the ST-Link cable acted as an external spring and support. The wheels sat stopped with duty stuck one-sided just past the deadband. The same PD law on the free car (r31, r32, r52) never holds. The balance point, the mass distribution and the log window all differ too, so none of those runs ranks against runs 31-52.

### Cited Findings
- **The cable runs held far too well for a free car.**
  - r28: windows −7400 onward show max|err| 0.0-0.1 deg for ~5 s, wheels 0, duty −103…−112, pos +2…+4 counts.
  - r29: err 0.3 deg for ~3 s, wheels 0, duty −129…−135.
  - r30: err 0.0-0.4 deg, wheels 0, duty −110…−155.
  - In every case duty sits one-sided at about 100-155, inside the breakaway zone. — [run28](<../Thông số đứng yên xe cân bằng/data/run28.txt>), [run29](<../Thông số đứng yên xe cân bằng/data/run29.txt>), [run30](<../Thông số đứng yên xe cân bằng/data/run30.txt>)
- **Some held states are impossible for a free pendulum.**
  - r26: held at 6.7-8.1 deg with duty +506…+836 and wheels stopped for ~700 ms.
  - r25: 1.5 s at err 16-21 deg with the duty at clamp, without falling.
  - [run_log_analysis.md](<../Thông số đứng yên xe cân bằng/run_log_analysis.md>)
- **Same configuration, opposite outcomes** (r17 vs r21, r16 vs r22). In that era, run-to-run conditions mattered as much as parameters. — [run_log_analysis.md](<../Thông số đứng yên xe cân bằng/run_log_analysis.md>)
- **The balance point differed.** It was bracketed at 3.0-3.46 deg (most likely 3.2-3.3) in that era. Runs 36-41 give 1.89 ± 0.08, and r42a 1.90 (this review). The ESP32 removal and motor rewiring between the sessions changed the mass distribution. — [run_log_analysis.md](<../Thông số đứng yên xe cân bằng/run_log_analysis.md>), [run_data_reanalysis.md](<../Suy luận lại thông số đứng yên/run_data_reanalysis.md>)
- **The free-car PD runs fail.**
  - r31 (sp 3.2): stuck for 2 s at duty ~125, then runaway to err 23 deg.
  - r32 (sp 2.4): creeping forward, err rising to 5.2.
  - r52 (sp 0): swings to ±13 deg.
  - [run31](<../Thông số đứng yên xe cân bằng/data/run31.txt>), [run32](<../Thông số đứng yên xe cân bằng/data/run32.txt>), [run52.hex](<../Thông số đứng yên xe cân bằng/data/run52.hex>)

### Inferences
- The cable supplied the position and speed restoring force that PD lacks: a spring toward the laptop plus damping from friction. That is why PD alone looked best then and is useless now, and why the earlier conclusion that any speed-loop term makes standstill worse did not carry over.
- Comparison is also blocked by:
  - different hardware mass and balance point;
  - last-8-s logs, which show no arming transient and are biased toward ends of runs;
  - a cable tension that changed from run to run.

### Gaps
- No measurement of cable force. The spring interpretation rests on the held-state evidence and the user's notes ("hit laptop/cable", "reached cable limit").

## Q4. Evidence that remains unexplained

### Takeaway
- **The balance point drifted by ~2.5 deg in one session.** It was 1.9 at r31-r42a, about 0.65 by r45-r46, then fell steadily to −0.58 at r51. The jump coincides with the only logged fall (r43). The later decline has no confirmed cause; the IMU itself is stable at rest.
- **The forward-drift preference is mostly explained** from r44 on: the setpoint was always above the latest balance point. It is **not explained** for r42a and r43, where the setpoint matched the balance point.

### Cited Findings
- **Balance point timeline**, from the hold-mean pitch, or the cruise-mean pitch at roughly constant speed:

  | runs | balance point (deg) | source |
  |---|---|---|
  | r36-41 | 1.89 ± 0.08 | prior notes |
  | r42a | 1.90 (hold, sp_off −0.19) | this review |
  | r45 | 0.63-0.69 (cruise blocks 2-5 s) | this review |
  | r46 | 0.66 (hold) | this review |
  | r47 | ~0.5 (cruise) | this review |
  | r48 | 0.3-0.45 (cruise), −0.07 in the last second | this review |
  | r49 | −0.10 | this review |
  | r50 | −0.49 | this review |
  | r51 | −0.58 | this review |

  Within each hold, the 1 s block means are flat (e.g. r50: −0.30, −0.45, −0.41, −0.44, −0.48, −0.51). So the offset is not a decaying CF transient. — [out_run_review.txt](<out_run_review.txt>), [run_data_reanalysis.md](<../Suy luận lại thông số đứng yên/run_data_reanalysis.md>)
- **Hold-mean pitch is a valid balance estimator.** Over a stretch with bounded speed the mean ground force is zero, so the time-mean pitch equals the balance pitch. The prior notes used the same argument. — [run_data_reanalysis.md](<../Suy luận lại thông số đứng yên/run_data_reanalysis.md>)
- **r43 fell forward** at 6.25 s, pitch to 62 deg, i.e. onto the floor or the laptop. It is the only trip in r42a-52. r44, the next run (sp 1.9), was already cruising forward with mean pitch 0.87-1.33 deg. — [run43.hex](<../Thông số đứng yên xe cân bằng/data/run43.hex>), [out_run_review.txt](<out_run_review.txt>)
- **The IMU is stable at rest.** CF pitch over 10 min varies by 0.14 deg lying down and by 0.07 deg upright. CF minus accel pitch is −0.02 to −0.12 deg, which implies a residual gyro bias of only ~0.03 deg/s in those tests. — [imu_drift_run51.txt](<../Thông số đứng yên xe cân bằng/data/imu_drift_run51.txt>), [imu_drift_upright.txt](<../Thông số đứng yên xe cân bằng/data/imu_drift_upright.txt>)
- **Gyro calibration is a possible per-boot offset.**
  - A residual gyro bias b offsets the CF pitch by b × 1.66 s (CF_ALPHA 0.997 at 5 ms).
  - main.c records that on 2026-12-12 the bias "came out ~30 LSB off … = 0.45 deg/s" before GYRO_SETTLE_MS was added. That would have been a ~0.75 deg offset.
  - A power-on reset recalibrates the bias, and arm_run.sh aborts after one. So the balance point in the CF frame can jump at each power cycle.
  - [main.c](<../../Src/main.c>), [arm_run.sh](<../Thông số đứng yên xe cân bằng/data/arm_run.sh>)
- **Forward drift in r42a and r43** (sp 1.9 ≈ balance 1.9):
  - r42a reached +19.5 cm even though it was released leaning back (err −0.57).
  - r43 reached +16 cm, then fell forward.
  - [out_run_review.txt](<out_run_review.txt>)
- **Motor asymmetry.** The user's wheels-up test found the left motor starts at a slightly higher duty. That asymmetry would turn the car rather than bias it forward. — (user observation, in the task context)

### Inferences
- **Most likely cause of the 1.9 → 0.65 jump:** a mechanical shift of the IMU board, battery or wiring in the r43 fall. A power-cycle recalibration is the alternative. Neither can be told apart from the logs.
- **The steady 0.66 → −0.58 decline over r46-51 (~0.2 deg per run)** fits repeated small shifts, e.g. from collisions with the laptop ~10 cm away, which ended many runs. It also fits a changing cable pull (still attached for SWD). A horizontal forward pull above the axle moves the apparent balance point backward and pushes the car forward, so it would explain the decline and the forward preference together. This is a hypothesis without a direct measurement.
- **Practical consequence:** any fixed setpoint goes stale within a few runs. That argues for keeping ki > 0 and re-measuring the setpoint (hold-mean pitch) at the start of each session or power cycle.

### Gaps
- Not logged: power cycles between runs, collisions, cable routing, floor slope.
- No absolute check of the mechanical tilt, e.g. a spirit level on the chassis, to tell an IMU or mount shift from a real change in centre of mass.
- Why r42a nearly fell and r43 fell at the same setpoint, where r40/41 held: n = 1 each, possibly release or cable conditions.
- The source of the 8 Hz chatter at kd 18: gyro noise through the 25 Hz D filter, or a structural or gearbox resonance. Not resolved from logs at 5 ms resolution.
