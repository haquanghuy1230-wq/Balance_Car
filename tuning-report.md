# Báo cáo hiệu chỉnh: vòng điều khiển, phân tích log và bước thử tiếp theo

Ngày lập: 2026-12-19. Phạm vi ban đầu: firmware commit `4a3d131`, log lượt 42a–65 (mục 1–6, không sửa code).

**Cập nhật cùng ngày:** firmware `3f0df7d` (bỏ printf khi đang cân bằng, điều kiện arm theo accelerometer, chặn u không hữu hạn, deadband mềm `db_ramp`) và lượt 66–73. Kết quả ở **mục 7**; các chỗ khác đã sửa cho khớp.

**Cách tái tạo số liệu:** chạy `python research_notes/tuning-report/analyse_runs.py`. Script sinh ra `runs_table.csv` (bảng đầy đủ), `out_analyse.txt` và hai đồ thị. Script tự kiểm tra rằng sp_off nó tính lại khớp với giá trị đã ghi trong log.

## Tóm tắt

- **Cập nhật (mục 7):** xe chỉ hết rung khi duty giữ một dấu, tức bánh răng bị ép về một phía. Đã thấy ở 4/8 lượt mới (r73 đứng yên suốt từ 2 s, sd 0.09°). Firmware nay mặc định `db_ramp 100` (ít cú giật hơn). Người dùng chấp nhận mức rung hiện tại; cách triệt để còn lại là xử lý khe hở hộp số.
- **Bộ thông số tốt nhất là bộ đang có trong firmware:** kp 200, kd 16, setpoint −0.58, kv 0.0020, ki 0.0015, kff 0.8, deadband 100 (từ `3f0df7d` thêm db_ramp 100).
  - Với bộ này xe đứng yên trong khoảng ±5 mm và không lượt nào ngã.
  - Còn rung khoảng ±0.6° ở tần số khoảng 3 Hz (pitch sd 0.35–0.49°).
  - PWM không bao giờ bão hòa: duty lớn nhất 700–870 trên trần 2160.
- **Lượt tốt nhất là r56, lượt tệ nhất là r43.** r43 ngã sau 6.25 s: vòng tốc độ bị kẹp ở sp_lim, PWM bão hòa 21% thời gian.
- **Lần thử đổi một thông số gần nhất (r57, r60–r65) không có thay đổi nào vượt được độ dao động giữa các lượt** (sd 0.06°, khoảng 13%). Mỗi cấu hình mới chỉ có 1–2 lượt.
  - Vì vậy bước tiếp theo nên là **đo lặp có đối chứng**, chứ không phải dò thêm thông số mới.
  - Cách làm, kèm thứ tự thử, ở mục 6.
- **Log hiện thiếu nhiều trường quan trọng:** dt hoặc timestamp, rate_f, các thành phần P/I/D, điện áp pin, gyro bias. Chi tiết ở mục 5.

---

## 1. Cấu trúc vòng điều khiển (đọc từ code)

**Thời gian và lập lịch** ([main.c](Src/main.c), [balance.h](Inc/balance.h))

- **Tần số vòng lặp:** 200 Hz, `LOOP_PERIOD_MS 5`. Lập lịch theo `HAL_GetTick()` với `t_loop += 5`. Nếu một bước bị trễ, vòng sẽ chạy bù ngay chứ không bỏ bước.
- **dt là hằng số** trong cả bộ lọc góc (`dt = 0.005`) và bộ điều khiển (`BAL_DT_S 0.005`). Không có đo dt thật.
- **Thời gian thực thi:** biến `loop_cycles_max` lưu thời gian chạy dài nhất của một bước (đơn vị chu kỳ CPU), nhưng không được ghi vào log. Đo sau đó: một bước 0.48 ms; một dòng `printf` UART blocking 2.34 ms (`print_cycles_max`). Trước `bd43e6e`, printf chạy mỗi 20 ms cả khi đang cân bằng nên cứ 4 bước có 1 bước trễ tới ~2.3 ms trong khi dt vẫn coi là 5 ms; nay chỉ in khi `bal_arm = 0`.
- **Watchdog:** IWDG khoảng 100 ms, chỉ được nạp lại trong vòng điều khiển.
- **Tốc độ MPU:** MPU6050 đặt 200 Hz (SMPLRT_DIV 4), DLPF 42 Hz (khoảng 4.8 ms trễ). Đọc I2C kiểu blocking ngay trong vòng.

**Ước lượng góc**

- **Bộ lọc bù:** `pitch = 0.997·(pitch + rate·dt) + 0.003·atan2(ax, az)`, tức τ ≈ 1.66 s. Lúc khởi động, pitch được gán bằng góc của accelerometer.
- **Gyro:** ±500 °/s. Bias được hiệu chuẩn một lần lúc boot: chờ 1 s rồi lấy trung bình 400 mẫu (2 s). Code không kiểm tra xe có thật sự đứng yên trong lúc hiệu chuẩn hay không (xem cảnh báo ở mục 5).

**Bộ điều khiển** ([balance.c](Src/balance.c)): một khâu tính duty duy nhất, gồm vòng góc và vòng tốc độ ghép tầng qua setpoint.

```
rate_f   += rate_alpha·(rate − rate_f)                    // IIR cho khâu D, 0.44 ≈ 25 Hz
speed    += speed_alpha·(v − speed)                       // v = trung bình 2 bánh, counts/s; 0.2 ≈ τ 20 ms
travel   += speed·dt,  kẹp ±sp_lim/|ki|                   // anti-windup của khâu I
sp_off    = clamp(−(kv·speed + ki·travel), ±sp_lim)       // vòng tốc độ/vị trí: PI, xuất ra dạng lệch setpoint
err       = pitch − (setpoint + sp_off)
u         = kp·err + kd·rate_f + kff·speed                // PD góc + feedforward back-EMF
u        ±= deadband (khi |u| ≥ 1)                        // bù ma sát dạng bậc
                                                           // từ 9f82d91: |u| < db_ramp chỉ cộng deadband·|u|/db_ramp
                                                           // từ 9208cab: u không hữu hạn → TRIPPED
duty      = clamp(u, ±duty_limit)
```

- **Vòng cân bằng:** PD trên góc. Khâu D lấy tốc độ góc từ gyro (đã lọc), không phải đạo hàm của sai số.
- **Vòng tốc độ:** P (kv) cộng I trên quãng đường (ki · travel). Khâu I này thực chất là vòng giữ vị trí.
- **Vòng hướng (yaw): không có.** Hai bánh nhận cùng một duty. Code không đo hay điều khiển góc quay.
- **Anti-windup:** có hai lớp. `travel` bị kẹp sao cho riêng phần ki không vượt sp_lim, và `sp_off` bị kẹp ở ±sp_lim. Khi arm, speed, travel và sp_off đều reset về 0. Khâu D và khâu P không có tích phân nên không cần anti-windup.
- **Giới hạn PWM:**
  - TIM ARR 3599, tức toàn thang 3600, ở 20 kHz slow decay.
  - `duty_limit = MOTOR_DUTY_MAX = 2160`, tức 60%. `motor_set` kẹp thêm một lần nữa.
- **Bảo vệ:**
  - Chỉ arm được khi |pitch − setpoint| < 8°. Từ `bdf9b5d` còn cần |pitch − acc_pitch| < 3° (chặn arm khi gyro bias sai).
  - TRIPPED khi |pitch − setpoint| > 25°.
  - Ngắt khi kẹt: |duty| ≥ 1080 nhưng mỗi 5 ms bánh quay ≤ 1 count, kéo dài 100 bước (0.5 s).
  - Mất cảm biến cũng chuyển sang TRIPPED.

**Thông số hiện tại** (`bal_p` trong RAM, mặc định firmware)

| kp | kd | setpoint | kv | ki | sp_lim | kff | deadband | db_ramp | rate_alpha | speed_alpha | duty_limit | arm / trip |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 200 | 16 | −0.58° | 0.0020 | 0.0015 | 5° | 0.8 | 100 | 100 (từ `3f0df7d`; lượt ≤ 68 là 0) | 0.44 | 0.2 | 2160 | 8° / 25° |

`bal_p` nay có 17 word (db_ramp ở +0x40), các biến sau nó dời 4 byte; script `arm_run.sh` đã đọc 68 byte.

Đại lượng suy ra: tổng hệ số phản hồi tốc độ Kv_tot = kp·kv + kff = **1.2 duty mỗi count/s**. Theo phép đo motor khi nhấc bánh, back-EMF tương đương khoảng 0.77 duty mỗi count/s.

## 2. Kết quả từng lượt chạy

### Nguồn dữ liệu và giới hạn

- **Lượt 42a–65** có file `.hex`: 1600 mẫu mỗi 5 ms, tức 8 s **tính từ lúc arm**. Mỗi mẫu gồm pitch, duty, số đếm encoder trái/phải, trạng thái và sp_off. Đây là các lượt được phân tích đầy đủ.
- **Lượt 31–41** chỉ có bản tóm tắt theo cửa sổ 500 ms (`.txt`), không có từng mẫu, nên chỉ phân tích định tính.
- **Lượt 12–30** chạy lúc dây ST-Link còn đỡ xe như một lò xo. Lượt 2–11 chạy trên phần cứng cũ. Các lượt này **không** đưa vào xếp hạng.
- **Thông số của từng lượt không có trong log.** Mình lấy theo ghi chép lúc chạy (giá trị đã ghi vào RAM qua SWD, và từ lượt 54 còn có kiểm tra `bal_p` trước khi arm). Từ lượt 54 trở đi thông số chắc chắn đúng; với lượt 42a–52 thì đây là **giả định**.

### Định nghĩa các cột

| Cột | Định nghĩa |
|---|---|
| Đứng được | Thời gian ở trạng thái ARMED trong log. Log chỉ dài 8 s, nên "8.00" nghĩa là **≥ 8 s**: xe vẫn đứng khi log hết, và người dùng tự đặt xe nằm sau đó. Thời gian đứng thật không được ghi lại. |
| e0 | Sai số góc lúc arm (pitch − setpoint). |
| sd, biên độ | Tính trên đoạn từ 2 s tới hết log. Biên độ = (p95 − p5)/2 của pitch. |
| f | Tần số trội của pitch, lấy đỉnh FFT trong dải 0.2–20 Hz. |
| Overshoot | Độ lệch lớn nhất của pitch so với giá trị trung bình lúc ổn định, trong 2 s đầu. |
| t_ổđ góc | Thời điểm từ đó độ lệch chuẩn trượt 0.5 s của pitch luôn < 1°. "—" nghĩa là không bao giờ ổn định. |
| t_ổđ vị trí | Thời điểm từ đó vị trí luôn nằm trong ±5 mm của vị trí cuối. "8.00" nghĩa là còn trôi tới hết log. |
| Trôi | Độ lệch vị trí lớn nhất / vị trí cuối, tính bằng mm (1 count ≈ 0.1 mm). |
| Bão hòa | Tỉ lệ thời gian \|duty\| = 2160. |
| Đổi chiều | Số lần duty đổi dấu mỗi giây, trên đoạn ổn định. |
| Kẹp sp_off | Tỉ lệ thời gian vòng tốc độ bị kẹp ở sp_lim. |

**dt jitter: không đo được từ log**, vì log không có timestamp. Bằng chứng gián tiếp: lần kiểm tra MPU (`imu_check.sh`, 2026-12-12) đo được 199.9 lần đọc/s và 0 khung bị đứng. Lúc lập báo cáo chưa đọc được `loop_cycles_max`; đọc sau đó: 0.48 ms mỗi bước, printf 2.34 ms (xem mục 1).

### Bảng các lượt 42a–65 (đã xếp hạng)

Mặc định để so sánh: kp 200, kd 16, sp −0.58, kv 0.0020, ki 0.0015, kff 0.8, db 100, rate_alpha 0.44, speed_alpha 0.2. Cột "Khác mặc định" chỉ ghi những thông số đã thay đổi.

| Hạng | Lượt | Khác mặc định | Đứng được (s), kết thúc | e0 (°) | sd (°) | Biên độ (°) | f (Hz) | Overshoot (°) | t_ổđ góc (s) | t_ổđ vị trí (s) | Trôi max / cuối (mm) | Bão hòa | Duty max | Đổi chiều /s | Kẹp sp_off | Ghi chú |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 56 | — | ≥8 | −1.15 | **0.35** | 0.65 | 3.2 | 1.08 | 0 | 0 | 5 / +3 | 0 | 812 | 5.2 | 0 | có 3 đoạn đứng im |
| 2 | 64 | db 80 | ≥8 | −1.20 | 0.39 | 0.58 | 2.8 | 1.23 | 0 | 0.63 | 4 / +2 | 0 | 684 | 5.5 | 0 | |
| 3 | 58 | — | ≥8 | +0.83 | 0.43 | 0.60 | 3.2 | 0.93 | 0 | 0 | 4 / +3 | 0 | 695 | 8.0 | 0 | |
| 4 | 61b | kff 0.75 | ≥8 | −0.76 | 0.44 | 0.70 | 3.0 | 1.03 | 0 | 0 | 4 / +1 | 0 | 703 | 11.0 | 0 | đổi chiều nhiều |
| 5 | 65 | db 80 | ≥8 | +2.18 | 0.46 | 0.67 | 2.8 | 2.17 | 0.28 | 0.24 | 5 / −3 | 0 | 816 | 5.3 | 0 | arm ở +1.6° |
| 6 | 62 | rate_alpha 1.0 | ≥8 | +0.44 | 0.42 | 0.63 | 3.0 | 0.99 | 0 | 2.61 | 10 / −9 | 0 | 818 | 10.8 | 0 | đổi chiều nhiều |
| 7 | 63 | speed_alpha 0.15 | ≥8 | −1.54 | 0.49 | 0.73 | 2.5 | 1.49 | 0 | 0.47 | 7 / +2 | 0 | 819 | 4.8 | 0 | arm ở −2.1° |
| 8 | 59 | — | ≥8 | +0.80 | 0.49 | 0.72 | 2.8 | 1.13 | 0 | 1.38 | 8 / −5 | 0 | 866 | 6.3 | 0 | |
| 9 | 60 | kd 17 | ≥8 | +0.08 | 0.52 | 0.74 | 3.2 | 1.13 | 0 | 3.70 | 10 / +7 | 0 | 942 | 8.0 | 0 | |
| 10 | 57 | kv 0.0018 | ≥8 | +5.35 | 0.56 | 0.73 | 3.0 | 5.39 | 0.57 | 0.19 | 10 / 0 | 0 | 1500 | 6.7 | 0 | arm ở +4.8° |
| 11 | 55 | kv 0.0022 | ≥8 | −0.49 | 0.66 | 0.85 | 3.0 | 1.06 | 6.42 | 6.38 | 12 / −5 | 0 | 1615 | 4.7 | 0 | bị đẩy ở 5.7 s |
| 12 | 46 | kd 18, sp 0.65, kv .0022, ki 0 | ≥8 | +2.31 | 0.42 | 0.68 | 3.2 | 2.30 | 0.28 | 1.60 | 38 / +37 | 0 | 903 | 13.0 | 0 | rè 8 Hz |
| 13 | 54 | kd 14, kv .0022 | ≥8 | +0.45 | 0.80 | 1.11 | 2.8 | 1.17 | 0 | 0 | 7 / +1 | 0 | 877 | 6.0 | 0 | |
| 14 | 48 | kd 14, sp 0.65, kv .0022, ki .0005 | ≥8 | +0.39 | 0.24 | 0.41 | 0.33 | 1.70 | 0 | 8.00 | 93 / +93 | 0 | 870 | 0.0 | 0 | bò đều, ít rung |
| 15 | 49 | kd 14, sp 0.65, kv .0022 | ≥8 | +0.37 | 0.75 | 1.13 | 3.2 | 1.72 | 0 | 3.29 | 52 / +47 | 0 | 942 | 5.8 | 0 | |
| 16 | 51 | kd 14, sp 0.2, kv .0022 | ≥8 | +0.89 | 0.79 | 1.11 | 3.2 | 1.75 | 0 | 4.88 | 54 / +52 | 0 | 910 | 6.5 | 0 | |
| 17 | 50 | kd 14, sp 0.65, kv .0022 | ≥8 | −1.26 | 0.76 | 1.09 | 3.0 | 1.76 | 0 | 4.46 | 79 / +76 | 0 | 873 | 5.2 | 0 | |
| 18 | 47 | kd 14, sp 0.65, kv .0022, ki 0 | ≥8 | +1.80 | 0.74 | 1.33 | 2.8 | 2.01 | — | 8.00 | 96 / +96 | 0 | 1039 | 3.7 | 0 | |
| 19 | 45 | kd 18, sp 1.3, kv .0022, ki 0 | ≥8 | −0.80 | 0.40 | 0.57 | 0.33 | 0.69 | 0 | 8.00 | 138 / +138 | 0 | 1081 | 2.2 | 0 | bò về trước |
| 20 | 44 | kd 18, sp 1.9, kv .0022, ki 0 | ≥8 | −1.78 | 1.21 | 1.70 | 2.8 | 1.59 | — | 8.00 | 167 / +152 | 2.4% | 2160 | 5.5 | 1% | đâm laptop |
| 21 | 42a | kd 14, sp 1.9, kv .0053, ki 0, kff 0 | ≥8 | −0.57 | 1.84 | 1.82 | 0.67 | 1.17 | 6.31 | 6.51 | 195 / +170 | 1.9% | 2160 | 3.3 | 19% | lắc chậm 1.5 s rồi tắt dần |
| 22 | 52 | kp 150, kd 12, sp 0, kv 0, ki 0, kff 0 (PD thuần) | ≥8 | −1.63 | 5.26 | 9.09 | 0.50 | 3.48 | — (lắc lớn dần) | 8.00 | 167 / +132 | 1.8% | 2160 | 1.5 | 0 | dao động lớn dần ±13° |
| 23 | 43 | kd 18, sp 1.9, kv .0053, ki 0, kff 0 | **6.25, ngã** | −0.34 | 4.51 | 7.33 | 0.24 | 0.98 | — | — | 163 / +163 | **20.9%** | 2160 | 11.3 | **47%** | ngã về trước |

**Cách xếp hạng (giả định):**
- Lượt ngã xếp cuối.
- Các lượt còn lại xếp theo điểm = pitch sd (°) + trôi max (mm)/100 + 2 × tỉ lệ bão hòa.
- Trọng số này là lựa chọn của mình: 1° rung tính ngang 10 cm trôi. Đổi trọng số thì thứ tự trong nhóm 1–11 có thể đổi, nhưng nhóm 1–11 vẫn đứng trên các lượt 42a–52.

### Lượt 31–41 (chỉ có tóm tắt 500 ms, đều với kp 150–200, kd 12–14, kff 0, ki 0)

| Lượt | Thông số chính | Hành vi |
|---|---|---|
| 31–35 | kv 0–0.003, sp 1.9–3.2 | Chạy mất về trước, trôi 0.4–2.3 m. Kv_tot ≤ 0.6, nhỏ hơn back-EMF 0.77. |
| 36–39 | kv 0.006–0.008 | Dao động khoảng 0.4 s, chỉ đứng yên tối đa khoảng 1 s. |
| 40 | kv 0.0053, db 100 | Đứng yên 5.5 s trong cửa sổ 7.5 s, max\|err\| 0.7°, vị trí dao động 4 mm. |
| 41 | kv 0.0053, db 50 | Không có đoạn đứng yên. |

## 3. Đồ thị lượt tốt nhất và tệ nhất

Mỗi đồ thị gồm 4 hàng:
1. Góc nghiêng, setpoint và setpoint hiệu dụng (setpoint + sp_off).
2. Khâu P (kp·(pitch − setpoint)) và khâu D (kd·rate_f).
3. Các thành phần của vòng tốc độ: kp·kv·speed, khâu I (kp·ki·travel) và kff·speed. Vùng tô đỏ là lúc sp_off bị kẹp.
4. PWM duty và trần ±2160.

**Lưu ý về cách vẽ:**
- **rate_f không có trong log**, nên khâu D được suy ngược từ duty đã ghi: D = u − kp·err − kff·speed, sau khi bỏ phần deadband. Ở những mẫu duty = 0 hoặc đang bão hòa thì không suy ngược được, nên đồ thị để trống.
- Hàng 3 vẽ giá trị **trước khi kẹp**. Khi sp_off bị kẹp (vùng đỏ), phần thực sự đi vào duty bị giới hạn ở kp·sp_lim = 1000.

**Lượt tốt nhất, r56 (bộ mặc định):** [plot_run56.png](research_notes/tuning-report/plot_run56.png)

![run 56](research_notes/tuning-report/plot_run56.png)

- Pitch dao động khoảng 3 Hz quanh −0.6°. Có 3 đoạn khoảng 0.5 s đứng gần như im (2.3–2.9 s, 4.4–5.0 s, 6.6–7.1 s). Trong các đoạn này duty giữ một dấu ở khoảng ±150.
- Khâu D (đến ±500) và kff·speed (đến ±430) là hai thành phần lớn nhất. Khâu P chỉ khoảng ±200.
- Khâu I gần như bằng 0 (±15 duty), nghĩa là xe không phải "giữ vị trí" nhiều.
- PWM không vượt ±820.

**Lượt tệ nhất, r43 (kd 18, kv 0.0053, ki 0, kff 0):** [plot_run43.png](research_notes/tuning-report/plot_run43.png)

![run 43](research_notes/tuning-report/plot_run43.png)

Diễn biến:
1. Từ khoảng 1.7 s, xe trôi về trước. Vòng tốc độ đẩy kp·kv·speed lên tới 2200, nhưng sp_off bị kẹp ở −5° nên phần thực sự vào duty chỉ tối đa 1000.
2. Duty bị kẹp ở 2160 và xe lắc ±5° quanh vị trí đó.
3. Lúc 3.7–4.5 s duty bão hòa −2160 trong khoảng 0.8 s, pitch xuống −13°.
4. Sau đó xe lắc nhanh dần, đến 6.25 s thì ngã (TRIPPED).

Đây là kiểu hỏng "vòng tốc độ bị kẹp nên mất phanh". Nó là lý do bộ hiện tại để phần lớn phản hồi tốc độ ở **kff, vốn không bị kẹp**.

## 4. So sánh và xếp hạng

Xếp hạng đầy đủ nằm trong bảng ở mục 2. Các nhóm cấu hình:

| Nhóm | Lượt | pitch sd | Trôi | Kết luận |
|---|---|---|---|---|
| kd 16, kv 0.0020, kff 0.8, setpoint −0.58 (mặc định) | 56, 58, 59 | 0.35 / 0.43 / 0.49 (TB 0.42, dao động ±0.07) | ≤ 8 mm | **Tốt nhất.** Ba lượt đều không trôi. |
| Mặc định + thay đổi một thông số | 57, 60, 61b, 62, 63, 64, 65 | 0.39–0.56 | ≤ 10 mm | Không lượt nào khác mặc định quá ±1.5 lần độ dao động. **Chưa phân biệt được tốt hơn hay tệ hơn.** |
| kd 14 hoặc kv 0.0022 | 54, 55 | 0.80 / 0.66 | ≤ 12 mm | Rung lớn hơn rõ rệt, nằm ngoài độ dao động. |
| Setpoint lệch điểm cân bằng (0.2–1.9) | 44–51 | 0.24–1.21 | 4–17 cm | Trôi bằng (setpoint − cân bằng)/ki trước khi dừng. Không có ki thì trôi mãi. |
| Vòng tốc độ chỉ có kv, không kff | 42a, 43 | 1.84 / 4.51 | 16–20 cm | sp_off bị kẹp nên mất phanh. r43 ngã. |
| PD thuần | 52 | 5.26 | 13 cm | Dao động lớn dần, không ổn định khi không có cáp đỡ. |

**Độ tin cậy:**
- Cùng một bộ mặc định mà 3 lượt cho sd 0.35–0.49°.
- Để phát hiện thay đổi 20% cần khoảng 7 lượt mỗi cấu hình; thay đổi 10% cần khoảng 27 lượt (ước lượng thống kê trong [Khe hở hộp số và độ rung.md](reports/Khe%20hở%20hộp%20số%20và%20độ%20rung.md)).
- Vì vậy thứ hạng giữa các lượt 1–10 **không có ý nghĩa thống kê**. Chỉ các khác biệt lớn (kd 14 so với 16, có hay không kff, setpoint đúng hay sai) là chắc chắn.

## 5. Log còn thiếu gì

Thứ tự theo mức độ cần thiết khi chỉnh thông số:

| # | Trường thiếu | Vì sao cần | Ghi chú |
|---|---|---|---|
| 1 | **Timestamp hoặc dt thật** của từng mẫu (µs từ DWT), và thời gian thực thi mỗi bước | Hiện không đo được dt jitter (nguồn trễ đã biết là printf 2.34 ms, đã bỏ khi đang cân bằng từ `bd43e6e`). Bộ lọc góc và khâu tốc độ đều giả định dt = 5 ms cố định. Lập lịch chạy bù sau một bước trễ thì hai bước liền nhau có thể cách nhau gần 0 ms. | `loop_cycles_max` đã có nhưng chỉ là giá trị lớn nhất từ lúc boot, không có theo từng mẫu. |
| 2 | **rate_f** (tốc độ góc dùng cho khâu D) | Hiện phải suy ngược từ duty. Mất dữ liệu khi duty = 0 hoặc bão hòa, và sai nếu thông số ghi chép lệch với RAM. | |
| 3 | **Các thành phần P, D, phần tốc độ (kv), I (ki·travel), FF, deadband** | Để vẽ đóng góp thật của từng khâu thay vì tính lại bằng replay. Đặc biệt cần khi sp_off bị kẹp, vì lúc đó không tách được phần kv và phần ki. | Có thể chỉ ghi travel và speed; phần còn lại tính lại được. |
| 4 | **Một bản sao `bal_p`** (hoặc một mã băm) ở đầu log | Thông số hiện không nằm trong log. Lượt 42a–52 đang dựa vào ghi chép tay. | Ghi một lần mỗi lượt là đủ. |
| 5 | **Điện áp pin** (ADC qua cầu chia) | Back-EMF và hệ số motor tỉ lệ nghịch với điện áp. Pin từ 12.6 xuống 11.1 V làm mọi hệ số motor giảm khoảng 12%, cỡ bằng các hiệu ứng đang thử. | Cần thêm phần cứng: cầu chia điện áp vào một chân ADC. |
| 6 | **Gyro bias và độ ổn định lúc hiệu chuẩn** (độ lệch chuẩn của 400 mẫu), cùng `reset_flags` | Đã thấy trường hợp board khởi động lại do mất nguồn trong lúc xe đang được cầm: pitch của bộ lọc bù lệch tới **−30° trong khi accelerometer đo −6°** (phép thử nghiêng ngày 2026-12-13). Đó là dấu hiệu bias sai khoảng 14 °/s. | Từ `bdf9b5d` firmware không arm khi |pitch − acc_pitch| ≥ 3°; độ lệch chuẩn lúc hiệu chuẩn vẫn chưa được kiểm tra. |
| 7 | **Accelerometer pitch và gyro rate thô** | Để kiểm tra độ trễ của bộ lọc bù và phần gia tốc bánh lọt vào góc. | |
| 8 | **Thời gian log dài hơn, hoặc tóm tắt sau 8 s** | "Đứng được bao lâu" hiện chỉ biết là ≥ 8 s. Người dùng có thấy rung mạnh hơn sau giây thứ 8 (lượt 62) nhưng log không có. | Chế độ ghi 8 s cuối (`log_start 3`) đã có. Có thể ghi thưa hơn (10 ms) để được 16 s. |
| 9 | **Tốc độ từng bánh và một chỉ số yaw** (dl − dr đã có) | Không có vòng hướng. Nếu sau này thêm vòng hướng thì cần gyro z. | |
| 10 | **Mức PWM thực tế của từng motor** (sau dấu và sau kẹp) | Hiện chỉ ghi duty chung. Nếu sau này hai motor có duty khác nhau thì cần tách. | Hiện chưa cần. |

## 6. Bộ thông số tiếp theo và thứ tự thử

**Nhận định từ dữ liệu:**

1. **Bộ hiện tại nằm ở điểm tốt nhất mà dữ liệu phân biệt được.**
   - Hướng kd đã rõ: kd 14 cho sd 0.80°, kd 16 cho 0.42° (TB 3 lượt), kd 17 cho 0.52° (1 lượt), kd 18 rè 8 Hz (r44, r46).
   - Hướng Kv_tot: kv 0.0022 tệ hơn rõ (r54, r55). kv 0.0018 và kff 0.75 không tốt hơn.
2. **Các thay đổi đơn lẻ gần đây đều nằm trong vùng nhiễu.** Mỗi lượt mới phải được so với 3 lượt nền, nên chỉ nhìn thấy được thay đổi ≥ 30%.
3. **Rung khoảng 3 Hz không do bão hòa** (duty ≤ 24% toàn thang) **và không do setpoint** (sp_off trung bình ≈ 0).
   - Các phân tích trước đều chỉ về khe hở hộp số cộng ma sát ([Khe hở hộp số và độ rung.md](reports/Khe%20hở%20hộp%20số%20và%20độ%20rung.md)).
   - Chỉnh thông số được kỳ vọng chỉ cải thiện thêm khoảng ±10% (**giả định** dựa trên mô hình, mà mô hình đã đoán sai 6/6 lần).

**Vì vậy đề xuất không phải là "thêm một bộ số mới", mà là đo lặp có đối chứng cho số ít ứng viên.** Mỗi bước chỉ đổi một thông số, và chạy **xen kẽ** với bộ nền (A–B–A–B…) để triệt tiêu ảnh hưởng của pin và vị trí sàn.

**Quy tắc chung cho mỗi lượt:**
- Arm khi |e0| < 1°. Các lượt 57, 63, 65 arm lệch 1.6–4.8° nên khó so sánh.
- Không chạm vào xe trong 8 s đầu.
- Kiểm tra `reset_flags` và `bal_p` trước khi arm, như quy trình hiện tại.
- Đánh giá bằng trung bình pitch sd, kèm số lần đổi chiều mỗi giây và độ trôi.

| Bước | Thay đổi duy nhất | Số lượt | Vì sao (dữ liệu) | Kỳ vọng | Dừng / quay lại khi |
|---|---|---|---|---|---|
| 0 | Không đổi gì: thêm **3 lượt nền** (mặc định) | 3 | Nền hiện chỉ có 3 lượt (sd 0.35 / 0.43 / 0.49). Cần khoảng 6 lượt để biết độ dao động thật. | sd TB khoảng 0.42 ± 0.06 | — |
| 1 | **deadband 80** | +3, xen kẽ với nền | Ứng viên duy nhất có kết quả nghiêng về phía tốt: 0.39 / 0.46 (TB 0.43), duty max thấp hơn (684–816 so với 695–866), ít đổi chiều hơn (5.4/s so với 6.5/s). Không có rủi ro trôi. | sd giảm 0–10%, đổi chiều −15% | sd TB 5 lượt ≥ nền: giữ 100 |
| 2 | **kd 17** | +3, xen kẽ | Mới có 1 lượt (0.52). Xu hướng 14 → 16 rất mạnh (−48%), nên cần biết 16 có thật là đỉnh hay chỉ do nhiễu. | 0.40–0.50 | 6–10 Hz pitch sd > 0.20° hoặc nghe rè: chốt kd 16 |
| 3 | **kp 180, kv 0.00222** (giữ nguyên kp·kv = 0.40 và Kv_tot = 1.2) | +3, xen kẽ | kp chưa từng thay đổi kể từ khi có kff. Mô hình nghiêng về kp thấp hơn một chút (**giả định**, mô hình kém tin cậy). Giữ kp·kv cố định để không lẫn với hiệu ứng Kv_tot: kv 0.0018 đã tệ hơn. | sd ±10% | Trôi > 2 cm hoặc lắc chậm 0.5–1 s: quay lại kp 200 |
| 4 | Chỉ khi bước 1–3 đều không thắng: **dừng chỉnh thông số** (đã đạt: xem mục 7) | — | Lúc đó rung coi như bị giới hạn bởi cơ khí (khe hở, ma sát). | — | Chuyển sang đo khe hở (phép thử E1 trong [Khe hở hộp số và độ rung.md](reports/Khe%20hở%20hộp%20số%20và%20độ%20rung.md)), hoặc thay motor có khe hở nhỏ hơn. |

**Không nên thử nữa** (dữ liệu đã trả lời):
- kd ≤ 14 (r54: 0.80°).
- kv ≥ 0.0022 (r54, r55).
- ki = 0 (trôi mãi, r45–r47).
- Vòng tốc độ chỉ có kv mà không có kff (r42a, r43).
- PD thuần (r52).
- deadband ≥ 120 (r27: dạng rơ-le; mô hình cũng cho kết quả tệ hơn).

**Bước 3 đổi hai con số** (kp và kv) để giữ nguyên một đại lượng vật lý là kp·kv. Đây là lựa chọn của mình. Nếu muốn đúng nghĩa đen "một thông số", thì đổi riêng kp sẽ làm Kv_tot giảm theo, và kết quả bị lẫn với hiệu ứng đã thấy ở kv 0.0018.

---

**Chưa kiểm và các giả định:**
- Không đo được dt jitter, vì log không có timestamp và ST-Link đang ngắt.
- Thông số của lượt 42a–52 lấy từ ghi chép, không có trong log.
- "Đứng được ≥ 8 s" là giới hạn của log, không phải thời gian đứng thật.
- Khâu D trên đồ thị được suy ngược từ duty.
- Trọng số xếp hạng là lựa chọn của mình.
- Các con số "kỳ vọng" ở mục 6 chỉ là định hướng.

---

## 7. Cập nhật: firmware mới và lượt 66–73 (2026-12-19)

### Thay đổi firmware (đã push)

| Commit | Thay đổi | Vì sao |
|---|---|---|
| `bd43e6e` | Chỉ `printf` khi `bal_arm = 0` | printf blocking 2.34 ms làm lệch nhịp 5 ms của vòng điều khiển |
| `bdf9b5d` | Arm chỉ khi \|pitch − acc_pitch\| < 3° | Gyro bias sai (xe bị cầm lúc hiệu chuẩn) làm pitch lệch tới 24° |
| `9208cab` | u không hữu hạn → TRIPPED, có test | Ép NaN sang int là hành vi không xác định |
| `9f82d91` | Thêm `db_ramp` (deadband mềm, chỉnh được trong RAM) | Thử bỏ bước nhảy ±deadband khi duty đổi dấu |
| `3f0df7d` | Mặc định `db_ramp = 100` | Kết quả lượt 69–73 |

### Bảng lượt 66–73

Cùng bộ mặc định (kp 200, kd 16, sp −0.58, kv 0.0020, ki 0.0015, kff 0.8, db 100), chỉ khác ở cột thứ hai. Các cột tính trên đoạn từ 2 s. "Cú giật" = số lần duty đổi ≥ 150 trong một bước 5 ms, mỗi giây.

| Lượt | Khác mặc định | e0 (°) | sd (°) | Biên độ (°) | f (Hz) | Trôi max / cuối (mm) | Duty max | Đổi chiều /s | Cú giật /s | Ghi chú |
|---|---|---|---|---|---|---|---|---|---|---|
| 66 | — | +0.18 | 1.02 | 1.50 | 0.8 | 46 / −43 | 2160 | 9.7 | 24.2 | bị đẩy nhiều lần; đoạn yên 2–5.5 s: sd 0.42, 4.3 Hz; sau cú đẩy rung 9.5 Hz |
| 67 | — | +1.23 | **0.23** | 0.38 | 0.8 | 35 / −35 | 687 | 2.8 | 2.7 | đứng yên 2.2–6.8 s, duty ≈ −145 |
| 68 | setpoint −0.10 | +1.02 | 0.49 | 0.79 | 7.2 | 28 / −27 | 786 | 12.5 | 21.2 | khâu I kéo duty về ≈ 0, rung suốt lượt |
| 69 | db_ramp 0 (firmware mới, mốc) | +0.35 | 0.48 | 0.72 | 4.3 | 50 / −50 | 831 | 10.7 | 14.2 | |
| 70 | db_ramp 30 | +1.34 | 0.33 | 0.57 | 2.8 | 41 / −40 | 894 | 5.5 | 2.7 | đứng yên 1.7–4.6 s, duty ≈ −130 |
| 71 | db_ramp 30 | −1.09 | 0.41 | 0.66 | 3.3 | 56 / −55 | 752 | 10.5 | 8.5 | đứng yên 1.5–2.7 s |
| 72 | db_ramp 100 | −0.55 | 0.40 | 0.63 | 2.7 | 29 / −27 | 632 | 11.0 | 4.5 | rung đều nhưng mượt hơn |
| 73 | db_ramp 100 | +0.68 | **0.09** | 0.14 | 0.5 | 46 / −46 | 565 | 0.0 | 0.0 | đứng yên từ 2 s tới hết log |

So với nền cũ (r56, r58, r65): sd 0.35–0.46°, đổi chiều 6–8 /s, cú giật 5.8–8.2 /s, trôi ≤ 8 mm.

Đồ thị: [plot_run67.png](research_notes/tuning-report/plot_run67.png), [plot_run70.png](research_notes/tuning-report/plot_run70.png), [plot_run72.png](research_notes/tuning-report/plot_run72.png), [plot_run73.png](research_notes/tuning-report/plot_run73.png).

![run 73](research_notes/tuning-report/plot_run73.png)

### Nhận định

1. **Xe chỉ hết rung khi duty giữ một dấu.** Quét toàn bộ log 42a–73 tìm các cửa sổ 1 s có sd < 0.15°: tất cả (r45, r47, r48, r67, r70, r71, r73) đều có 0 lần duty đổi dấu và \|duty\| trung bình ≥ khoảng 140. Duty −140 trừ deadband còn khoảng −40, dưới ngưỡng bánh bắt đầu quay (120–160): motor đứng yên nhưng ép bánh răng tì về một phía, nên khe hở không còn tác dụng. Đây là bằng chứng mạnh nhất cho giả thuyết **khe hở hộp số + ma sát tĩnh** (suy luận từ log, chưa đo trực tiếp khe hở).
2. **Trạng thái ép này không giữ được bằng thông số.** Các đoạn yên ở lượt mới đều xuất hiện sau khi xe trôi lùi 3–5 cm lúc đầu, làm khâu I (ki·travel) tích khoảng −100 đến −150 duty. Khi khâu I và độ nghiêng trôi dần, duty về quanh 0 và rung quay lại. Đặt lệch setpoint (r68) không giúp vì khâu I lại kéo duty về 0.
3. **Lúc chọn setpoint −0.58 (r54)** để hết trôi, ta đã đặt điểm làm việc đúng vào chỗ duty ≈ 0, chỗ dễ rung nhất. Các lượt 45–48 có setpoint lệch nên có đoạn yên, đổi lại là trôi 4–14 cm.
4. **db_ramp:** 30 không khác nền (vùng mềm quá hẹp so với biên độ duty ±400–600). 100: một lượt mượt hơn (cú giật 4.5 /s so với 14.2 /s ở mốc r69), một lượt đứng yên hoàn toàn. Không lượt nào tệ hơn nền. Bằng chứng còn yếu (2 lượt) nhưng không thấy rủi ro, nên chọn làm mặc định.
5. **Từ firmware không printf** (r66 trở đi), nhịp rung khi đang rung nhanh hơn (khoảng 4.3 Hz so với 3 Hz) và xe luôn trôi lùi 3–5 cm lúc đầu (trước đó khoảng 0.5 cm). Chưa rõ nguyên nhân: có thể do nhịp lấy mẫu đều hơn, điều kiện arm 3° làm đổi thời điểm arm, hoặc cách dựng xe. **Chưa kiểm chứng.**
6. **Rung 9.5 Hz sau cú đẩy ở r66** chưa lặp lại và chưa giải thích được (log hết ở 8 s).

### Kết luận và bước tiếp theo

- **Dừng chỉnh thông số.** Mức rung hiện tại (sd khoảng 0.4° khi đang rung, đứng vô thời hạn, không trôi sau 2 s đầu, duty rms khoảng 8% toàn thang) được người dùng chấp nhận.
- **Cách triệt để:** giảm khe hở hộp số (siết, chèn, hoặc thay motor có khe hở nhỏ hơn) khi có dụng cụ.
- **Nếu muốn thử thêm bằng firmware:** ép bánh răng có chủ ý (một lượng duty nhỏ cố định trong vùng ma sát tĩnh). Chưa chắc giữ được lâu vì khâu I sẽ bù lại; cần thiết kế kỹ trước khi thử.
- **Log nên thêm** (bổ sung mục 5): cờ hoặc bộ đếm số lần duty đổi dấu, để đếm "đoạn yên" trực tiếp.
