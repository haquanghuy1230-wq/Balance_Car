# Dạng sóng: có và không có bộ điều khiển, bộ lọc bù và Kalman

Số liệu đo trên xe ngày 23/12/2026, firmware commit 50e144a. Log RAM ghi 200 mẫu/giây (5 ms một mẫu), mỗi lượt 5 giây.
Hình và số liệu được tạo bằng [report_figs.py](<../research_notes/Dạng sóng PID và bộ lọc/report_figs.py>).
Log gốc: `start_pid.hex` và `fall_nopid2.hex` trong [data](<../research_notes/Thông số đứng yên xe cân bằng/data>).

## Tóm tắt

- **Không có bộ điều khiển, xe ngã trong chưa tới 0,4 s.** Sai số góc tăng theo hàm mũ với hằng số thời gian 0,123 s, tức cứ 85 ms lại tăng gấp đôi. Xe vượt 25° sau 0,38 s và nằm hẳn xuống sàn (−79°) sau khoảng 0,6 s.
- **Có bộ điều khiển (PD góc + PI tốc độ), xe vào ổn định sau khoảng 1,1–2,2 s.** Lúc vừa vào cân bằng, sai số dao động tối đa 3,6°. Sai số vào dải ±2° sau 1,1 s và vào dải ±1° sau 2,2 s. Sau đó xe đứng với độ lệch chuẩn 0,34°. Duty lớn nhất là 1071, chỉ khoảng 42% giới hạn 2520. Xe trôi tổng cộng khoảng 7 cm rồi tự kéo về.
- **Bộ lọc bù cho góc chính xác hơn các cách còn lại trên cùng dữ liệu:**
  - Gia tốc kế dùng một mình thì nhiễu ±3–5° và vọt tới 38° khi xe va chạm.
  - Gyro dùng một mình thì không biết góc tuyệt đối.
  - Kalman 1-D với thông số phổ biến có sai số gấp 2–3,6 lần bộ lọc bù, và tốn khoảng 5 lần phép tính.

## 1. Khởi động: có và không có bộ điều khiển

![Khởi động có và không có điều khiển](<../research_notes/Dạng sóng PID và bộ lọc/fig1_pid_khoi_dong.png>)

**Cách đo:**
- **Có điều khiển:** xe nằm trên sàn, được dựng lên. Bộ điều khiển tự bật khi góc vào ±8°. Log bắt đầu khoảng 0,3 s sau thời điểm đó.
- **Không điều khiển:** tắt cân bằng (`bal_arm` = 0) và tắt pin, nên motor không thể quay. Xe được giữ thẳng rồi thả tay. Gốc thời gian t = 0 là lúc sai số vượt 1°.

| Chỉ số | Có điều khiển | Không điều khiển |
|---|---|---|
| Sai số lúc t = 0 | −3,56° | ~1° (vừa thả tay) |
| Sai số lớn nhất | 3,56° | 79° (ngã nằm sàn) |
| Vào dải ±2° / ±1,5° / ±1° | 1,11 s / 1,18 s / 2,18 s | Không bao giờ |
| Thời điểm vượt 5° / 10° / 25° / 45° / 70° | Không vượt | 0,185 / 0,255 / 0,380 / 0,480 / 0,580 s |
| Sai số khi đã ổn định (2,0–3,4 s) | Trung bình +0,61°, độ lệch chuẩn 0,34° | — |
| Sau 3,4 s | Độ lệch chuẩn 0,45°, đỉnh-đỉnh 1,56° | — |
| Duty lớn nhất | 1071 / 2520 (42%) | 0 |
| Tốc độ bánh lớn nhất | 1130 count/s (~11 cm/s) | 0 |

**Diễn giải:**
- **Không có điều khiển, xe là một con lắc ngược không ổn định.** Từ 2° tới 15°, sai số khớp với hàm mũ |θ| ∝ e^(t/0,123 s), tức λ = 8,1 s⁻¹. Với con lắc ngược, λ = √(g/L), suy ra chiều dài con lắc tương đương L = g/λ² ≈ **15 cm**. Đó là thời gian xe cho phép bộ điều khiển phản ứng: cứ 85 ms trễ, sai số tăng gấp đôi. Vòng điều khiển 5 ms nhanh hơn 17 lần.
- **Có điều khiển, xe không ổn định ngay mà dao động tắt dần khoảng 1 s rồi mới hội tụ.**
  - Trong 1,1 s đầu, bánh chạy qua lại tới ±1100 count/s để bắt lại góc, sai số dao động −3,6° đến +0,9°.
  - Từ 1,2 s đến 2,5 s, vòng tốc độ kéo xe về chỗ cũ. Lúc dao động, xe đã chạy tới khoảng 4 cm. Giai đoạn này xe nghiêng nhẹ +1° và lùi khoảng 7 cm, dừng ở khoảng −3 cm so với chỗ bắt đầu.
  - Từ khoảng 2,5 s, xe gần như đứng yên.
  - Sau 3,4 s xuất hiện dao động nhỏ ±0,8°, chu kỳ khoảng 0,35 s. Đây là dao động giới hạn do khe hở hộp số, đã phân tích trong báo cáo [Khe hở hộp số và độ rung](<Khe hở hộp số và độ rung.md>).
- **Duty chỉ dùng tới 42% giới hạn:** lúc khởi động vẫn còn dư nhiều lực để chống nhiễu.

**Ghi chú về "PID":** firmware không dùng PID một vòng. Nó dùng hai vòng lồng nhau:
- Vòng trong là **PD trên góc**: `u = kp·e + kd·ω`, với kp = 200, kd = 16.
- Vòng ngoài là **PI trên tốc độ bánh** (kv = 0,002, ki = 0,0015): làm lệch góc mục tiêu để xe không trôi.
- Thêm thành phần **bù phản điện động** kff = 0,8.

Không có khâu I trên góc. Vai trò đó do khâu I của vòng tốc độ đảm nhận.

## 2. Bộ lọc: gia tốc kế, gyro, bộ lọc bù và Kalman

![So sánh bộ lọc](<../research_notes/Dạng sóng PID và bộ lọc/fig2_bo_loc.png>)

![Bộ lọc bù và Kalman lúc khởi động](<../research_notes/Dạng sóng PID và bộ lọc/fig3_bu_vs_kalman.png>)

**Cách làm:** cả bốn cách ước lượng góc được chạy lại trên **cùng một** dữ liệu cảm biến đã ghi, gồm góc từ gia tốc kế và tốc độ góc từ gyro, nên so sánh công bằng.
- Tốc độ gyro được khôi phục từ bản đã lọc 25 Hz trong log.
- Kiểm chứng: chạy lại bộ lọc bù offline cho kết quả **trùng với góc firmware tính trên xe tới 0,06°**.

Bốn cách ước lượng:
1. **Chỉ gia tốc kế (không lọc):** θ = atan2(ax, az).
2. **Chỉ gyro:** θ = θ₀ + ∫ω dt.
3. **Bộ lọc bù (đang dùng):** θ = 0,997·(θ + ω·dt) + 0,003·θ_acc, hằng số thời gian τ ≈ 1,7 s.
4. **Kalman 1-D:** hai trạng thái là góc và bias gyro, dạng phổ biến của TKJ Electronics với Q_angle = 0,001, Q_bias = 0,003, R = 0,03.

**Thước đo:** trong vài giây, tích phân gyro phản ánh đúng chuyển động thật của thân xe, vì bias gyro còn lại chỉ 0,01–0,03 °/s. Nhưng nó không biết góc ban đầu. Vì vậy, sai số của từng bộ lọc được tính bằng độ lệch so với tích phân gyro, sau khi bỏ đi một đường xu hướng tuyến tính. Phần còn lại là sai số mà bộ lọc tự thêm vào: nhiễu gia tốc kế, và gia tốc của bánh xe làm lệch phép đo trọng lực.

| Tình huống | Chỉ gia tốc kế | Bộ lọc bù | Kalman 1-D |
|---|---|---|---|
| Xe ngã tự do, 0–0,6 s: RMS / lớn nhất | 5,78° / **38,1°** | **0,44° / 0,72°** | 1,03° / 1,86° |
| Đang cân bằng, cả lượt 0–5 s: RMS | 2,02° | **0,17°** | 0,61° |
| Đang cân bằng, đứng yên 2,0–3,4 s: RMS | 0,70° | **0,03°** | 0,05° |
| Phép tính mỗi bước 5 ms | 1 atan2 | 2 nhân + 3 cộng | ~20 nhân/cộng + 2 chia, 4 phần tử ma trận P |

**Diễn giải:**
- **Không lọc (chỉ gia tốc kế) thì không dùng được để điều khiển.** Gia tốc kế đo cả trọng lực lẫn gia tốc của xe. Khi bánh tăng tốc, khi rung, hay khi xe đập xuống sàn (hình 2a, t ≈ 0,6 s), góc đọc được nhảy ±3–5°, có lúc tới 38°. Đưa thẳng vào khâu P với kp = 200 thì riêng nhiễu đó đã cho duty dao động ±600–1000.
- **Chỉ gyro thì mượt và đúng dạng chuyển động, nhưng sai góc tuyệt đối.** Ở hình 2b, đường gyro song song với bộ lọc bù nhưng lệch khoảng +1,5°. Đó là sai số từ góc ban đầu, và gyro không bao giờ tự sửa được. Ngoài ra, bias gyro còn lại làm góc trôi dần: 0,01–0,03 °/s, tức 0,6–1,8° mỗi phút. Xe cân bằng quanh một góc sai thì sẽ chạy trôi mãi.
- **Bộ lọc bù lấy phần tốt của cả hai:** gyro ở tần số cao (chuyển động nhanh) và gia tốc kế ở tần số thấp (góc tuyệt đối, chống trôi). Khi xe ngã, nó bám chuyển động thật với sai số 0,44°. Lúc đứng yên, nó chỉ thêm 0,03° nhiễu.
- **Kalman với thông số phổ biến kém hơn trên xe này.** Mức tin gia tốc kế R = 0,03 làm Kalman tin gia tốc kế nhiều hơn bộ lọc bù. Vì vậy gia tốc của bánh lọt vào nhiều hơn: lúc khởi động có chỗ lệch tới 1,8° so với bộ lọc bù (hình 3, t ≈ 0,5–1 s). Chỉnh lại Q và R thì Kalman có thể tiến gần bộ lọc bù. Lý do: với hệ một trục, Kalman ở trạng thái xác lập về bản chất chính là một bộ lọc bù có hệ số được chọn tối ưu ([Higgins 1975](https://allaboutcircuits.com/uploads/articles/A_comparison_of_complementary_and_kalman_filtering.pdf)). Phần Kalman làm thêm được là ước lượng bias gyro trực tuyến. Nhưng bias còn lại trên xe này chỉ gây sai số khoảng 0,02–0,05°, nhỏ hơn rung do khe hở hộp số khoảng 25 lần (xem [Cấu hình tốt nhất và bộ lọc](<Cấu hình tốt nhất và bộ lọc.md>)).
- **Chi phí:** STM32F103 không có bộ tính số thực phần cứng. Bộ lọc bù cần 5 phép tính mỗi bước, Kalman cần khoảng 25 phép tính kèm 2 phép chia. Các nghiên cứu trên vi điều khiển không có FPU cho kết quả tương tự: bộ lọc bù sai số 1,49°, EKF 1,56°, nhưng EKF chậm hơn khoảng 5 lần ([Büscher et al. 2021](https://pmc.ncbi.nlm.nih.gov/articles/PMC8069451)).

**Kết luận chọn bộ lọc:** dùng bộ lọc bù vì trên chính dữ liệu của xe này nó chính xác nhất (sai số 0,03–0,44° tùy tình huống), đơn giản, rẻ, và chỉ có một hệ số α cần chỉnh. Kalman không mang lại độ chính xác tốt hơn mà tốn nhiều phép tính và nhiều thông số phải chỉnh hơn.

## Giới hạn của số liệu

- **Chỉ có một lượt cho mỗi trường hợp.** Thời gian ổn định 1,1–2,2 s là của một lần khởi động. Lần khác có thể khác ±0,5 s tùy cách dựng xe.
- **Log có điều khiển bắt đầu trễ khoảng 0,3 s sau khi bộ điều khiển bật**, nên không thấy khoảnh khắc đầu tiên. Lúc t = 0, sai số đã là −3,6°.
- **Kalman chỉ được thử với một bộ thông số** (mặc định của TKJ) và chạy offline, chưa nạp lên xe.
- **"Thước đo" tích phân gyro** chỉ đúng trong vài giây và không cho góc tuyệt đối. Vì vậy bảng so sánh đo sai số động (thêm vào chuyển động), không đo sai số góc tuyệt đối.
