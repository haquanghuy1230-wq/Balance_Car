# Balance_Car: xe tự cân bằng hai bánh (STM32F103)

Firmware cho xe tự cân bằng hai bánh (con lắc ngược trên bánh xe), chạy trên STM32F103C8T6:

- Đọc góc nghiêng từ MPU6050 rồi qua bộ lọc bù (complementary filter).
- Đọc tốc độ hai bánh bằng encoder.
- Điều khiển hai động cơ DC qua driver DRV8871 bằng bộ PD (có sẵn tùy chọn vòng tốc độ), chạy ở 200 Hz.

Tham số được đọc và ghi lúc đang chạy qua SWD (ST-Link). Firmware có bộ ghi log 5 s trong RAM để phân tích từng lượt chạy.

## Phần cứng

| Thành phần | Chi tiết |
|---|---|
| MCU | STM32F103C8T6, LQFP48, 72 MHz từ thạch anh ngoài (HSE ×9) |
| Board | Blue Pill (STM32F103C8T6) |
| Cảm biến góc | MPU6050, địa chỉ I2C 0x68 (AD0 = GND), ±2 g, ±500 °/s, DLPF 44/42 Hz, lấy mẫu 200 Hz |
| Driver động cơ | 2 × DRV8871, chế độ slow decay, PWM 20 kHz |
| Động cơ | GA25-370 12 V 130 rpm (theo `reports/`), có encoder. Mỗi vòng bánh khoảng 2008 (trái) và 2092 (phải) count, giải mã x4 |
| Nguồn | TODO: bổ sung (pin, công tắc, cầu chì, mạch hạ áp cho MCU) |
| Nạp/debug | ST-Link (SWD) |

### Sơ đồ chân (từ `Balance_Car.ioc` và `Src/main.c`)

| Chân | Chức năng | Ghi chú |
|---|---|---|
| PB10 / PB11 | I2C2 SCL / SDA (400 kHz) | MPU6050 |
| PA1 / PA0 | TIM2 CH2 / CH1, PWM | Động cơ phải: PA1 = IN1, PA0 = IN2 (sign −1) |
| PB8 / PB9 | TIM4 CH3 / CH4, PWM | Động cơ trái: PB8 = IN1, PB9 = IN2 (sign +1) |
| PA6 / PA7 | TIM3 encoder | Encoder trái (sign −1) |
| PA8 / PA9 | TIM1 encoder | Encoder phải (sign +1) |
| PB6 / PB7 | USART1 TX / RX, 115200 baud | `printf` |
| PC13 | LED (tích cực mức thấp) | Sáng khi hiệu chuẩn gyro, sau đó nháy 1 Hz |
| PA13 / PA14 | SWDIO / SWCLK | ST-Link |
| PD0 / PD1 | HSE OSC_IN / OSC_OUT | Thạch anh ngoài |

Quy ước dấu:
- Phía trước xe là phía có đầu cắm ST-Link.
- Pitch dương nghĩa là xe nghiêng về phía trước.
- Duty dương nghĩa là cả hai bánh chạy tới.

## Yêu cầu phần mềm

| Công cụ | Phiên bản (từ `.settings/bundles.store.json` và `.ioc`) |
|---|---|
| STM32CubeMX | 6.18.1, firmware package STM32Cube FW_F1 V1.8.7 |
| GNU Tools for STM32 (arm-none-eabi-gcc) | 15.3.1+st.1 |
| CMake | 4.4.3+st.1 (CMakeLists yêu cầu ≥ 3.22) |
| Ninja | 1.13.2+st.1 |
| st-arm-clangd | 23.1.0+st.3 |
| STM32CubeProgrammer CLI | TODO: bổ sung phiên bản |
| IDE | VS Code với STM32Cube extension (thư mục `.vscode`, `.settings`). TODO: bổ sung phiên bản |
| gcc cho máy tính (chạy unit test) | TODO: bổ sung |

## Build và flash

Các lệnh dưới đây giả sử `arm-none-eabi-gcc`, `cmake`, `ninja` đã có trong PATH. Các bundle của STM32Cube extension nằm trong `%LOCALAPPDATA%/stm32cube/bundles/`.

```sh
# cấu hình (một lần) và build bản Debug
cmake --preset Debug
cmake --build build/Debug

# nạp qua ST-Link (SWD), verify rồi reset
STM32_Programmer_CLI -c port=SWD mode=UR -w build/Debug/Balance_Car.elf -v -rst
```

Unit test cho logic điều khiển, chạy trên máy tính, không cần board:

```sh
gcc -std=c11 -Wall -Wextra -I Inc test/test_balance.c Src/balance.c -o build/test_balance
build/test_balance          # in "test_balance: all checks passed"
gcc -std=c11 -Wall -Wextra -I Inc test/test_cmd.c Src/cmd.c -o build/test_cmd && build/test_cmd
```

## Sử dụng

1. **Khởi động:**
   - Firmware đợi 100 ms rồi khởi tạo MPU6050 (thử tối đa 5 lần).
   - Sau đó hiệu chuẩn gyro trong 2 s. Trong lúc này LED sáng, **phải để xe nằm yên**.
   - Xong thì bật watchdog (IWDG, khoảng 100 ms), LED nháy 1 Hz.
   - Động cơ **không chạy** sau khi bật nguồn hay reset.
2. **Log UART** (USART1, 115200 8N1):
   - Lúc khởi động in vài dòng bắt đầu bằng `#`, rồi in tiêu đề CSV.
   - Sau đó cứ 20 ms in một dòng dữ liệu:
   ```text
   # MPU6050 OK, WHO_AM_I = 0x68
   # gyro bias raw: <gx> <gy> <gz>
   pitch_cdeg,acc_pitch_cdeg,rate_cdps,enc_l,enc_r
   320,315,-12,0,0            <- giá trị minh họa
   ```
   Đơn vị: góc tính bằng 0.01°, tốc độ góc bằng 0.01 °/s, encoder là tổng số count. Khi đọc I2C lỗi, dòng in ra là `# I2C read error`.
3. **Điều khiển qua SWD:**
   - Mọi lệnh là đọc/ghi biến toàn cục bằng `STM32_Programmer_CLI -c port=SWD mode=HOTPLUG -r32/-w32 <địa chỉ>`. Ở chế độ HOTPLUG, board không bị reset.
   - Lấy địa chỉ biến bằng `arm-none-eabi-nm build/Debug/Balance_Car.elf`.
   - Các biến chính:

     | Biến | Ý nghĩa |
     |---|---|
     | `bal_arm` | 1 = arm. Chỉ arm được khi xe được giữ trong khoảng `arm_window_deg` (8°) quanh setpoint. 0 = tắt |
     | `bal` | Trạng thái: 0 DISARMED, 1 ARMED, 2 TRIPPED. Ngã quá 25°, kẹt động cơ hoặc lỗi cảm biến thì chuyển sang TRIPPED. Ghi `bal_arm` = 0 rồi 1 để arm lại |
     | `bal_p` | Tham số `bal_params_t` (kp, kd, setpoint, kv, ki, kff, deadband…), sửa được lúc đang chạy. Sau reset, các tham số về lại giá trị mặc định trong `main.c` |
     | `test_left`, `test_right`, `test_ms` | Chạy thử động cơ có hẹn giờ. Chỉ chạy khi xe đang disarm |
     | `log_start` | Bộ ghi log 1000 mẫu × 5 ms (5 s, 16 byte/mẫu: pitch, acc_pitch, rate_f, speed, travel, duty, encoder, trạng thái + lý do trip, stall_count) vào `log_buf`: 1 = ghi ngay; 2 = ghi khi lệch quá 6°; 3 = giữ 5 s cuối của một lượt arm (mặc định 3 khi khởi động: lượt đầu tiên sau mỗi lần reset tự được ghi, không cần SWD). Đọc bằng `log_read.sh read NAME` (giải mã: `research_notes/tuning-report/log16.py`). Ghi xong thì `log_mode` = 0 |
     | `cmd_v`, `cmd_t`, `cmd_count`, `cmd_bad`, `rx_drop` | Lệnh lái từ ESP32 qua USART1 RX (PB7), dạng `V<tốc độ> T<rẽ>`, -100..100. Về 0 nếu quá 500 ms không có lệnh. `rx_drop` = số byte bị bỏ vì vòng đệm đầy |
     | `cmd_v_max`, `cmd_t_max`, `bal_p.v_slew` | Lệnh vào bộ điều khiển khi đang cân bằng: V100 = `cmd_v_max` count/s (mặc định 1200), T100 = ±`cmd_t_max` duty mỗi bánh (mặc định 300, T > 0: bánh trái nhanh hơn), tốc độ mục tiêu tăng/giảm tối đa `v_slew` count/s² (mặc định 1600) |
     | `pitch_deg`, `rate_dps`, `reset_flags`, `loop_cycles_max` | Dữ liệu để theo dõi và chẩn đoán |
4. **Tham số mặc định** (đã chỉnh trên sàn ngày 2026-12-06): kp 150, kd 12, setpoint 3.2°, deadband 100, kv = ki = kff = 0 (chỉ PD), duty tối đa 2160/3600 (60 %).

## Cấu trúc thư mục

```text
Balance_Car/
├── Balance_Car.ioc            # cấu hình STM32CubeMX (chân, clock, timer, I2C, UART)
├── CMakeLists.txt             # build chính, thêm các file nguồn của người dùng
├── CMakePresets.json          # preset Debug/Release (Ninja + gcc-arm-none-eabi)
├── STM32F103xx_FLASH.ld       # linker script
├── startup_stm32f103xb.s      # startup code
├── cmake/                     # toolchain file và CMake do CubeMX sinh
├── Drivers/                   # CMSIS và STM32F1xx HAL
├── Inc/                       # header của ứng dụng và HAL config
├── Src/
│   ├── main.c                 # khởi tạo, vòng lặp 200 Hz, bộ lọc góc, SWD/log, printf
│   ├── balance.c              # bộ điều khiển cân bằng (không phụ thuộc HAL)
│   ├── mpu6050.c              # driver MPU6050 qua I2C
│   ├── encoder.c              # đọc encoder bằng timer
│   ├── motor.c                # PWM cho DRV8871
│   └── stm32f1xx_*.c, sys*.c  # code CubeMX sinh, syscalls (printf -> UART)
├── test/test_balance.c        # unit test cho balance.c trên máy tính
├── reports/                   # báo cáo tinh chỉnh (tiếng Việt)
├── research_notes/            # ghi chú nghiên cứu và log các lượt chạy
└── build/                     # thư mục build (bỏ qua trong git)
```

## Các module chính

- **`Src/main.c`**: khởi tạo ngoại vi và khôi phục bus I2C theo errata ES096. Vòng lặp chính làm các việc sau:
  - mỗi 5 ms: đọc MPU6050, tính pitch bằng bộ lọc bù với `CF_ALPHA` 0.997 (τ khoảng 1.7 s), đọc encoder, gọi `balance_step`, cấp duty cho động cơ, ghi log, làm mới watchdog;
  - mỗi 20 ms: in CSV qua UART.
- **`Src/balance.c` / `Inc/balance.h`**: máy trạng thái DISARMED/ARMED/TRIPPED và bộ điều khiển, gồm:
  - PD trên pitch, nhánh D lọc khoảng 25 Hz;
  - vòng tốc độ dạng cascade dời setpoint (`kv`, `ki`, giới hạn `sp_lim_deg`);
  - bù back-EMF (`kff`), bù vùng chết (`deadband`), kẹp duty, phát hiện kẹt động cơ.

  Module này không phụ thuộc HAL nên test được trên máy tính.
- **`Src/mpu6050.c`**: khởi tạo cảm biến, đọc 14 byte dữ liệu thô, đo bias gyro.
- **`Src/encoder.c`**: chuyển bộ đếm timer 16 bit thành số count mỗi chu kỳ (`delta`) và vị trí tích lũy (`pos`), có hệ số dấu.
- **`Src/motor.c`**: chuyển duty có dấu thành PWM trên IN1/IN2 (slow decay) và kẹp ở `MOTOR_DUTY_MAX`.
- **`test/test_balance.c`**: kiểm tra arm/trip, dấu PD, kẹp duty, deadband, phát hiện kẹt, vòng tốc độ, bộ lọc D, kff.

## Vấn đề đã biết / TODO

- `MOTOR_DUTY_MAX` đang cố định ở 60 %. Ghi chú trong code: "shortcut: fixed cap, revisit after the fuse is fitted".
- Vòng tốc độ (`kv`, `ki`) và `kff` đang tắt mặc định. Khi bật, chúng gây dao động chậm 1–2 s ở các lượt thử ngày 2026-12-06. Chi tiết trong `reports/Thông số đứng yên xe cân bằng.md`.
- MCU đang lấy nguồn từ ST-Link qua dây ngắn, dây này kéo xe khi xe trôi. Báo cáo đề xuất cấp nguồn bằng mạch hạ áp từ pin trước khi tinh chỉnh tiếp (kế hoạch thí nghiệm phần B).
- Bias gyro chỉ được hiệu chuẩn lúc khởi động, xe phải nằm yên trong 2 s đó.
- USART1 (PB6/PB7) dự kiến nối với ESP32 cho Bluetooth. TODO: bổ sung.

## Tác giả

Hà Quang Huy
