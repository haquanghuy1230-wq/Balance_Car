/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include "mpu6050.h"
#include "encoder.h"
#include "motor.h"
#include "balance.h"
#include "cmd.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LED_PERIOD_MS   500  /* toggle -> 1 Hz blink */
#define PRINT_PERIOD_MS 20   /* 50 lines/s, ~2.3 KB/s at 115200 baud */
#define LOOP_PERIOD_MS  5    /* control loop 200 Hz, matches MPU sample rate */
#define CAL_SAMPLES     400  /* 400 x 5 ms = 2 s gyro calibration, car must stay still */
#define GYRO_SETTLE_MS  1000 /* gyro settle time after mpu6050_init, before calibration */
#define GYRO_LSB_DPS    65.5f
#define CF_ALPHA        0.997f /* tau ~1.7 s: wheel acceleration pulls the accel angle, 0.5 s was too short (report 2026-12-06) */
#define RAD2DEG         57.29578f
#define ARM_ACC_AGREE_DEG 3.0f /* arm only if CF pitch and accel pitch agree: a bad gyro bias offsets the CF */
#define MPU_STARTUP_MS  100  /* MPU6050 power-up time before the first I2C access */
#define MPU_INIT_TRIES  5
#define MPU_RETRY_MS    50
#define IWDG_RELOAD     1000 /* ~100 ms at LSI/4; must stay well above LOOP_PERIOD_MS */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* Global (not local) so the debugger / SWD can read them while running. */
volatile mpu6050_raw_t imu;
volatile uint8_t mpu_id;
volatile HAL_StatusTypeDef mpu_init_status, mpu_read_status;
volatile uint32_t mpu_read_count;
volatile uint8_t mpu_init_tries;  /* attempts used at boot: 1 = first try worked */
/* Pitch: positive = tilted forward (front = ST-Link header side).
   pitch = atan2(ax, az), rate = -gy (verified on the car). */
volatile float gyro_bias[3];     /* raw gx, gy, gz offsets from calibration */
volatile float acc_pitch_deg;    /* accelerometer only: noisy, no drift */
volatile float rate_dps;         /* gyro Y minus bias */
volatile float gyro_only_deg;    /* gyro integral only: checks gyro sign, drifts slowly */
volatile float pitch_deg;        /* complementary filter output */
/* Left = TIM3 (PA6/PA7), right = TIM1 (PA8/PA9). Signs verified by hand: forward = positive.
   Hand-measured ~2008 (L) / ~2092 (R) counts per wheel revolution (x4 decoding). */
encoder_t enc_left  = { .htim = &htim3, .sign = -1 };
encoder_t enc_right = { .htim = &htim1, .sign = +1 };
/* Wiring after the 2026-12-12 rewiring (wheels-up test, 300 duty, encoders unchanged):
   left wheel  = TIM4: CH3 (PB8) = IN1, CH4 (PB9) = IN2, IN1 high -> forward  -> sign +1
   right wheel = TIM2: CH2 (PA1) = IN1, CH1 (PA0) = IN2, IN1 high -> backward -> sign -1
   (before 2026-12-12 the left wheel was on TIM2 and the right wheel on TIM4) */
motor_t mot_left  = { .htim = &htim4, .ch_in1 = TIM_CHANNEL_3, .ch_in2 = TIM_CHANNEL_4, .sign = +1 };
motor_t mot_right = { .htim = &htim2, .ch_in1 = TIM_CHANNEL_2, .ch_in2 = TIM_CHANNEL_1, .sign = -1 };

/* Step 4 test, driven only over SWD: write test_left / test_right (duty), then test_ms (> 0).
   Motors run for test_ms and stop by themselves. Nothing moves after power-up or reset. */
volatile int32_t test_left, test_right, test_ms;

/* Step 5 balance controller. bal_arm = 1 at boot: stand-alone on battery, no SWD needed.
   bal_arm = 1 arms only if the car is held within arm_window_deg of the setpoint.
   It also waits until pitch_deg and acc_pitch_deg agree within ARM_ACC_AGREE_DEG.
   Tripped (fall or sensor error) -> reset, or write bal_arm = 0, then 1 again to re-arm.
   While bal_arm != 0 any step-4 timed test is cancelled: tests only run disarmed. */
volatile uint32_t reset_flags;     /* RCC_CSR at boot: bit26 PIN, 27 POR, 28 SW, 29 IWDG */
volatile uint32_t loop_cycles_max;  /* worst 5 ms control step, CPU cycles (72 per us) */
volatile uint32_t print_cycles_max; /* worst printf block, CPU cycles */
volatile int32_t bal_arm = 1; /* still gated: arm window, CF/accel agreement, gyro cal first */
/* ground-tuned 2026-12-12 without cable support (runs 31-49, research_notes/.../data):
   - total speed gain kp*kv + kff must beat the motor's ~0.77 duty per counts/s (back-EMF,
     wheels-up), else the car runs away (runs 31-35); kff carries most of it so the sp_lim
     clamp cannot take the braking away at speed (runs 42a/43 fell that way)
   - kv-only above ~0.0055 at kp 200 oscillates at ~0.4 s (runs 37-39); kd 18 chatters at 8 Hz (run 46)
   - balance point shifts with where the car stands (floor); ki holds position, drifting
     (setpoint - balance)/ki before it stops (~6.7 cm per deg). 2026-12-13 (runs 54-58): setpoint
     = mean standstill pitch -0.58 removed the drift (+-5 mm); kd 16 + kv 0.0020 halved the
     gearbox-backlash jitter (pitch sd 0.80 -> 0.38/0.43 deg); kv 0.0018 was worse (run 57) */
volatile bal_params_t bal_p = { .kp = 200, .kd = 16, .setpoint_deg = -0.58f,
                                .kv = 0.0020f, .ki = 0.0015f, .sp_lim_deg = 5, .kff = 0.8f,
                                .arm_window_deg = 8, .trip_deg = 25, .duty_limit = 2520,
                                /* 70 % for stand-alone push tests (run B70b); MOTOR_DUTY_MAX (80 %) is the hard cap */
                                /* deadband 100: wheels-up log showed no motion below ~|100| duty */
                                .deadband = 100,
                                /* stall: >= 30 % duty with <= 1 count per 5 ms for 0.5 s -> TRIPPED */
                                .stall_duty = 1080, .stall_counts = 1, .stall_steps = 100,
                                /* filters (were #defines, now RAM-tunable for jitter tests):
                                   rate 25 Hz IIR; speed tau ~20 ms (0.05 added lag in the 1-2 s swing band) */
                                .rate_alpha = 0.44f, .speed_alpha = 0.2f,
                                /* soft deadband below |u| = 100: fewer duty jumps (runs 69-73); 0 = old full step */
                                .db_ramp = 100,
                                /* app speed target ramp: 0 -> 800 counts/s in 0.5 s, same when released */
                                .v_slew = 1600 };
bal_t bal = { .state = BAL_DISARMED };

/* 5 s ring logger at the control rate, commanded over SWD with log_start:
     1 = record LOG_N samples from now;
     2 = keep recording into the ring, and once |pitch - setpoint| > LOG_TRIG_DEG keep
         LOG_PRE samples before the trigger and stop LOG_N - LOG_PRE samples after it;
     3 = keep recording into the ring; when an armed run ends (TRIPPED or disarmed) the
         trigger is set there and LOG_POST more samples are kept -> the last ~5 s of the run.
   Done when log_mode = 0. Chronological order: sample k = log_buf[(log_w - LOG_N + k) % LOG_N]
   (k from max(0, LOG_N - log_w)); the trigger is at k = log_trig - (log_w - LOG_N). */
#define LOG_TRIG_DEG 6.0f
#define LOG_PRE      40   /* 200 ms before the trigger */
/* 16 bytes, struct '<hhhhhhbbBB' in Python. P, D, FF and sp_off are recomputed offline:
   sp_off = clamp(-(kv*speed + ki*travel), sp_lim), P = kp*(pitch - setpoint - sp_off),
   D = kd*rate_f, FF = kff*speed (see research_notes/tuning-report/log16.py). */
typedef struct {
  int16_t pitch_cdeg;  /* CF pitch, 0.01 deg */
  int16_t acc_cdeg;    /* accelerometer pitch, 0.01 deg */
  int16_t rate_ddps;   /* bal.rate_f (D-term rate), 0.1 deg/s */
  int16_t speed;       /* bal.speed, filtered wheel speed, counts/s */
  int16_t travel;      /* bal.travel, speed-loop integral, counts */
  int16_t duty;        /* duty the motors got, after the MOTOR_DUTY_MAX clamp (before per-motor sign) */
  int8_t  dl, dr;      /* encoder counts in this 5 ms step, left / right */
  uint8_t state;       /* bits 0-1 bal_state_t, bits 2-4 bal_trip_t */
  uint8_t stall;       /* bal.stall_count, saturated at 255 */
} log_rec_t;
_Static_assert(sizeof(log_rec_t) == 16, "log record layout is read by the PC scripts");
#define LOG_N    1000
#define LOG_POST 20   /* 100 ms after the end of the run */
log_rec_t log_buf[LOG_N];
/* 3 at boot: the first armed run after every reset is logged without SWD, so unplugging the
   ST-Link (which once reset the board) no longer loses the run. It stays until the next
   log_start command or reset; later runs are not logged unless log_start is written again. */
volatile int32_t log_start = 3;    /* command, cleared by the firmware */
volatile uint32_t log_mode;        /* 0 idle/done, 1 recording, 2 waiting for trigger, 3 waiting for run end */
static uint8_t log_was_armed;
volatile uint32_t log_w;           /* samples written since the command (ring write count) */
volatile uint32_t log_trig;        /* log_w at the trigger */
static uint32_t log_stop_at;

/* Drive commands from the ESP32 (USART1 RX, PB7): "V<speed> T<turn>\n", -100..100. Read over SWD:
   cmd_v / cmd_t = last command, 0 after CMD_TIMEOUT_MS without one; cmd_count / cmd_bad =
   valid / rejected lines (cmd_bad rising = wiring, baud rate or noise).
   While balancing: speed target = cmd_v * cmd_v_max / 100 counts/s (ramped by bal_p.v_slew),
   turn = cmd_t * cmd_t_max / 100 duty, added + to the left wheel and - to the right one
   (balance_turn). cmd_t > 0 (app button right) -> left wheel faster -> the car should turn
   right, seen from behind (front = ST-Link side). Not yet checked on the car. motor_set()
   applies each motor's sign (right motor is -1), so +duty = forward on both wheels. */
#define CMD_TIMEOUT_MS 500
volatile int32_t cmd_v, cmd_t;
volatile int32_t cmd_v_max = 1200;   /* counts/s at V100 (~12 cm/s, 1 cm ~ 100 counts); 800 was fine but slow */
volatile int32_t cmd_t_max = 300;    /* duty per wheel at T100 (~10 %) */
volatile uint32_t cmd_count, cmd_bad;
volatile uint32_t rx_drop;           /* bytes dropped because the ring was full */
static cmd_rx_t cmd_rx;              /* filled by USART1_IRQHandler, drained by the main loop */
static cmd_parser_t cmd_p;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* float -> int16 for the log, saturated: an out-of-range float-to-int cast is undefined */
static int16_t sat16(float x)
{
  return x >= 32767.0f ? 32767 : (x > -32768.0f ? (int16_t)x : -32768);  /* NaN -> -32768 */
}
/* STM32F1 errata ES096 2.8.7 "I2C analog filter may provide wrong value, locking BUSY flag
   and preventing master mode entry". Workaround steps 1-13, in that order, I2C clock kept on.
   I2C2: PB10 = SCL, PB11 = SDA. */
static void i2c2_set_pins(uint32_t mode)
{
  GPIO_InitTypeDef g = { .Pin = GPIO_PIN_10 | GPIO_PIN_11, .Mode = mode,
                         .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_HIGH };
  HAL_GPIO_Init(GPIOB, &g);
}

static void i2c2_pin(uint16_t pin, GPIO_PinState s)
{
  HAL_GPIO_WritePin(GPIOB, pin, s);
  /* wait for the line to follow (pull-up rise time), max ~1 ms */
  for (uint32_t t0 = HAL_GetTick(); HAL_GPIO_ReadPin(GPIOB, pin) != s && HAL_GetTick() - t0 < 2; ) {}
}

static void i2c2_bus_recover(void)
{
  CLEAR_BIT(I2C2->CR1, I2C_CR1_PE);                                   /* 1 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_PIN_SET);
  i2c2_set_pins(GPIO_MODE_OUTPUT_OD);                                  /* 2 */
  /* a slave reset-interrupted mid-read holds SDA low: clock up to 9 bits until it lets go */
  for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_RESET; i++) {
    i2c2_pin(GPIO_PIN_10, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 100; d++) {}   /* ~5 us half period */
    i2c2_pin(GPIO_PIN_10, GPIO_PIN_SET);
    for (volatile int d = 0; d < 100; d++) {}
  }
  i2c2_pin(GPIO_PIN_10, GPIO_PIN_SET);   i2c2_pin(GPIO_PIN_11, GPIO_PIN_SET);    /* 3 */
  i2c2_pin(GPIO_PIN_11, GPIO_PIN_RESET);                               /* 4-5 SDA low  */
  i2c2_pin(GPIO_PIN_10, GPIO_PIN_RESET);                               /* 6-7 SCL low  */
  i2c2_pin(GPIO_PIN_10, GPIO_PIN_SET);                                 /* 8-9 SCL high */
  i2c2_pin(GPIO_PIN_11, GPIO_PIN_SET);                                 /* 10-11 SDA high = STOP */
  i2c2_set_pins(GPIO_MODE_AF_OD);                                      /* 12 */
  SET_BIT(I2C2->CR1, I2C_CR1_SWRST);                                   /* 13 */
  CLEAR_BIT(I2C2->CR1, I2C_CR1_SWRST);                                 /* 14 */
  hi2c2.State = HAL_I2C_STATE_RESET;  /* force full re-init (MSP keeps the same pin config) */  HAL_I2C_Init(&hi2c2);                                                /* 15 PE = 1 */
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  reset_flags = RCC->CSR;
  RCC->CSR |= RCC_CSR_RMVF;          /* clear so the next reset cause is unambiguous */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  /* cycle counter for loop timing */
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  setvbuf(stdout, NULL, _IONBF, 0);  /* send each printf right away */

  uint8_t id = 0;
  /* MPU6050 needs tens of ms after power-up; at a cold boot the MCU is faster. Wait, then retry. */
  HAL_Delay(MPU_STARTUP_MS);
  HAL_StatusTypeDef st = HAL_ERROR;
  for (int attempt = 0; attempt < MPU_INIT_TRIES && st != HAL_OK; attempt++) {
    if (attempt) HAL_Delay(MPU_RETRY_MS);
    i2c2_bus_recover();
    st = mpu6050_init(&hi2c2, &id);
    mpu_init_tries = (uint8_t)(attempt + 1);
  }
  mpu_id = id;
  mpu_init_status = st;
  if (st != HAL_OK)
    printf("# MPU6050 init failed, HAL status %d - check wiring/pull-ups\r\n", st);
  else if (id != MPU6050_WHO_AM_I)
    printf("# WARNING: WHO_AM_I = 0x%02X (expected 0x68), continuing\r\n", id);
  else
    printf("# MPU6050 OK, WHO_AM_I = 0x68\r\n");

  /* LED on (active low) = calibrating, keep the car still */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
  /* gyro output still settles after the init (2026-12-12: bias came out ~30 LSB off the
     steady reading = 0.45 deg/s), so wait before averaging */
  HAL_Delay(GYRO_SETTLE_MS);
  float bias[3] = {0};
  if (mpu6050_gyro_bias(&hi2c2, CAL_SAMPLES, LOOP_PERIOD_MS, bias) != HAL_OK)
    printf("# gyro calibration failed, bias = 0\r\n");
  for (int k = 0; k < 3; k++) gyro_bias[k] = bias[k];
  printf("# gyro bias raw: %d %d %d\r\n", (int)bias[0], (int)bias[1], (int)bias[2]);
  if (encoder_start(&enc_left) != HAL_OK || encoder_start(&enc_right) != HAL_OK)
    printf("# encoder start failed\r\n");
  if (motor_start(&mot_left) != HAL_OK || motor_start(&mot_right) != HAL_OK)
    printf("# motor PWM start failed\r\n");
  printf("pitch_cdeg,acc_pitch_cdeg,rate_cdps,enc_l,enc_r\r\n");  /* centi-degrees: no float printf */

  mpu6050_raw_t sample;
  float pitch = 0, gyro_only = 0;
  int have_pitch = 0;
  const float dt = LOOP_PERIOD_MS / 1000.0f;
  uint32_t t_led = HAL_GetTick(), t_print = t_led, t_loop = t_led;

  /* Independent watchdog: if the loop stops refreshing for ~100 ms (LSI 30-60 kHz -> 67-133 ms),
     the MCU resets and the motors coast. Started after the 2 s calibration; cannot be stopped. */
  DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP;  /* do not reset while halted by the debugger */
  IWDG->KR = 0xCCCC;                      /* start */
  IWDG->KR = 0x5555;                      /* unlock PR/RLR */
  IWDG->PR = 0;                           /* /4 -> ~10 kHz */
  IWDG->RLR = IWDG_RELOAD;
  while (IWDG->SR) {}                     /* wait until the new values are taken */
  IWDG->KR = 0xAAAA;                      /* refresh */

  /* the receiver ran during the ~3 s calibration: drop the stale byte and its ORE/FE flags */
  (void)USART1->SR;
  (void)USART1->DR;
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);  /* command bytes -> cmd_rx */
  HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  uint32_t t_cmd = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    uint8_t rx_c;
    while (cmd_rx_get(&cmd_rx, &rx_c)) {
      int r = cmd_feed(&cmd_p, (char)rx_c);
      if (r > 0) { cmd_v = cmd_p.v; cmd_t = cmd_p.t; cmd_count++; t_cmd = now; }
      else if (r < 0) cmd_bad++;
    }
    if (now - t_cmd > CMD_TIMEOUT_MS) cmd_v = cmd_t = 0;  /* link lost: stop */
    if (now - t_led >= LED_PERIOD_MS) {
      t_led += LED_PERIOD_MS;
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
    if (now - t_loop >= LOOP_PERIOD_MS) {
      t_loop += LOOP_PERIOD_MS;
      IWDG->KR = 0xAAAA;  /* watchdog refresh: only the control loop keeps the MCU alive */
      uint32_t c0 = DWT->CYCCNT;
      encoder_update(&enc_left);
      encoder_update(&enc_right);
      mpu_read_status = mpu6050_read(&hi2c2, &sample);
      if (mpu_read_status == HAL_OK) {
        imu = sample;
        mpu_read_count++;
        float acc = atan2f((float)sample.ax, (float)sample.az) * RAD2DEG;
        float rate = -((float)sample.gy - bias[1]) / GYRO_LSB_DPS;
        if (!have_pitch) {  /* start from the accelerometer angle, no slow converge */
          pitch = gyro_only = acc;
          have_pitch = 1;
        }
        pitch = CF_ALPHA * (pitch + rate * dt) + (1.0f - CF_ALPHA) * acc;
        gyro_only += rate * dt;
        acc_pitch_deg = acc;
        rate_dps = rate;
        gyro_only_deg = gyro_only;
        pitch_deg = pitch;
      }

      /* motors: balance when armed, else a step-4 timed test, else coast */
      int sensor_ok = (mpu_init_status == HAL_OK && mpu_read_status == HAL_OK && have_pitch);
      bal_params_t p = bal_p;
      int32_t wheel_counts = (enc_left.delta < 0 ? -enc_left.delta : enc_left.delta)
                           + (enc_right.delta < 0 ? -enc_right.delta : enc_right.delta);
      /* gate only the DISARMED -> ARMED step; an armed or tripped state is not affected */
      int arm_ok = bal.state != BAL_DISARMED || fabsf(pitch - acc_pitch_deg) < ARM_ACC_AGREE_DEG;
      int32_t duty = balance_step(&bal, &p, pitch, rate_dps, wheel_counts,
                                  enc_left.delta + enc_right.delta, bal_arm != 0 && arm_ok, sensor_ok,
                                  (float)cmd_v * (float)cmd_v_max / 100.0f);
      int32_t applied = 0;
      if (bal_arm) {
        test_ms = 0;
        int32_t left, right;  /* turn only while ARMED: a disarmed or tripped car never moves */
        int32_t turn = bal.state == BAL_ARMED ? cmd_t * cmd_t_max / 100 : 0;
        balance_turn(duty, turn, p.duty_limit, &left, &right);
        applied = motor_set(&mot_left, left);  /* logged after the MOTOR_DUTY_MAX clamp */
        motor_set(&mot_right, right);
      } else if (test_ms > 0) {
        test_ms -= LOOP_PERIOD_MS;
        applied = motor_set(&mot_left, test_left);
        motor_set(&mot_right, test_right);
      } else {
        test_ms = 0;
        motor_set(&mot_left, 0);
        motor_set(&mot_right, 0);
      }

      if (log_start) {  /* new command restarts the log */
        log_w = 0;
        log_trig = 0;
        log_stop_at = LOG_N;
        log_mode = (log_start == 2 || log_start == 3) ? (uint32_t)log_start : 1;
        log_was_armed = 0;
        log_start = 0;
      }
      if (log_mode) {
        log_rec_t *r = &log_buf[log_w % LOG_N];
        r->pitch_cdeg = sat16(pitch * 100);
        r->acc_cdeg = sat16(acc_pitch_deg * 100);
        r->rate_ddps = sat16(bal.rate_f * 10);
        r->speed = sat16(bal.speed);
        r->travel = sat16(bal.travel);
        r->duty = (int16_t)applied;
        r->dl = (int8_t)enc_left.delta;    /* max ~23 counts / 5 ms at full speed */
        r->dr = (int8_t)enc_right.delta;
        r->state = (uint8_t)(bal.state | (bal.trip_cause << 2));
        r->stall = (uint8_t)(bal.stall_count > 255 ? 255 : bal.stall_count);
        if (log_mode == 2 && fabsf(pitch - p.setpoint_deg) > LOG_TRIG_DEG) {
          log_trig = log_w;
          log_stop_at = log_w + (LOG_N - LOG_PRE);
          log_mode = 1;
        }
        if (log_mode == 3) {
          if (bal.state == BAL_ARMED) {
            log_was_armed = 1;
          } else if (log_was_armed) {  /* run just ended */
            log_trig = log_w;
            log_stop_at = log_w + LOG_POST;
            log_mode = 1;
          }
        }
        log_w = log_w + 1;
        if (log_mode == 1 && log_w >= log_stop_at) log_mode = 0;
      }
      uint32_t c = DWT->CYCCNT - c0;
      if (c > loop_cycles_max) loop_cycles_max = c;
    }
    if (now - t_print >= PRINT_PERIOD_MS) {
      t_print += PRINT_PERIOD_MS;
      /* blocking UART (~2.3 ms/line) delays the next control step: print only while disarmed */
      if (bal_arm == 0) {
        uint32_t c0 = DWT->CYCCNT;
        if (mpu_read_status == HAL_OK)
          printf("%d,%d,%d,%ld,%ld\r\n", (int)(pitch * 100), (int)(acc_pitch_deg * 100), (int)(rate_dps * 100),
                 (long)enc_left.pos, (long)enc_right.pos);
        else
          printf("# I2C read error\r\n");
        uint32_t c = DWT->CYCCNT - c0;
        if (c > print_cycles_max) print_cycles_max = c;
      }
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 3599;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 3599;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* USART1 RX (not enabled in CubeMX, so no generated handler): one byte per interrupt into
   cmd_rx. Reading SR then DR also clears an overrun. A full ring drops the new byte (rx_drop)
   and the line it belonged to is rejected by the parser (cmd_bad), never spliced. A byte with
   a framing, noise or overrun error is stored as 0, so its line is rejected too. */
void USART1_IRQHandler(void)
{
  uint32_t sr = USART1->SR;
  uint8_t d = (uint8_t)USART1->DR;
  int err = (sr & (USART_SR_FE | USART_SR_NE | USART_SR_ORE)) != 0;  /* ORE: a byte was lost */
  if ((sr & USART_SR_RXNE) && !cmd_rx_put(&cmd_rx, d, err)) rx_drop++;
}

/* printf -> USART1 (PB6 TX). Called by _write() in syscalls.c. */
int __io_putchar(int ch)
{
  uint8_t c = (uint8_t)ch;
  HAL_UART_Transmit(&huart1, &c, 1, HAL_MAX_DELAY);
  return ch;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
