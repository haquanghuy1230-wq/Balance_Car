#include "balance.h"
#include <math.h>


static float absf(float x) { return x < 0 ? -x : x; }
static float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

static void reset_speed_loop(bal_t *b)
{
  b->stall_count = 0;
  b->speed = 0;
  b->travel = 0;
  b->sp_off_deg = 0;
}

int32_t balance_step(bal_t *b, const bal_params_t *p, float pitch_deg, float rate_dps,
                     int32_t wheel_counts, int32_t wheel_delta, int arm_request, int sensor_ok)
{
  b->rate_f += p->rate_alpha * (rate_dps - b->rate_f);  /* runs while disarmed too, so it is settled at arming */
  float e0 = pitch_deg - p->setpoint_deg;  /* plain error, for arming and tripping */
  b->err_deg = e0;
  b->duty = 0;

  if (!arm_request) {                  /* user releases -> back to a clean DISARMED */
    b->state = BAL_DISARMED;
    reset_speed_loop(b);
    return 0;
  }
  if (!sensor_ok) {
    b->state = BAL_TRIPPED;
    return 0;
  }

  switch (b->state) {
  case BAL_DISARMED:
    if (absf(e0) < p->arm_window_deg) {
      b->state = BAL_ARMED;
      reset_speed_loop(b);
    }
    return 0;                          /* first armed output comes on the next step */
  case BAL_TRIPPED:
    return 0;                          /* stays tripped until arm_request goes to 0 */
  case BAL_ARMED:
    break;
  }

  if (absf(e0) > p->trip_deg) {
    b->state = BAL_TRIPPED;
    return 0;
  }

  /* speed loop: moving forward -> lower the setpoint (lean back) to brake */
  float v = 0.5f * (float)wheel_delta / BAL_DT_S;
  b->speed += p->speed_alpha * (v - b->speed);
  if (p->ki != 0.0f) {                 /* anti-windup: integral alone never exceeds the limit */
    b->travel += b->speed * BAL_DT_S;
    b->travel = clampf(b->travel, p->sp_lim_deg / absf(p->ki));
  }
  b->sp_off_deg = clampf(-(p->kv * b->speed + p->ki * b->travel), p->sp_lim_deg);
  b->err_deg = e0 - b->sp_off_deg;

  /* falling forward (err > 0, rate > 0) -> drive forward to get the wheels under the car */
  float u = p->kp * b->err_deg + p->kd * b->rate_f;
  u += p->kff * b->speed;              /* the motor needs ~0.77 duty per counts/s just to hold its speed */
  if (!isfinite(u)) {                  /* bad param (NaN/Inf over SWD): casting it to int is undefined */
    b->state = BAL_TRIPPED;
    return 0;
  }
  if (absf(u) >= 1.0f) {
    float db = (float)p->deadband;
    if (absf(u) < p->db_ramp) db *= absf(u) / p->db_ramp;  /* no +-deadband jump when u changes sign */
    u += u > 0 ? db : -db;
  }
  if (u >  (float)p->duty_limit) u =  (float)p->duty_limit;
  if (u < -(float)p->duty_limit) u = -(float)p->duty_limit;
  int32_t duty = (int32_t)u;

  /* high duty but the wheels hardly turn -> stalled (e.g. car leaning on something) */
  int32_t mag = duty < 0 ? -duty : duty;
  if (mag >= p->stall_duty && wheel_counts <= p->stall_counts) {
    if (++b->stall_count >= p->stall_steps) {
      b->state = BAL_TRIPPED;
      return 0;
    }
  } else {
    b->stall_count = 0;
  }

  b->duty = duty;
  return duty;
}
