#include "balance.h"
#include <math.h>


static float absf(float x) { return x < 0 ? -x : x; }
static float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

static int32_t trip(bal_t *b, bal_trip_t cause)
{
  b->state = BAL_TRIPPED;
  b->trip_cause = cause;
  b->duty = 0;
  b->v_ref = 0;
  return 0;
}

static void reset_speed_loop(bal_t *b)
{
  b->trip_cause = BAL_TRIP_NONE;
  b->stall_count = 0;
  b->speed = 0;
  b->travel = 0;
  b->sp_off_deg = 0;
  b->v_ref = 0;                        /* a held button never makes the car lunge at arming */
}

void balance_turn(int32_t duty, int32_t turn_cmd, int32_t duty_limit, int32_t *left, int32_t *right)
{
  int32_t room = duty_limit - (duty < 0 ? -duty : duty);
  if (room < 0) room = 0;
  int32_t turn = turn_cmd > room ? room : (turn_cmd < -room ? -room : turn_cmd);
  *left = duty + turn;
  *right = duty - turn;
}

int32_t balance_step(bal_t *b, const bal_params_t *p, float pitch_deg, float rate_dps,
                     int32_t wheel_counts, int32_t wheel_delta, int arm_request, int sensor_ok,
                     float v_target)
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
  if (!sensor_ok) return trip(b, BAL_TRIP_SENSOR);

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

  if (absf(e0) > p->trip_deg) return trip(b, BAL_TRIP_ANGLE);

  /* speed target ramp, same rate up and down */
  b->v_ref += clampf(v_target - b->v_ref, p->v_slew * BAL_DT_S);

  /* speed loop: faster than v_ref -> lower the setpoint (lean back) to brake */
  float v = 0.5f * (float)wheel_delta / BAL_DT_S;
  b->speed += p->speed_alpha * (v - b->speed);
  float ev = b->speed - b->v_ref;
  if (b->v_ref != 0.0f) {
    /* driving: speed term only. Integrating against a moving reference wound up to the clamp
       when the car was held back (ST-Link cable, 2026-12-23 drive1200 log): buttons then did
       nothing and a release could lunge ~33 cm. Position hold restarts where v_ref reaches 0. */
    b->travel = 0;
  } else if (p->ki != 0.0f) {          /* anti-windup: integral alone never exceeds the limit */
    b->travel += ev * BAL_DT_S;
    b->travel = clampf(b->travel, p->sp_lim_deg / absf(p->ki));
  }
  b->sp_off_deg = clampf(-(p->kv * ev + p->ki * b->travel), p->sp_lim_deg);
  b->err_deg = e0 - b->sp_off_deg;

  /* falling forward (err > 0, rate > 0) -> drive forward to get the wheels under the car */
  float u = p->kp * b->err_deg + p->kd * b->rate_f;
  u += p->kff * b->speed;              /* the motor needs ~0.77 duty per counts/s just to hold its speed */
  if (!isfinite(u)) return trip(b, BAL_TRIP_NAN);  /* bad param (NaN/Inf over SWD): casting it to int is undefined */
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
    if (++b->stall_count >= p->stall_steps) return trip(b, BAL_TRIP_STALL);
  } else {
    b->stall_count = 0;
  }

  b->duty = duty;
  return duty;
}
