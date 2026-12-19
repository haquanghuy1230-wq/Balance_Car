/* Host test for the balance controller logic. Build and run on the PC:
     gcc -std=c11 -Wall -I Inc test/test_balance.c Src/balance.c -o build/test_balance && build/test_balance */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "balance.h"

static const bal_params_t P = { .kp = 100, .kd = 2, .setpoint_deg = 1.0f,
                                .arm_window_deg = 5, .trip_deg = 25, .duty_limit = 720,
                                .deadband = 0, .stall_duty = 700, .stall_counts = 1, .stall_steps = 3,
                                .kv = 0, .ki = 0, .sp_lim_deg = 3,
                                .rate_alpha = 0.44f, .speed_alpha = 0.2f };

int main(void)
{
  bal_t b = { .state = BAL_DISARMED };
  const int W = 10;  /* wheels turning */

  /* no arm request -> never drives */
  assert(balance_step(&b, &P, 10, 0, W, 0, 0, 1) == 0 && b.state == BAL_DISARMED);

  /* arm request while tilted too far -> refuses to arm */
  assert(balance_step(&b, &P, 1 + 6, 0, W, 0, 1, 1) == 0 && b.state == BAL_DISARMED);

  /* arm request near the setpoint -> arms, no output on the arming step */
  assert(balance_step(&b, &P, 1 + 2, 0, W, 0, 1, 1) == 0 && b.state == BAL_ARMED);

  /* tilted forward -> positive duty: kp*2 + kd*0 = 200 */
  assert(balance_step(&b, &P, 1 + 2, 0, W, 0, 1, 1) == 200);

  /* tilted back and falling back -> negative duty. D uses the filtered rate: first step
     0.44 * -10 = -4.4 -> 100*-3 + 2*-4.4 = -308.8; settles to -320 */
  assert(balance_step(&b, &P, 1 - 3, -10, W, 0, 1, 1) == -308);
  for (int i = 0; i < 30; i++) balance_step(&b, &P, 1 - 3, -10, W, 0, 1, 1);
  assert(balance_step(&b, &P, 1 - 3, -10, W, 0, 1, 1) == -320);

  /* output clamped to the limit */
  assert(balance_step(&b, &P, 1 + 20, 0, W, 0, 1, 1) == 720);
  assert(balance_step(&b, &P, 1 - 20, 0, W, 0, 1, 1) == -720);

  /* past the trip angle -> TRIPPED, motors off, stays off even back upright */
  assert(balance_step(&b, &P, 1 + 26, 0, W, 0, 1, 1) == 0 && b.state == BAL_TRIPPED);
  assert(b.trip_cause == BAL_TRIP_ANGLE);
  assert(balance_step(&b, &P, 1, 0, W, 0, 1, 1) == 0 && b.state == BAL_TRIPPED);

  /* clearing the arm request resets to DISARMED; re-arm works */
  assert(balance_step(&b, &P, 1, 0, W, 0, 0, 1) == 0 && b.state == BAL_DISARMED);
  assert(balance_step(&b, &P, 1, 0, W, 0, 1, 1) == 0 && b.state == BAL_ARMED);
  assert(b.trip_cause == BAL_TRIP_NONE);  /* cleared on disarm */

  /* sensor failure while armed -> TRIPPED */
  assert(balance_step(&b, &P, 1, 0, W, 0, 1, 0) == 0 && b.state == BAL_TRIPPED);
  assert(b.trip_cause == BAL_TRIP_SENSOR);

  /* deadband: added in the direction of the output, zero stays zero */
  bal_params_t D = P; D.deadband = 100;
  bal_t c = { .state = BAL_ARMED };
  assert(balance_step(&c, &D, 1 + 0.5f, 0, W, 0, 1, 1) == 150);   /* 50 + 100 */
  assert(balance_step(&c, &D, 1 - 0.5f, 0, W, 0, 1, 1) == -150);
  assert(balance_step(&c, &D, 1, 0, W, 0, 1, 1) == 0);
  assert(balance_step(&c, &D, 1 + 7, 0, W, 0, 1, 1) == 720);       /* 800 clamped, not 900 */
  /* soft deadband: below |u| = db_ramp only a proportional share is added, no +-100 jump at 0 */
  D.db_ramp = 20;
  assert(balance_step(&c, &D, 1 + 0.1f, 0, W, 0, 1, 1) == 60);    /* 10 + 100 * 10/20 */
  assert(balance_step(&c, &D, 1 - 0.1f, 0, W, 0, 1, 1) == -60);
  assert(balance_step(&c, &D, 1 + 0.5f, 0, W, 0, 1, 1) == 150);   /* above the ramp: full deadband */
  assert(balance_step(&c, &D, 1, 0, W, 0, 1, 1) == 0);

  /* stall: high duty with wheels not turning for stall_steps steps -> TRIPPED */
  bal_t s = { .state = BAL_ARMED };
  assert(balance_step(&s, &P, 1 + 10, 0, 0, 0, 1, 1) == 720 && s.stall_count == 1);
  assert(balance_step(&s, &P, 1 + 10, 0, 1, 0, 1, 1) == 720 && s.stall_count == 2);
  assert(balance_step(&s, &P, 1 + 10, 0, 0, 0, 1, 1) == 0 && s.state == BAL_TRIPPED);
  assert(s.trip_cause == BAL_TRIP_STALL);
  /* wheels turning, or low duty, resets the stall counter */
  bal_t s2 = { .state = BAL_ARMED };
  balance_step(&s2, &P, 1 + 10, 0, 0, 0, 1, 1);
  balance_step(&s2, &P, 1 + 10, 0, W, 0, 1, 1);
  assert(s2.stall_count == 0);
  balance_step(&s2, &P, 1 + 10, 0, 0, 0, 1, 1);
  balance_step(&s2, &P, 1 + 1, 0, 0, 0, 1, 1);   /* duty 100 < stall_duty */
  assert(s2.stall_count == 0 && s2.state == BAL_ARMED);

  /* speed loop: driving forward lowers the setpoint (offset < 0) -> more forward duty to
     get under the car and lean it back; offset clamped to sp_lim_deg */
  bal_params_t V = P; V.kv = 0.002f;
  bal_t v = { .state = BAL_ARMED };
  for (int i = 0; i < 200; i++) balance_step(&v, &V, 1, 0, W, 10, 1, 1);  /* 1000 counts/s */
  assert(v.speed > 990 && v.speed < 1001);
  assert(v.sp_off_deg < -1.98f && v.sp_off_deg > -2.01f);
  assert(balance_step(&v, &V, 1, 0, W, 10, 1, 1) == 199);   /* 100 * (0 - -2) */
  for (int i = 0; i < 200; i++) balance_step(&v, &V, 1, 0, W, 40, 1, 1);  /* 4000 counts/s */
  assert(v.sp_off_deg == -3.0f);
  /* trip still uses the plain setpoint: 24 deg error is not a trip even with the offset */
  assert(balance_step(&v, &V, 1 + 24, 0, W, 40, 1, 1) == 720 && v.state == BAL_ARMED);
  /* disarm clears the speed loop */
  balance_step(&v, &V, 1, 0, W, 0, 0, 1);
  assert(v.speed == 0 && v.sp_off_deg == 0);
  /* integral term: travel builds up, clamped so ki * travel <= sp_lim */
  bal_params_t I = P; I.ki = 0.001f;
  bal_t q = { .state = BAL_ARMED };
  for (int i = 0; i < 2000; i++) balance_step(&q, &I, 1, 0, W, 10, 1, 1);
  assert(q.travel <= 3000.5f && q.sp_off_deg == -3.0f);

  /* back-EMF feedforward: duty += kff * speed, in the direction of travel */
  bal_params_t F = P; F.kff = 0.5f;
  bal_t f = { .state = BAL_ARMED };
  for (int i = 0; i < 200; i++) balance_step(&f, &F, 1, 0, W, -4, 1, 1);  /* -400 counts/s */
  assert(f.speed < -398 && f.speed > -401);
  int32_t df = balance_step(&f, &F, 1, 0, W, -4, 1, 1);
  assert(df <= -199 && df >= -200);

  /* non-finite output (e.g. a garbage float written over SWD) -> trip, never cast NaN to int */
  bal_params_t N = P; N.kd = NAN;
  bal_t n = { .state = BAL_ARMED };
  assert(balance_step(&n, &N, 1, 0, W, 0, 1, 1) == 0 && n.state == BAL_TRIPPED);
  assert(n.trip_cause == BAL_TRIP_NAN);
  N = P; N.kp = INFINITY;
  n = (bal_t){ .state = BAL_ARMED };
  assert(balance_step(&n, &N, 2, 0, W, 0, 1, 1) == 0 && n.state == BAL_TRIPPED);

  printf("test_balance: all checks passed\n");
  return 0;
}
