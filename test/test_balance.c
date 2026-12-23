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
  assert(balance_step(&b, &P, 10, 0, W, 0, 0, 1, 0) == 0 && b.state == BAL_DISARMED);

  /* arm request while tilted too far -> refuses to arm */
  assert(balance_step(&b, &P, 1 + 6, 0, W, 0, 1, 1, 0) == 0 && b.state == BAL_DISARMED);

  /* arm request near the setpoint -> arms, no output on the arming step */
  assert(balance_step(&b, &P, 1 + 2, 0, W, 0, 1, 1, 0) == 0 && b.state == BAL_ARMED);

  /* tilted forward -> positive duty: kp*2 + kd*0 = 200 */
  assert(balance_step(&b, &P, 1 + 2, 0, W, 0, 1, 1, 0) == 200);

  /* tilted back and falling back -> negative duty. D uses the filtered rate: first step
     0.44 * -10 = -4.4 -> 100*-3 + 2*-4.4 = -308.8; settles to -320 */
  assert(balance_step(&b, &P, 1 - 3, -10, W, 0, 1, 1, 0) == -308);
  for (int i = 0; i < 30; i++) balance_step(&b, &P, 1 - 3, -10, W, 0, 1, 1, 0);
  assert(balance_step(&b, &P, 1 - 3, -10, W, 0, 1, 1, 0) == -320);

  /* output clamped to the limit */
  assert(balance_step(&b, &P, 1 + 20, 0, W, 0, 1, 1, 0) == 720);
  assert(balance_step(&b, &P, 1 - 20, 0, W, 0, 1, 1, 0) == -720);

  /* past the trip angle -> TRIPPED, motors off, stays off even back upright */
  assert(balance_step(&b, &P, 1 + 26, 0, W, 0, 1, 1, 0) == 0 && b.state == BAL_TRIPPED);
  assert(b.trip_cause == BAL_TRIP_ANGLE);
  assert(balance_step(&b, &P, 1, 0, W, 0, 1, 1, 0) == 0 && b.state == BAL_TRIPPED);

  /* clearing the arm request resets to DISARMED; re-arm works */
  assert(balance_step(&b, &P, 1, 0, W, 0, 0, 1, 0) == 0 && b.state == BAL_DISARMED);
  assert(balance_step(&b, &P, 1, 0, W, 0, 1, 1, 0) == 0 && b.state == BAL_ARMED);
  assert(b.trip_cause == BAL_TRIP_NONE);  /* cleared on disarm */

  /* sensor failure while armed -> TRIPPED */
  assert(balance_step(&b, &P, 1, 0, W, 0, 1, 0, 0) == 0 && b.state == BAL_TRIPPED);
  assert(b.trip_cause == BAL_TRIP_SENSOR);

  /* deadband: added in the direction of the output, zero stays zero */
  bal_params_t D = P; D.deadband = 100;
  bal_t c = { .state = BAL_ARMED };
  assert(balance_step(&c, &D, 1 + 0.5f, 0, W, 0, 1, 1, 0) == 150);   /* 50 + 100 */
  assert(balance_step(&c, &D, 1 - 0.5f, 0, W, 0, 1, 1, 0) == -150);
  assert(balance_step(&c, &D, 1, 0, W, 0, 1, 1, 0) == 0);
  assert(balance_step(&c, &D, 1 + 7, 0, W, 0, 1, 1, 0) == 720);       /* 800 clamped, not 900 */
  /* soft deadband: below |u| = db_ramp only a proportional share is added, no +-100 jump at 0 */
  D.db_ramp = 20;
  assert(balance_step(&c, &D, 1 + 0.1f, 0, W, 0, 1, 1, 0) == 60);    /* 10 + 100 * 10/20 */
  assert(balance_step(&c, &D, 1 - 0.1f, 0, W, 0, 1, 1, 0) == -60);
  assert(balance_step(&c, &D, 1 + 0.5f, 0, W, 0, 1, 1, 0) == 150);   /* above the ramp: full deadband */
  assert(balance_step(&c, &D, 1, 0, W, 0, 1, 1, 0) == 0);

  /* stall: high duty with wheels not turning for stall_steps steps -> TRIPPED */
  bal_t s = { .state = BAL_ARMED };
  assert(balance_step(&s, &P, 1 + 10, 0, 0, 0, 1, 1, 0) == 720 && s.stall_count == 1);
  assert(balance_step(&s, &P, 1 + 10, 0, 1, 0, 1, 1, 0) == 720 && s.stall_count == 2);
  assert(balance_step(&s, &P, 1 + 10, 0, 0, 0, 1, 1, 0) == 0 && s.state == BAL_TRIPPED);
  assert(s.trip_cause == BAL_TRIP_STALL);
  /* wheels turning, or low duty, resets the stall counter */
  bal_t s2 = { .state = BAL_ARMED };
  balance_step(&s2, &P, 1 + 10, 0, 0, 0, 1, 1, 0);
  balance_step(&s2, &P, 1 + 10, 0, W, 0, 1, 1, 0);
  assert(s2.stall_count == 0);
  balance_step(&s2, &P, 1 + 10, 0, 0, 0, 1, 1, 0);
  balance_step(&s2, &P, 1 + 1, 0, 0, 0, 1, 1, 0);   /* duty 100 < stall_duty */
  assert(s2.stall_count == 0 && s2.state == BAL_ARMED);

  /* speed loop: driving forward lowers the setpoint (offset < 0) -> more forward duty to
     get under the car and lean it back; offset clamped to sp_lim_deg */
  bal_params_t V = P; V.kv = 0.002f;
  bal_t v = { .state = BAL_ARMED };
  for (int i = 0; i < 200; i++) balance_step(&v, &V, 1, 0, W, 10, 1, 1, 0);  /* 1000 counts/s */
  assert(v.speed > 990 && v.speed < 1001);
  assert(v.sp_off_deg < -1.98f && v.sp_off_deg > -2.01f);
  assert(balance_step(&v, &V, 1, 0, W, 10, 1, 1, 0) == 199);   /* 100 * (0 - -2) */
  for (int i = 0; i < 200; i++) balance_step(&v, &V, 1, 0, W, 40, 1, 1, 0);  /* 4000 counts/s */
  assert(v.sp_off_deg == -3.0f);
  /* trip still uses the plain setpoint: 24 deg error is not a trip even with the offset */
  assert(balance_step(&v, &V, 1 + 24, 0, W, 40, 1, 1, 0) == 720 && v.state == BAL_ARMED);
  /* disarm clears the speed loop */
  balance_step(&v, &V, 1, 0, W, 0, 0, 1, 0);
  assert(v.speed == 0 && v.sp_off_deg == 0);
  /* integral term: travel builds up, clamped so ki * travel <= sp_lim */
  bal_params_t I = P; I.ki = 0.001f;
  bal_t q = { .state = BAL_ARMED };
  for (int i = 0; i < 2000; i++) balance_step(&q, &I, 1, 0, W, 10, 1, 1, 0);
  assert(q.travel <= 3000.5f && q.sp_off_deg == -3.0f);

  /* back-EMF feedforward: duty += kff * speed, in the direction of travel */
  bal_params_t F = P; F.kff = 0.5f;
  bal_t f = { .state = BAL_ARMED };
  for (int i = 0; i < 200; i++) balance_step(&f, &F, 1, 0, W, -4, 1, 1, 0);  /* -400 counts/s */
  assert(f.speed < -398 && f.speed > -401);
  int32_t df = balance_step(&f, &F, 1, 0, W, -4, 1, 1, 0);
  assert(df <= -199 && df >= -200);

  /* non-finite output (e.g. a garbage float written over SWD) -> trip, never cast NaN to int */
  bal_params_t N = P; N.kd = NAN;
  bal_t n = { .state = BAL_ARMED };
  assert(balance_step(&n, &N, 1, 0, W, 0, 1, 1, 0) == 0 && n.state == BAL_TRIPPED);
  assert(n.trip_cause == BAL_TRIP_NAN);
  N = P; N.kp = INFINITY;
  n = (bal_t){ .state = BAL_ARMED };
  assert(balance_step(&n, &N, 2, 0, W, 0, 1, 1, 0) == 0 && n.state == BAL_TRIPPED);

  /* speed target (v_target != 0). v_target = 0 everywhere above = the old behaviour. */
  bal_params_t R = P; R.v_slew = 1600;            /* 8 counts/s per step */
  bal_t r = { .state = BAL_ARMED };
  balance_step(&r, &R, 1, 0, W, 0, 1, 1, 800);
  assert(fabsf(r.v_ref - 8) < 0.01f);
  for (int i = 1; i < 50; i++) balance_step(&r, &R, 1, 0, W, 0, 1, 1, 800);
  assert(fabsf(r.v_ref - 400) < 0.1f);            /* 0.25 s */
  for (int i = 0; i < 60; i++) balance_step(&r, &R, 1, 0, W, 0, 1, 1, 800);
  assert(r.v_ref == 800);                         /* reached, no overshoot */
  for (int i = 0; i < 50; i++) balance_step(&r, &R, 1, 0, W, 0, 1, 1, 0);
  assert(fabsf(r.v_ref - 400) < 0.1f);            /* released: ramps down at the same rate */
  for (int i = 0; i < 60; i++) balance_step(&r, &R, 1, 0, W, 0, 1, 1, 0);
  assert(r.v_ref == 0);
  for (int i = 0; i < 100; i++) balance_step(&r, &R, 1, 0, W, 0, 1, 1, -800);
  assert(fabsf(r.v_ref + 800) < 0.1f);            /* backwards too */
  /* disarm, re-arm and trip all restart v_ref from 0, even with the button still held */
  balance_step(&r, &R, 1, 0, W, 0, 0, 1, -800);
  assert(r.v_ref == 0 && r.state == BAL_DISARMED);
  balance_step(&r, &R, 1, 0, W, 0, 1, 1, -800);   /* arming step */
  assert(r.v_ref == 0 && r.state == BAL_ARMED);
  balance_step(&r, &R, 1, 0, W, 0, 1, 1, -800);
  assert(fabsf(r.v_ref + 8) < 0.01f);
  for (int i = 0; i < 20; i++) balance_step(&r, &R, 1, 0, W, 0, 1, 1, -800);
  balance_step(&r, &R, 1 + 26, 0, W, 0, 1, 1, -800);
  assert(r.state == BAL_TRIPPED && r.v_ref == 0);

  /* v_ref goes into kv/ki only: sp_off = -kv*(speed - v_ref), kff still uses the real speed */
  bal_params_t K = P; K.kv = 0.002f; K.kff = 0.5f; K.v_slew = 1600;
  bal_t k = { .state = BAL_ARMED };
  for (int i = 0; i < 200; i++) balance_step(&k, &K, 1, 0, W, 4, 1, 1, 800);  /* 400 counts/s */
  assert(k.v_ref == 800 && fabsf(k.speed - 400) < 1);
  int32_t dk = balance_step(&k, &K, 1, 0, W, 4, 1, 1, 800);
  float sp = -0.002f * (k.speed - 800);           /* +0.8 deg: too slow -> lean forward */
  assert(fabsf(k.sp_off_deg - sp) < 1e-4f);
  float want = 100 * (0 - sp) + 0.5f * k.speed;   /* -80 + 200 = 120 */
  assert(dk >= (int32_t)want - 1 && dk <= (int32_t)want + 1);

  /* driving with the wheels held still (car blocked): nothing winds up, and releasing the
     button does not make the car lunge to catch up */
  bal_params_t T = P; T.kv = 0.002f; T.ki = 0.001f; T.v_slew = 1600;
  bal_t tr = { .state = BAL_ARMED };
  for (int i = 0; i < 1000; i++) balance_step(&tr, &T, 1, 0, W, 0, 1, 1, 800);  /* 5 s, speed 0 */
  assert(tr.travel == 0);
  assert(fabsf(tr.sp_off_deg - 1.6f) < 1e-3f);  /* only kv * (0 - 800): lean forward 1.6 deg */
  for (int i = 0; i < 200; i++) balance_step(&tr, &T, 1, 0, W, 0, 1, 1, 0);     /* released */
  assert(tr.v_ref == 0 && tr.travel == 0 && tr.sp_off_deg == 0);
  /* stopped: position hold integrates the speed again */
  for (int i = 0; i < 100; i++) balance_step(&tr, &T, 1, 0, W, 4, 1, 1, 0);     /* 400 counts/s */
  assert(tr.travel > 150 && tr.travel < 200);     /* ~0.5 s * 400, less the filter lag */
  balance_step(&tr, &T, 1, 0, W, 4, 1, 1, 800);    /* a new command drops the old hold point */
  assert(tr.travel == 0);

  /* turning: balance has priority, the wheel mean stays duty, no wheel exceeds duty_limit */
  int32_t L, Rw;
  balance_turn(0, 300, 2520, &L, &Rw);       assert(L == 300 && Rw == -300);
  balance_turn(1000, -300, 2520, &L, &Rw);   assert(L == 700 && Rw == 1300);
  balance_turn(2400, 300, 2520, &L, &Rw);    assert(L == 2520 && Rw == 2280);   /* turn cut to 120 */
  balance_turn(-2400, 300, 2520, &L, &Rw);   assert(L == -2280 && Rw == -2520);
  balance_turn(2400, -300, 2520, &L, &Rw);   assert(L == 2280 && Rw == 2520);
  balance_turn(2520, 300, 2520, &L, &Rw);    assert(L == 2520 && Rw == 2520);   /* no room: no turn */
  balance_turn(-2520, -300, 2520, &L, &Rw);  assert(L == -2520 && Rw == -2520);
  balance_turn(3000, 300, 2520, &L, &Rw);    assert(L == 3000 && Rw == 3000);   /* duty over the limit: no turn added */
  for (int32_t d = -2520; d <= 2520; d += 40)
    for (int32_t t = -300; t <= 300; t += 150) {
      balance_turn(d, t, 2520, &L, &Rw);
      assert(L + Rw == 2 * d && L <= 2520 && L >= -2520 && Rw <= 2520 && Rw >= -2520);
    }

  printf("test_balance: all checks passed\n");
  return 0;
}
