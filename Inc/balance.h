#ifndef BALANCE_H
#define BALANCE_H

#include <stdint.h>

/* Pure control logic (no HAL), so it can be unit-tested on a PC: see test/test_balance.c. */

typedef enum {
  BAL_DISARMED = 0,  /* motors coast; waits for an arm request with the car held upright */
  BAL_ARMED    = 1,  /* PD controller drives the motors */
  BAL_TRIPPED  = 2,  /* fell over, stalled or sensor error; motors coast until the arm request is cleared */
} bal_state_t;

typedef enum {           /* why the controller last went TRIPPED, cleared on disarm */
  BAL_TRIP_NONE   = 0,
  BAL_TRIP_ANGLE  = 1,   /* |pitch - setpoint| > trip_deg */
  BAL_TRIP_STALL  = 2,   /* high duty, wheels not turning */
  BAL_TRIP_SENSOR = 3,   /* sensor_ok == 0 */
  BAL_TRIP_NAN    = 4,   /* non-finite output (bad parameter) */
} bal_trip_t;

typedef struct {
  float kp;              /* duty per degree of error */
  float kd;              /* duty per deg/s of pitch rate */
  float setpoint_deg;    /* pitch at which the car balances (measured on the car) */
  float arm_window_deg;  /* arming only allowed when |pitch - setpoint| is below this */
  float trip_deg;        /* |pitch - setpoint| above this -> TRIPPED */
  int32_t duty_limit;    /* output clamp, also clamped again in motor_set() */
  int32_t deadband;      /* added to |duty| when non-zero, to get past motor static friction */
  int32_t stall_duty;    /* |duty| at or above this ...                                */
  int32_t stall_counts;  /* ... with at most this many encoder counts per step (both wheels) */
  int32_t stall_steps;   /* ... for this many consecutive steps -> TRIPPED (motor stalled) */
  /* speed loop (cascade): setpoint offset = -(kv * (speed - v_ref) + ki * travel), clamped to
     +-sp_lim_deg. Faster than v_ref -> target leans back -> the car brakes. travel integrates
     speed only while v_ref == 0 (position hold) and is held at 0 while driving. */
  float kv;              /* deg per (counts/s), speed = mean of both wheels, filtered */
  float ki;              /* deg per count of travel (0 = only hold speed at zero) */
  float sp_lim_deg;      /* max |setpoint offset| */
  float kff;             /* back-EMF feedforward: duty per (counts/s) of filtered wheel speed, 0 = off */
  float rate_alpha;      /* D-term low-pass per step, 1 = raw gyro (MPU DLPF still filters), 0.44 = 25 Hz */
  float speed_alpha;     /* wheel-speed low-pass per step, 0.2 = tau ~20 ms */
  float db_ramp;         /* soft deadband: below |u| = db_ramp add deadband * |u| / db_ramp, 0 = full step */
  float v_slew;          /* max change of v_ref, counts/s per s (both ways); 0 = v_ref stays 0 */
} bal_params_t;

typedef struct {
  bal_state_t state;
  bal_trip_t trip_cause;
  float err_deg;         /* pitch - (setpoint + sp_off) */
  int32_t duty;          /* last output, + = drive both wheels forward */
  int32_t stall_count;
  float speed;           /* filtered wheel speed, counts/s, + = forward */
  float travel;          /* integral of speed since v_ref last reached 0 (0 while driving), counts */
  float sp_off_deg;      /* setpoint offset from the speed loop */
  float rate_f;          /* pitch rate low-passed (~25 Hz) for the D term, deg/s */
  float v_ref;           /* speed target after the v_slew ramp, counts/s; 0 unless ARMED (last: keeps offsets) */
} bal_t;

/* One control step (BAL_DT_S). pitch: + = tilted forward; rate: + = pitching forward.
   wheel_counts: |left| + |right| encoder counts in the last step (stall check).
   wheel_delta: left + right signed counts in the last step, + = forward (speed loop).
   arm_request: 0/1 from the user; sensor_ok: 0 forces TRIPPED. Returns the duty to apply.
   v_target: wanted speed, counts/s, + = forward; v_ref ramps to it at v_slew while ARMED and
   restarts from 0 on arming, disarm and trip. Only the kv/ki loop uses v_ref (kff uses speed);
   while v_ref != 0 the ki integral is held at 0, so a blocked car cannot wind it up.
   Arming and tripping use the plain setpoint, the PD uses setpoint + sp_off. */
#define BAL_DT_S 0.005f
int32_t balance_step(bal_t *b, const bal_params_t *p, float pitch_deg, float rate_dps,
                     int32_t wheel_counts, int32_t wheel_delta, int arm_request, int sensor_ok,
                     float v_target);

/* Turning on top of the balance duty: left = duty + turn, right = duty - turn, + = forward.
   turn = turn_cmd clamped to duty_limit - |duty|, so the mean of both wheels (the balancing
   part) stays exactly duty and neither wheel exceeds duty_limit: balance has priority. */
void balance_turn(int32_t duty, int32_t turn_cmd, int32_t duty_limit, int32_t *left, int32_t *right);

#endif
