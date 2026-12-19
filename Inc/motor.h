#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

/* Hard duty limit (Counter Period 3599 = 100 %). 2160 = 60 %: at 40 % the ground runs
   saturated on every swing (2026-11-29). shortcut: fixed cap, revisit after the fuse is fitted. */
#define MOTOR_DUTY_MAX 2160

/* DRV8871 slow decay (brake during PWM off-time, more torque at low duty):
   duty > 0: IN1 = 1, IN2 = PWM low for duty  -> one way
   duty < 0: IN2 = 1, IN1 = PWM low for |duty| -> other way
   duty = 0: IN1 = IN2 = 0 -> coast (same as after reset). */
typedef struct {
  TIM_HandleTypeDef *htim;
  uint32_t ch_in1, ch_in2;
  int8_t sign;              /* +1 or -1 so that positive duty = wheel forward */
} motor_t;

HAL_StatusTypeDef motor_start(motor_t *m);  /* starts PWM with 0 % duty (coast) */
int32_t motor_set(motor_t *m, int32_t duty); /* clamped to +-MOTOR_DUTY_MAX, returns the duty applied */

#endif
