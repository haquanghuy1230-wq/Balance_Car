#include "motor.h"

HAL_StatusTypeDef motor_start(motor_t *m)
{
  __HAL_TIM_SET_COMPARE(m->htim, m->ch_in1, 0);
  __HAL_TIM_SET_COMPARE(m->htim, m->ch_in2, 0);
  HAL_StatusTypeDef st = HAL_TIM_PWM_Start(m->htim, m->ch_in1);
  if (st != HAL_OK) return st;
  return HAL_TIM_PWM_Start(m->htim, m->ch_in2);
}

int32_t motor_set(motor_t *m, int32_t duty)
{
  duty *= m->sign;
  if (duty > MOTOR_DUTY_MAX) duty = MOTOR_DUTY_MAX;
  if (duty < -MOTOR_DUTY_MAX) duty = -MOTOR_DUTY_MAX;

  /* CCR > ARR keeps a PWM1 output high for the whole period */
  const uint32_t full = __HAL_TIM_GET_AUTORELOAD(m->htim) + 1;
  if (duty == 0) {
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_in1, 0);
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_in2, 0);
  } else if (duty > 0) {  /* drive while IN2 low, brake while IN2 high */
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_in1, full);
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_in2, full - (uint32_t)duty);
  } else {
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_in2, full);
    __HAL_TIM_SET_COMPARE(m->htim, m->ch_in1, full - (uint32_t)(-duty));
  }
  return duty * m->sign;  /* sign is +-1: back to the caller's direction */
}
