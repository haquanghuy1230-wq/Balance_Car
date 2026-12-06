#include "encoder.h"

HAL_StatusTypeDef encoder_start(encoder_t *e)
{
  e->last_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(e->htim);
  e->delta = 0;
  e->pos = 0;
  return HAL_TIM_Encoder_Start(e->htim, TIM_CHANNEL_ALL);
}

int16_t encoder_update(encoder_t *e)
{
  uint16_t cnt = (uint16_t)__HAL_TIM_GET_COUNTER(e->htim);
  /* int16_t wrap handles counter overflow 65535 <-> 0 in both directions */
  e->delta = (int16_t)(e->sign * (int16_t)(cnt - e->last_cnt));
  e->last_cnt = cnt;
  e->pos += e->delta;
  return e->delta;
}
