#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

typedef struct {
  TIM_HandleTypeDef *htim;  /* timer in Encoder Mode TI1 and TI2 (x4 counting) */
  int8_t sign;              /* +1 or -1 so that wheel forward = positive */
  uint16_t last_cnt;
  int16_t delta;            /* counts in the last update period */
  int32_t pos;              /* total counts since start */
} encoder_t;

HAL_StatusTypeDef encoder_start(encoder_t *e);
/* Call at a fixed period; the 16-bit counter must not move more than 32767 counts between calls. */
int16_t encoder_update(encoder_t *e);

#endif
