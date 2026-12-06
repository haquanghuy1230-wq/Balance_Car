#ifndef MPU6050_H
#define MPU6050_H

#include "main.h"

#define MPU6050_ADDR      (0x68 << 1)  /* AD0 = GND */
#define MPU6050_WHO_AM_I  0x68

typedef struct {
  int16_t ax, ay, az;  /* raw, +-2 g -> 16384 LSB/g */
  int16_t temp;        /* raw, T(C) = temp / 340 + 36.53 */
  int16_t gx, gy, gz;  /* raw, +-500 deg/s -> 65.5 LSB/(deg/s) */
} mpu6050_raw_t;

/* Wakes the sensor and sets +-2 g, +-500 deg/s, DLPF 44 Hz, 200 Hz sample rate.
   who_am_i receives the ID register even if it is not 0x68 (clone chips). */
HAL_StatusTypeDef mpu6050_init(I2C_HandleTypeDef *hi2c, uint8_t *who_am_i);
HAL_StatusTypeDef mpu6050_read(I2C_HandleTypeDef *hi2c, mpu6050_raw_t *out);

/* Averages n gyro samples (one per period_ms) into bias[0..2] = gx, gy, gz raw.
   The sensor must stay still for n * period_ms. */
HAL_StatusTypeDef mpu6050_gyro_bias(I2C_HandleTypeDef *hi2c, uint16_t n, uint32_t period_ms, float bias[3]);

#endif
