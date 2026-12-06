#include "mpu6050.h"

#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

#define I2C_TIMEOUT_MS    10

static HAL_StatusTypeDef write_reg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t val)
{
  return HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef mpu6050_init(I2C_HandleTypeDef *hi2c, uint8_t *who_am_i)
{
  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
                                          who_am_i, 1, I2C_TIMEOUT_MS);
  if (st != HAL_OK) return st;

  if ((st = write_reg(hi2c, REG_PWR_MGMT_1, 0x80)) != HAL_OK) return st;  /* device reset */
  HAL_Delay(100);

  const uint8_t cfg[][2] = {
    { REG_PWR_MGMT_1,   0x01 },  /* wake, clock = PLL gyro X */
    { REG_CONFIG,       0x03 },  /* DLPF: accel 44 Hz, gyro 42 Hz -> gyro rate 1 kHz */
    { REG_SMPLRT_DIV,   0x04 },  /* 1 kHz / (1 + 4) = 200 Hz */
    { REG_GYRO_CONFIG,  0x08 },  /* +-500 deg/s */
    { REG_ACCEL_CONFIG, 0x00 },  /* +-2 g */
  };
  for (unsigned i = 0; i < sizeof cfg / sizeof cfg[0]; i++)
    if ((st = write_reg(hi2c, cfg[i][0], cfg[i][1])) != HAL_OK) return st;
  return HAL_OK;
}

HAL_StatusTypeDef mpu6050_read(I2C_HandleTypeDef *hi2c, mpu6050_raw_t *out)
{
  uint8_t b[14];
  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,
                                          b, sizeof b, I2C_TIMEOUT_MS);
  if (st != HAL_OK) return st;

  /* registers are big-endian: AX AY AZ TEMP GX GY GZ */
#define BE16(i) (int16_t)((b[i] << 8) | b[(i) + 1])
  out->ax = BE16(0);  out->ay = BE16(2);  out->az = BE16(4);
  out->temp = BE16(6);
  out->gx = BE16(8);  out->gy = BE16(10); out->gz = BE16(12);
#undef BE16
  return HAL_OK;
}

HAL_StatusTypeDef mpu6050_gyro_bias(I2C_HandleTypeDef *hi2c, uint16_t n, uint32_t period_ms, float bias[3])
{
  int32_t sum[3] = {0};
  mpu6050_raw_t s;
  for (uint16_t i = 0; i < n; i++) {
    HAL_StatusTypeDef st = mpu6050_read(hi2c, &s);
    if (st != HAL_OK) return st;
    sum[0] += s.gx; sum[1] += s.gy; sum[2] += s.gz;
    HAL_Delay(period_ms);
  }
  for (int k = 0; k < 3; k++) bias[k] = (float)sum[k] / n;
  return HAL_OK;
}
