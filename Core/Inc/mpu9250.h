#ifndef INC_MPU9250_H_
#define INC_MPU9250_H_

#include <stdint.h>
#include "stm32f4xx_hal.h"

/* MPU-9250 7-bit adresi (0x68), HAL icin 1 bit sola kaydirilir */
#define MPU9250_I2C_ADDR          (0x68U << 1U)
#define MPU9250_I2C_TIMEOUT_MS    (5U)

/* Desteklenen WHO_AM_I kimlikleri (Orijinal MPU9250 ve yaygin GY-91 klonlari) */
#define MPU9250_WHO_AM_I_VAL      (0x71U)
#define MPU9255_WHO_AM_I_VAL      (0x73U)
#define MPU6500_WHO_AM_I_VAL      (0x70U)

typedef enum
{
  MPU9250_OK = 0,
  MPU9250_ERR_I2C,
  MPU9250_ERR_ID,
  MPU9250_ERR_CORRUPT
} MPU9250_Status_t;

typedef struct
{
  I2C_HandleTypeDef *hi2c;
  uint8_t who_am_i;

  int16_t raw_ax, raw_ay, raw_az;
  int16_t raw_gx, raw_gy, raw_gz;

  float gx_bias, gy_bias, gz_bias;

  float ax_g, ay_g, az_g;
  float gx_dps, gy_dps, gz_dps;
} MPU9250_t;

MPU9250_Status_t MPU9250_Init(MPU9250_t *dev, I2C_HandleTypeDef *hi2c);
MPU9250_Status_t MPU9250_CalibrateGyro(MPU9250_t *dev, uint16_t samples);
MPU9250_Status_t MPU9250_ReadAll(MPU9250_t *dev);
void MPU9250_I2C3_BusRecovery(I2C_HandleTypeDef *hi2c);

#endif /* INC_MPU9250_H_ */
