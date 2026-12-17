#include "mpu9250.h"

/* MPU-9250 Register Adresleri */
#define REG_SMPLRT_DIV      (0x19U)
#define REG_CONFIG          (0x1AU)
#define REG_GYRO_CONFIG     (0x1BU)
#define REG_ACCEL_CONFIG    (0x1CU)
#define REG_ACCEL_CONFIG2   (0x1DU)
#define REG_ACCEL_XOUT_H    (0x3BU)
#define REG_PWR_MGMT_1      (0x6BU)
#define REG_WHO_AM_I        (0x75U)

/* +/-16g (0x18U) modunda 6-nokta ham kalibrasyon sabitleri */
#define RAW_AX_OFF    (13540.0f)
#define RAW_AY_OFF    (-1210.0f)
#define RAW_AZ_OFF    (-2048.0f)

#define RAW_AX_SCL    (2048.0f)
#define RAW_AY_SCL    (2048.0f)
#define RAW_AZ_SCL    (2048.0f)
/* Olcekleme Sabitleri: +/-16g ve +/-500 deg/s */
#define GYRO_LSB_PER_DPS    (65.5f)

/* I2C Bus Recovery icin kisa, bloklamayan yerel gecikme (~15-60 us) */
static void mpu9250_recovery_delay(void)
{
  volatile uint32_t count = 600U;
  while (count > 0U)
  {
    count--;
  }
}

static MPU9250_Status_t mpu9250_write_reg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t val)
{
  if (HAL_I2C_Mem_Write(hi2c, MPU9250_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                        &val, 1U, MPU9250_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return MPU9250_ERR_I2C;
  }
  return MPU9250_OK;
}

MPU9250_Status_t MPU9250_Init(MPU9250_t *dev, I2C_HandleTypeDef *hi2c)
{
	dev->gx_bias = 0.0f; dev->gy_bias = 0.0f; dev->gz_bias = 0.0f;
	if ((dev == NULL) || (hi2c == NULL))
  {
    return MPU9250_ERR_I2C;
  }

  dev->hi2c = hi2c;
  dev->who_am_i = 0U;

  /* 1. Sensor kimligini (WHO_AM_I) oku */
  if (HAL_I2C_Mem_Read(hi2c, MPU9250_I2C_ADDR, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
                       &dev->who_am_i, 1U, MPU9250_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return MPU9250_ERR_I2C;
  }

  if ((dev->who_am_i != MPU9250_WHO_AM_I_VAL) &&
      (dev->who_am_i != MPU9255_WHO_AM_I_VAL) &&
      (dev->who_am_i != MPU6500_WHO_AM_I_VAL))
  {
    return MPU9250_ERR_ID;
  }

  /* 2. Uyku modundan cikar ve en kararli PLL saat kaynagini sec */
  if (mpu9250_write_reg(hi2c, REG_PWR_MGMT_1, 0x01U) != MPU9250_OK)
  {
    return MPU9250_ERR_I2C;
  }
  HAL_Delay(10);

  /* 3. Ic ornekleme hizi: 1 kHz / (1 + 9) = 100 Hz */
  if (mpu9250_write_reg(hi2c, REG_SMPLRT_DIV, 0x09U) != MPU9250_OK)
  {
    return MPU9250_ERR_I2C;
  }

  /* 4. Jiroskop DLPF: ~41 Hz bant genisligi (100 Hz ornekleme icin Nyquist uyumlu) */
  if (mpu9250_write_reg(hi2c, REG_CONFIG, 0x03U) != MPU9250_OK)
  {
    return MPU9250_ERR_I2C;
  }

  /* 5. Jiroskop araligi: +/-500 deg/s (FS_SEL = 1) */
  if (mpu9250_write_reg(hi2c, REG_GYRO_CONFIG, 0x08U) != MPU9250_OK)
  {
    return MPU9250_ERR_I2C;
  }

  /* 6. Ivmeolcer araligi: +/-4g (AFS_SEL = 1) */
  if (mpu9250_write_reg(hi2c, REG_ACCEL_CONFIG, 0x18U) != MPU9250_OK)
  {
    return MPU9250_ERR_I2C;
  }

  /* 7. Ivmeolcer DLPF: ~41 Hz bant genisligi */
  if (mpu9250_write_reg(hi2c, REG_ACCEL_CONFIG2, 0x03U) != MPU9250_OK)
  {
    return MPU9250_ERR_I2C;
  }

  return MPU9250_OK;
}

MPU9250_Status_t MPU9250_ReadAll(MPU9250_t *dev)
{
  uint8_t raw[14];

  if ((dev == NULL) || (dev->hi2c == NULL))
  {
    return MPU9250_ERR_I2C;
  }

  /* 14 bayti tek atomik burst okuma ile cek (ACCEL + TEMP + GYRO) */
  if (HAL_I2C_Mem_Read(dev->hi2c, MPU9250_I2C_ADDR, REG_ACCEL_XOUT_H,
                       I2C_MEMADD_SIZE_8BIT, raw, sizeof(raw),
                       MPU9250_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return MPU9250_ERR_I2C;
  }

  dev->raw_ax = (int16_t)(((uint16_t)raw[0]  << 8U) | (uint16_t)raw[1]);
  dev->raw_ay = (int16_t)(((uint16_t)raw[2]  << 8U) | (uint16_t)raw[3]);
  dev->raw_az = (int16_t)(((uint16_t)raw[4]  << 8U) | (uint16_t)raw[5]);
  /* raw[6..7] sicaklik verisidir, bu projede kullanilmiyor */
  dev->raw_gx = (int16_t)(((uint16_t)raw[8]  << 8U) | (uint16_t)raw[9]);
  dev->raw_gy = (int16_t)(((uint16_t)raw[10] << 8U) | (uint16_t)raw[11]);
  dev->raw_gz = (int16_t)(((uint16_t)raw[12] << 8U) | (uint16_t)raw[13]);

  /* Bozuk / kilitli veri kontrolu: Tum eksenler ayni anda 0 veya -1 (0xFFFF) olamaz */
  if (((dev->raw_ax == 0) && (dev->raw_ay == 0) && (dev->raw_az == 0) &&
       (dev->raw_gx == 0) && (dev->raw_gy == 0) && (dev->raw_gz == 0)) ||
      ((dev->raw_ax == -1) && (dev->raw_ay == -1) && (dev->raw_az == -1) &&
       (dev->raw_gx == -1) && (dev->raw_gy == -1) && (dev->raw_gz == -1)))
  {
    return MPU9250_ERR_CORRUPT;
  }

  dev->ax_g   = ((float)dev->raw_ax - RAW_AX_OFF) / RAW_AX_SCL;
  dev->ay_g   = ((float)dev->raw_ay - RAW_AY_OFF) / RAW_AY_SCL;
  dev->az_g   = ((float)dev->raw_az - RAW_AZ_OFF) / RAW_AZ_SCL;

  dev->gx_dps = ((float)dev->raw_gx / GYRO_LSB_PER_DPS) - dev->gx_bias;
  dev->gy_dps = ((float)dev->raw_gy / GYRO_LSB_PER_DPS) - dev->gy_bias;
  dev->gz_dps = ((float)dev->raw_gz / GYRO_LSB_PER_DPS) - dev->gz_bias;

  return MPU9250_OK;
}

void MPU9250_I2C3_BusRecovery(I2C_HandleTypeDef *hi2c)
{
  GPIO_InitTypeDef gpio = {0};

  if (hi2c == NULL)
  {
    return;
  }

  /* 1. I2C3 cevre birimini serbest birak */
  HAL_I2C_DeInit(hi2c);

  /* 2. PA8 (SCL) ve PC9 (SDA) pinlerini Open-Drain GPIO cikisina al */
  gpio.Mode  = GPIO_MODE_OUTPUT_OD;
  gpio.Pull  = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;

  gpio.Pin = GPIO_PIN_8;
  HAL_GPIO_Init(GPIOA, &gpio);

  gpio.Pin = GPIO_PIN_9;
  HAL_GPIO_Init(GPIOC, &gpio);

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_SET);
  mpu9250_recovery_delay();

  /* 3. Kilitli slave'i biraktirmak icin 9 adet SCL saat darbesi bas */
  for (uint8_t i = 0U; i < 9U; i++)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
    mpu9250_recovery_delay();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
    mpu9250_recovery_delay();
  }

  /* 4. Manuel STOP kosulu uret (SCL HIGH iken SDA LOW -> HIGH) */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_RESET);
  mpu9250_recovery_delay();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
  mpu9250_recovery_delay();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_SET);
  mpu9250_recovery_delay();

  /* 5. I2C3 donanimini silicon seviyesinde resetle ve yeniden baslat */
  __HAL_RCC_I2C3_FORCE_RESET();
  mpu9250_recovery_delay();
  __HAL_RCC_I2C3_RELEASE_RESET();

  HAL_I2C_Init(hi2c);
}

MPU9250_Status_t MPU9250_CalibrateGyro(MPU9250_t *dev, uint16_t samples)
{
  float sum_gx = 0.0f;
  float sum_gy = 0.0f;
  float sum_gz = 0.0f;
  uint16_t valid = 0U;

  if ((dev == NULL) || (samples == 0U))
  {
    return MPU9250_ERR_I2C;
  }

  dev->gx_bias = 0.0f;
  dev->gy_bias = 0.0f;
  dev->gz_bias = 0.0f;

  for (uint16_t i = 0U; i < samples; i++)
  {
    if (MPU9250_ReadAll(dev) == MPU9250_OK)
    {
      sum_gx += dev->gx_dps;
      sum_gy += dev->gy_dps;
      sum_gz += dev->gz_dps;
      valid++;
    }
    HAL_Delay(2);
  }

  if (valid < (samples / 2U))
  {
    return MPU9250_ERR_I2C;
  }

  dev->gx_bias = sum_gx / (float)valid;
  dev->gy_bias = sum_gy / (float)valid;
  dev->gz_bias = sum_gz / (float)valid;

  return MPU9250_OK;
}
