#include "bno055.h"

#include <math.h>
#include <stddef.h>

#define BNO055_REG_CHIP_ID      0x00U
#define BNO055_REG_ACC_DATA     0x08U  /* ACC(6) MAG(6) GYR(6) */
#define BNO055_REG_QUAT_DATA    0x20U
#define BNO055_REG_CALIB_STAT   0x35U
#define BNO055_REG_OPR_MODE     0x3DU
#define BNO055_REG_PWR_MODE     0x3EU
#define BNO055_REG_SYS_TRIGGER  0x3FU
#define BNO055_REG_UNIT_SEL     0x3BU

#define BNO055_MODE_CONFIG      0x00U
#define BNO055_MODE_NDOF        0x0CU
#define BNO055_PWR_NORMAL       0x00U

#define BNO055_I2C_TIMEOUT_MS   100U
#define DEG_PER_RAD             57.2957795f
#define QUAT_SCALE              (1.0f / 16384.0f)

static HAL_StatusTypeDef BNO055_Write8(BNO055_t *dev, uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(dev->hi2c,
                           (uint16_t)(dev->addr_7bit << 1),
                           reg,
                           I2C_MEMADD_SIZE_8BIT,
                           &value,
                           1U,
                           BNO055_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef BNO055_ReadBytes(BNO055_t *dev,
                                          uint8_t reg,
                                          uint8_t *buf,
                                          uint16_t len)
{
  return HAL_I2C_Mem_Read(dev->hi2c,
                          (uint16_t)(dev->addr_7bit << 1),
                          reg,
                          I2C_MEMADD_SIZE_8BIT,
                          buf,
                          len,
                          BNO055_I2C_TIMEOUT_MS);
}

static BNO055_Status BNO055_SetMode(BNO055_t *dev, uint8_t mode)
{
  if (BNO055_Write8(dev, BNO055_REG_OPR_MODE, mode) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }
  HAL_Delay((mode == BNO055_MODE_CONFIG) ? 25U : 10U);
  return BNO055_OK;
}

static float BNO055_Wrap360(float deg)
{
  while (deg >= 360.0f)
  {
    deg -= 360.0f;
  }
  while (deg < 0.0f)
  {
    deg += 360.0f;
  }
  return deg;
}

static float BNO055_Clamp(float value, float lo, float hi)
{
  if (value < lo)
  {
    return lo;
  }
  if (value > hi)
  {
    return hi;
  }
  return value;
}

BNO055_Status BNO055_Init(BNO055_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr_7bit)
{
  uint8_t chip_id = 0U;

  if ((dev == NULL) || (hi2c == NULL))
  {
    return BNO055_ERR_NULL;
  }

  dev->hi2c = hi2c;
  dev->addr_7bit = addr_7bit;
  dev->chip_id = 0U;
  dev->heading_deg = 0.0f;
  dev->roll_deg = 0.0f;
  dev->pitch_deg = 0.0f;
  dev->qw = 1.0f;
  dev->qx = 0.0f;
  dev->qy = 0.0f;
  dev->qz = 0.0f;
  dev->calib_sys = 0U;
  dev->calib_gyro = 0U;
  dev->calib_accel = 0U;
  dev->calib_mag = 0U;

  if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(addr_7bit << 1), 3U, 50U) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }

  if (BNO055_ReadBytes(dev, BNO055_REG_CHIP_ID, &chip_id, 1U) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }
  if (chip_id != BNO055_CHIP_ID)
  {
    return BNO055_ERR_CHIP_ID;
  }
  dev->chip_id = chip_id;

  if (BNO055_SetMode(dev, BNO055_MODE_CONFIG) != BNO055_OK)
  {
    return BNO055_ERR_MODE;
  }

  if (BNO055_Write8(dev, BNO055_REG_SYS_TRIGGER, 0x20U) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }
  HAL_Delay(650U);

  if (BNO055_ReadBytes(dev, BNO055_REG_CHIP_ID, &chip_id, 1U) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }
  if (chip_id != BNO055_CHIP_ID)
  {
    return BNO055_ERR_CHIP_ID;
  }

  if (BNO055_Write8(dev, BNO055_REG_PWR_MODE, BNO055_PWR_NORMAL) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }
  HAL_Delay(10U);

  /* Degrees + Celsius (Windows orientation). */
  if (BNO055_Write8(dev, BNO055_REG_UNIT_SEL, 0x00U) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }

  /* Adafruit breakout: enable external 32.768 kHz crystal for better accuracy. */
  if (BNO055_Write8(dev, BNO055_REG_SYS_TRIGGER, 0x80U) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }
  HAL_Delay(1000U);

  if (BNO055_SetMode(dev, BNO055_MODE_NDOF) != BNO055_OK)
  {
    return BNO055_ERR_MODE;
  }
  /* Let fusion settle after mode switch. */
  HAL_Delay(50U);

  return BNO055_OK;
}

BNO055_Status BNO055_ReadOrientation(BNO055_t *dev)
{
  uint8_t raw[8];
  int16_t qw_i;
  int16_t qx_i;
  int16_t qy_i;
  int16_t qz_i;
  float qw;
  float qx;
  float qy;
  float qz;
  float sinp;
  float yaw_rad;
  float roll_rad;
  float pitch_rad;

  if ((dev == NULL) || (dev->hi2c == NULL))
  {
    return BNO055_ERR_NULL;
  }

  if (BNO055_ReadBytes(dev, BNO055_REG_QUAT_DATA, raw, 8U) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }

  qw_i = (int16_t)((uint16_t)raw[0] | ((uint16_t)raw[1] << 8));
  qx_i = (int16_t)((uint16_t)raw[2] | ((uint16_t)raw[3] << 8));
  qy_i = (int16_t)((uint16_t)raw[4] | ((uint16_t)raw[5] << 8));
  qz_i = (int16_t)((uint16_t)raw[6] | ((uint16_t)raw[7] << 8));

  qw = ((float)qw_i) * QUAT_SCALE;
  qx = ((float)qx_i) * QUAT_SCALE;
  qy = ((float)qy_i) * QUAT_SCALE;
  qz = ((float)qz_i) * QUAT_SCALE;

  dev->qw = qw;
  dev->qx = qx;
  dev->qy = qy;
  dev->qz = qz;

  /* Bosch / Adafruit quaternion → Euler (radians). */
  yaw_rad = atan2f((2.0f * ((qw * qz) + (qx * qy))),
                   (1.0f - (2.0f * ((qy * qy) + (qz * qz)))));
  sinp = 2.0f * ((qw * qy) - (qz * qx));
  sinp = BNO055_Clamp(sinp, -1.0f, 1.0f);
  pitch_rad = asinf(sinp);
  roll_rad = atan2f((2.0f * ((qw * qx) + (qy * qz))),
                    (1.0f - (2.0f * ((qx * qx) + (qy * qy)))));

  /* Yaw as heading 0..360 (ROV-friendly). */
  dev->heading_deg = BNO055_Wrap360(yaw_rad * DEG_PER_RAD);
  if (dev->heading_deg >= 360.0f)
  {
    dev->heading_deg = 0.0f;
  }
  dev->roll_deg = roll_rad * DEG_PER_RAD;
  dev->pitch_deg = pitch_rad * DEG_PER_RAD;
  return BNO055_OK;
}

BNO055_Status BNO055_ReadCalibration(BNO055_t *dev)
{
  uint8_t calib = 0U;

  if ((dev == NULL) || (dev->hi2c == NULL))
  {
    return BNO055_ERR_NULL;
  }

  if (BNO055_ReadBytes(dev, BNO055_REG_CALIB_STAT, &calib, 1U) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }

  dev->calib_raw = calib;
  dev->calib_mag = (uint8_t)(calib & 0x03U);
  dev->calib_accel = (uint8_t)((calib >> 2) & 0x03U);
  dev->calib_gyro = (uint8_t)((calib >> 4) & 0x03U);
  dev->calib_sys = (uint8_t)((calib >> 6) & 0x03U);
  return BNO055_OK;
}

BNO055_Status BNO055_ReadRaw(BNO055_t *dev)
{
  uint8_t raw[18];
  uint8_t axis;

  if ((dev == NULL) || (dev->hi2c == NULL))
  {
    return BNO055_ERR_NULL;
  }

  if (BNO055_ReadBytes(dev, BNO055_REG_ACC_DATA, raw, sizeof(raw)) != HAL_OK)
  {
    return BNO055_ERR_I2C;
  }

  for (axis = 0U; axis < 3U; ++axis)
  {
    dev->acc_raw[axis] = (int16_t)((uint16_t)raw[0U + (2U * axis)] |
                                   ((uint16_t)raw[1U + (2U * axis)] << 8));
    dev->mag_raw[axis] = (int16_t)((uint16_t)raw[6U + (2U * axis)] |
                                   ((uint16_t)raw[7U + (2U * axis)] << 8));
    dev->gyr_raw[axis] = (int16_t)((uint16_t)raw[12U + (2U * axis)] |
                                   ((uint16_t)raw[13U + (2U * axis)] << 8));
  }
  return BNO055_OK;
}
