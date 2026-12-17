#ifndef BNO055_H
#define BNO055_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* 7-bit addresses: ADR pin low = 0x28, high = 0x29. */
#define BNO055_ADDR_A_7BIT   0x28U
#define BNO055_ADDR_B_7BIT   0x29U
#define BNO055_CHIP_ID       0xA0U

typedef enum
{
  BNO055_OK = 0,
  BNO055_ERR_NULL = -1,
  BNO055_ERR_I2C = -2,
  BNO055_ERR_CHIP_ID = -3,
  BNO055_ERR_MODE = -4
} BNO055_Status;

typedef struct
{
  I2C_HandleTypeDef *hi2c;
  uint8_t addr_7bit;
  uint8_t chip_id;
  float heading_deg; /* yaw 0..360 */
  float roll_deg;
  float pitch_deg;
  float qw;
  float qx;
  float qy;
  float qz;
  uint8_t calib_sys;
  uint8_t calib_gyro;
  uint8_t calib_accel;
  uint8_t calib_mag;
  uint8_t calib_raw;   /* CALIB_STAT register as read */
  /* Compensated sensor data, raw LSB (UNIT_SEL 0): accel 1 m/s^2 = 100,
   * mag 1 uT = 16, gyro 1 dps = 16. Filled by BNO055_ReadRaw. */
  int16_t acc_raw[3];
  int16_t mag_raw[3];
  int16_t gyr_raw[3];
} BNO055_t;

BNO055_Status BNO055_Init(BNO055_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr_7bit);
/* Preferred: quaternion → Euler (smoother / more accurate than EUL regs). */
BNO055_Status BNO055_ReadOrientation(BNO055_t *dev);
BNO055_Status BNO055_ReadCalibration(BNO055_t *dev);
BNO055_Status BNO055_ReadRaw(BNO055_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* BNO055_H */
