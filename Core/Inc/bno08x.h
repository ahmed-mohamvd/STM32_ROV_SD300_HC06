/* bno08x.h - small BNO08X driver for STM32 HAL, I2C, 4 wires only.
 * Wires: VCC=3V3, GND, SCL=PB6, SDA=PB7. Nothing else is needed. */
#ifndef BNO08X_H
#define BNO08X_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* I2C1 pins. Used once at start-up to free a stuck bus. */
#define BNO_SCL_PORT  GPIOB
#define BNO_SCL_PIN   GPIO_PIN_6
#define BNO_SDA_PORT  GPIOB
#define BNO_SDA_PIN   GPIO_PIN_7

/* Bits returned by BNO08X_Poll() */
#define BNO_NEW_GYRO     0x01u
#define BNO_NEW_HEADING  0x02u
#define BNO_WAS_RESET    0x04u   /* the chip restarted by itself */

typedef enum {
  BNO_OK = 0,
  BNO_NOT_FOUND,      /* nothing answers on the I2C bus             */
  BNO_NO_START,       /* a device answers, but did not boot         */
  BNO_CONFIG_FAILED   /* booted, but refused the report settings    */
} BNO08X_Status;

typedef struct {
  I2C_HandleTypeDef *hi2c;
  uint8_t  address;            /* 0x4A or 0x4B, found automatically */
  uint32_t partNumber;
  uint8_t  fwMajor, fwMinor;

  float qw, qx, qy, qz;        /* orientation, no magnetometer      */
  float roll, pitch, yaw;      /* degrees                           */
  float gx, gy, gz;            /* RAW gyro, degrees/second          */
  float biasZ;                 /* chip's own gyro bias, degrees/s   */

  uint8_t  seq[6];             /* internal: packet counters         */
} BNO08X;

BNO08X_Status BNO08X_Init(BNO08X *b, I2C_HandleTypeDef *hi2c, uint32_t interval_us);
uint32_t      BNO08X_Poll(BNO08X *b);   /* call often, returns BNO_NEW_... bits */

#endif
