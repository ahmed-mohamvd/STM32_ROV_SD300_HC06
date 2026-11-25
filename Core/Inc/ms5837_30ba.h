#ifndef MS5837_30BA_H
#define MS5837_30BA_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define MS5837_I2C_ADDRESS_7BIT 0x76U

typedef enum
{
    MS5837_OK = 0,
    MS5837_ERR_I2C = -1,
    MS5837_ERR_PROM = -2,
    MS5837_ERR_CRC = -3
} MS5837_Result;

typedef struct
{
    I2C_HandleTypeDef *i2c;
    uint16_t prom[8];
    uint32_t raw_pressure;
    uint32_t raw_temperature;
    float pressure_mbar;
    float temperature_c;
} MS5837_Device;

MS5837_Result MS5837_Init(MS5837_Device *device, I2C_HandleTypeDef *i2c);
MS5837_Result MS5837_Read(MS5837_Device *device);

#endif
