#include "ms5837_30ba.h"

#define MS5837_ADDRESS          (MS5837_I2C_ADDRESS_7BIT << 1)
#define MS5837_CMD_RESET        0x1EU
#define MS5837_CMD_ADC_READ     0x00U
#define MS5837_CMD_D1_OSR8192   0x4AU
#define MS5837_CMD_D2_OSR8192   0x5AU
#define MS5837_PROM_BASE        0xA0U
#define MS5837_IO_TIMEOUT_MS    100U

static HAL_StatusTypeDef write_command(MS5837_Device *device, uint8_t command)
{
    return HAL_I2C_Master_Transmit(device->i2c, MS5837_ADDRESS, &command, 1U,
                                   MS5837_IO_TIMEOUT_MS);
}

static MS5837_Result read_adc(MS5837_Device *device, uint8_t conversion_command,
                              uint32_t *value)
{
    uint8_t data[3];

    if (write_command(device, conversion_command) != HAL_OK)
    {
        return MS5837_ERR_I2C;
    }
    /* The tested SD300 module needs the command transaction to finish with
       STOP, followed by enough time for an OSR 8192 conversion.  Each HAL
       transmit/receive call below is a separate transaction, so HAL emits
       STOP exactly as the working Arduino test does. */
    HAL_Delay(20U);

    if (write_command(device, MS5837_CMD_ADC_READ) != HAL_OK)
    {
        return MS5837_ERR_I2C;
    }
    if (HAL_I2C_Master_Receive(device->i2c, MS5837_ADDRESS, data, 3U,
                               MS5837_IO_TIMEOUT_MS) != HAL_OK)
    {
        return MS5837_ERR_I2C;
    }

    *value = ((uint32_t)data[0] << 16) |
             ((uint32_t)data[1] << 8) |
             (uint32_t)data[2];
    return MS5837_OK;
}

static uint8_t calculate_crc4(const uint16_t prom_in[8])
{
    uint16_t prom[8];
    uint16_t remainder = 0U;
    uint8_t byte_index;
    uint8_t bit_index;
    uint8_t i;

    for (i = 0U; i < 8U; ++i) { prom[i] = prom_in[i]; }
    prom[0] &= 0x0FFFU;
    prom[7] = 0U;

    for (byte_index = 0U; byte_index < 16U; ++byte_index)
    {
        if ((byte_index & 1U) != 0U)
        {
            remainder ^= (uint16_t)(prom[byte_index >> 1] & 0x00FFU);
        }
        else
        {
            remainder ^= (uint16_t)(prom[byte_index >> 1] >> 8);
        }

        for (bit_index = 0U; bit_index < 8U; ++bit_index)
        {
            if ((remainder & 0x8000U) != 0U)
            {
                remainder = (uint16_t)((remainder << 1) ^ 0x3000U);
            }
            else
            {
                remainder <<= 1;
            }
        }
    }
    return (uint8_t)((remainder >> 12) & 0x0FU);
}

MS5837_Result MS5837_Init(MS5837_Device *device, I2C_HandleTypeDef *i2c)
{
    uint8_t command;
    uint8_t data[2];
    uint8_t i;
    uint8_t stored_crc;
    uint8_t all_zero = 1U;
    uint8_t all_ones = 1U;

    device->i2c = i2c;
    if (write_command(device, MS5837_CMD_RESET) != HAL_OK)
    {
        return MS5837_ERR_I2C;
    }
    HAL_Delay(10U);

    /* This SD300/MS5837-30BA module exposes PROM words C0..C6.  It NACKs
       command 0xAE (C7), as confirmed with the Arduino diagnostic test. */
    for (i = 0U; i < 7U; ++i)
    {
        command = (uint8_t)(MS5837_PROM_BASE + (2U * i));
        if (HAL_I2C_Master_Transmit(i2c, MS5837_ADDRESS, &command, 1U,
                                    MS5837_IO_TIMEOUT_MS) != HAL_OK ||
            HAL_I2C_Master_Receive(i2c, MS5837_ADDRESS, data, 2U,
                                   MS5837_IO_TIMEOUT_MS) != HAL_OK)
        {
            return MS5837_ERR_I2C;
        }

        device->prom[i] = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
        if (device->prom[i] != 0U) { all_zero = 0U; }
        if (device->prom[i] != 0xFFFFU) { all_ones = 0U; }
    }
    device->prom[7] = 0U;

    if ((all_zero != 0U) || (all_ones != 0U))
    {
        return MS5837_ERR_PROM;
    }

    stored_crc = (uint8_t)(device->prom[0] >> 12);
    if (calculate_crc4(device->prom) != stored_crc)
    {
        return MS5837_ERR_CRC;
    }
    return MS5837_OK;
}

MS5837_Result MS5837_Read(MS5837_Device *device)
{
    int64_t dT;
    int64_t temperature;
    int64_t offset;
    int64_t sensitivity;
    int64_t temp_correction;
    int64_t offset_correction;
    int64_t sensitivity_correction;
    int64_t delta;
    int64_t pressure;
    MS5837_Result result;

    result = read_adc(device, MS5837_CMD_D1_OSR8192, &device->raw_pressure);
    if (result != MS5837_OK) { return result; }
    result = read_adc(device, MS5837_CMD_D2_OSR8192, &device->raw_temperature);
    if (result != MS5837_OK) { return result; }

    dT = (int64_t)device->raw_temperature - ((int64_t)device->prom[5] * 256LL);
    temperature = 2000LL + ((dT * (int64_t)device->prom[6]) / 8388608LL);
    offset = ((int64_t)device->prom[2] * 65536LL) +
             (((int64_t)device->prom[4] * dT) / 128LL);
    sensitivity = ((int64_t)device->prom[1] * 32768LL) +
                  (((int64_t)device->prom[3] * dT) / 256LL);

    if (temperature < 2000LL)
    {
        temp_correction = (3LL * dT * dT) / 8589934592LL;
        delta = temperature - 2000LL;
        offset_correction = (3LL * delta * delta) / 2LL;
        sensitivity_correction = (5LL * delta * delta) / 8LL;

        if (temperature < -1500LL)
        {
            delta = temperature + 1500LL;
            offset_correction += 7LL * delta * delta;
            sensitivity_correction += 4LL * delta * delta;
        }
    }
    else
    {
        temp_correction = (2LL * dT * dT) / 137438953472LL;
        delta = temperature - 2000LL;
        offset_correction = (delta * delta) / 16LL;
        sensitivity_correction = 0LL;
    }

    temperature -= temp_correction;
    offset -= offset_correction;
    sensitivity -= sensitivity_correction;
    pressure = ((((int64_t)device->raw_pressure * sensitivity) / 2097152LL) - offset) /
               8192LL;

    device->temperature_c = (float)temperature / 100.0f;
    device->pressure_mbar = (float)pressure / 10.0f;
    return MS5837_OK;
}
