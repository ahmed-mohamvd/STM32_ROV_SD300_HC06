#ifndef DEPTH_SENSOR_SERVICE_H
#define DEPTH_SENSOR_SERVICE_H

#include "i2c.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  DEPTH_STATUS_BOOT = 0,
  DEPTH_STATUS_SEARCHING = 1,
  DEPTH_STATUS_ZEROING = 2,
  DEPTH_STATUS_OK = 3,
  DEPTH_STATUS_NO_ACK = -1,
  DEPTH_STATUS_PROM_ERROR = -2,
  DEPTH_STATUS_CRC_ERROR = -3,
  DEPTH_STATUS_I2C_ERROR = -4
} DepthStatus_t;

typedef struct
{
  bool detected;
  bool initialized;
  bool valid;
  int32_t status;
  uint8_t sensor_detected;
  uint8_t prom_crc_ok;
  uint8_t zero_ready;
  uint32_t sample_count;
  uint32_t i2c_error_count;
  uint32_t raw_pressure;
  uint32_t raw_temperature;
  uint32_t last_data_ms;
  float pressure_mbar;
  float temperature_c;
  float surface_pressure_mbar;
  float depth_m;
} DepthSensorSnapshot_t;

/* Counters since boot (dstat shows differences since its last clear).
 * last_error_code: -1 no ACK, -2 PROM, -3 CRC, -4 I2C read/init,
 * -5 frozen raw pressure, -6 reading out of range, 0 none. */
typedef struct
{
  uint32_t sample_count;
  uint32_t i2c_error_count;
  uint32_t bus_recover_count;
  uint32_t frozen_event_count;
  int32_t last_error_code;
} DepthSensorStats_t;

void DepthSensorService_Init(I2C_HandleTypeDef *i2c);
void DepthSensorService_ResetRetry(uint32_t now_ms);
void DepthSensorService_Update(uint32_t now_ms);
void DepthSensorService_GetSnapshot(DepthSensorSnapshot_t *snapshot);
void DepthSensorService_GetStats(DepthSensorStats_t *stats);

/* Debug/watch symbols kept for ST-LINK live inspection. */
extern volatile int32_t g_depth_status;
extern volatile uint8_t g_sensor_detected;
extern volatile uint8_t g_prom_crc_ok;
extern volatile uint8_t g_zero_ready;
extern volatile uint32_t g_sample_count;
extern volatile uint32_t g_i2c_error_count;
extern volatile uint32_t g_raw_pressure;
extern volatile uint32_t g_raw_temperature;
extern volatile float g_pressure_mbar;
extern volatile float g_temperature_c;
extern volatile float g_surface_pressure_mbar;
extern volatile float g_depth_m;

#endif /* DEPTH_SENSOR_SERVICE_H */
