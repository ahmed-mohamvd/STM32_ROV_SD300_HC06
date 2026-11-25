#include "depth_sensor_service.h"

#include "ms5837_30ba.h"

#define DEPTH_SAMPLE_PERIOD_MS       100U
#define DEPTH_SURFACE_SAMPLE_COUNT    32U
#define DEPTH_STALE_TIMEOUT_MS      1000U
#define DEPTH_FAULT_TIMEOUT_MS      2000U
#define DEPTH_RETRY_PERIOD_MS       1000U
#define WATER_DENSITY_KG_M3          997.0f
#define STANDARD_GRAVITY_M_S2          9.80665f

static I2C_HandleTypeDef *depthI2c;
static MS5837_Device depthSensor;
static bool depthDetected;
static bool depthInitialized;
static bool depthValid;
static uint16_t surfaceSampleCount;
static float surfacePressureSum;
static float surfacePressureMbar;
static uint32_t lastDepthDataMs;
static uint32_t lastDepthReadMs;
static uint32_t lastDepthRetryMs;

volatile int32_t g_depth_status = DEPTH_STATUS_BOOT;
volatile uint8_t g_sensor_detected = 0U;
volatile uint8_t g_prom_crc_ok = 0U;
volatile uint8_t g_zero_ready = 0U;
volatile uint32_t g_sample_count = 0U;
volatile uint32_t g_i2c_error_count = 0U;
volatile uint32_t g_raw_pressure = 0U;
volatile uint32_t g_raw_temperature = 0U;
volatile float g_pressure_mbar = 0.0f;
volatile float g_temperature_c = 0.0f;
volatile float g_surface_pressure_mbar = 0.0f;
volatile float g_depth_m = 0.0f;

static void DepthSensorService_ClearReadyFlags(void)
{
  g_sensor_detected = 0U;
  g_prom_crc_ok = 0U;
  g_zero_ready = 0U;
}

void DepthSensorService_Init(I2C_HandleTypeDef *i2c)
{
  depthI2c = i2c;
  depthDetected = false;
  depthInitialized = false;
  depthValid = false;
  surfaceSampleCount = 0U;
  surfacePressureSum = 0.0f;
  surfacePressureMbar = 0.0f;
  lastDepthDataMs = 0U;
  lastDepthReadMs = 0U;
  lastDepthRetryMs = 0U;
  g_depth_status = DEPTH_STATUS_BOOT;
  DepthSensorService_ClearReadyFlags();
  g_sample_count = 0U;
  g_i2c_error_count = 0U;
  g_raw_pressure = 0U;
  g_raw_temperature = 0U;
  g_pressure_mbar = 0.0f;
  g_temperature_c = 0.0f;
  g_surface_pressure_mbar = 0.0f;
  g_depth_m = 0.0f;
}

void DepthSensorService_ResetRetry(uint32_t now_ms)
{
  lastDepthRetryMs = now_ms - DEPTH_RETRY_PERIOD_MS;
}

void DepthSensorService_Update(uint32_t now_ms)
{
  MS5837_Result depthResult;
  float pressureMbar;
  float temperatureC;

  if (depthI2c == NULL)
  {
    return;
  }

  if ((!depthInitialized) &&
      ((now_ms - lastDepthRetryMs) >= DEPTH_RETRY_PERIOD_MS))
  {
    lastDepthRetryMs = now_ms;
    g_depth_status = DEPTH_STATUS_SEARCHING;
    depthDetected =
        (HAL_I2C_IsDeviceReady(
             depthI2c, (uint16_t)(MS5837_I2C_ADDRESS_7BIT << 1),
             3U, 100U) == HAL_OK);

    if (!depthDetected)
    {
      g_depth_status = DEPTH_STATUS_NO_ACK;
      DepthSensorService_ClearReadyFlags();
    }
    else
    {
      depthResult = MS5837_Init(&depthSensor, depthI2c);
      if (depthResult == MS5837_OK)
      {
        depthInitialized = true;
        depthValid = false;
        surfaceSampleCount = 0U;
        surfacePressureSum = 0.0f;
        surfacePressureMbar = 0.0f;
        lastDepthDataMs = now_ms;
        lastDepthReadMs = now_ms - DEPTH_SAMPLE_PERIOD_MS;
        g_sensor_detected = 1U;
        g_prom_crc_ok = 1U;
        g_zero_ready = 0U;
        g_surface_pressure_mbar = 0.0f;
        g_depth_m = 0.0f;
        g_depth_status = DEPTH_STATUS_ZEROING;
      }
      else
      {
        depthDetected = false;
        DepthSensorService_ClearReadyFlags();

        if (depthResult == MS5837_ERR_CRC)
        {
          g_depth_status = DEPTH_STATUS_CRC_ERROR;
        }
        else if (depthResult == MS5837_ERR_PROM)
        {
          g_depth_status = DEPTH_STATUS_PROM_ERROR;
        }
        else
        {
          g_depth_status = DEPTH_STATUS_I2C_ERROR;
          ++g_i2c_error_count;
        }
      }
    }
  }

  if (depthInitialized &&
      ((now_ms - lastDepthReadMs) >= DEPTH_SAMPLE_PERIOD_MS))
  {
    lastDepthReadMs = now_ms;
    depthResult = MS5837_Read(&depthSensor);

    if (depthResult == MS5837_OK)
    {
      pressureMbar = depthSensor.pressure_mbar;
      temperatureC = depthSensor.temperature_c;
      g_raw_pressure = depthSensor.raw_pressure;
      g_raw_temperature = depthSensor.raw_temperature;
      g_pressure_mbar = pressureMbar;
      g_temperature_c = temperatureC;
      ++g_sample_count;

      if ((pressureMbar > 100.0f) && (pressureMbar < 35000.0f) &&
          (temperatureC > -40.0f) && (temperatureC < 100.0f))
      {
        lastDepthDataMs = now_ms;

        if (surfaceSampleCount < DEPTH_SURFACE_SAMPLE_COUNT)
        {
          surfacePressureSum += pressureMbar;
          ++surfaceSampleCount;
          g_depth_m = 0.0f;

          if (surfaceSampleCount == DEPTH_SURFACE_SAMPLE_COUNT)
          {
            surfacePressureMbar =
                surfacePressureSum / (float)DEPTH_SURFACE_SAMPLE_COUNT;
            g_surface_pressure_mbar = surfacePressureMbar;
            g_zero_ready = 1U;
            g_depth_status = DEPTH_STATUS_OK;
            depthValid = true;
          }
        }
        else
        {
          g_depth_m =
              ((pressureMbar - surfacePressureMbar) * 100.0f) /
              (WATER_DENSITY_KG_M3 * STANDARD_GRAVITY_M_S2);
          g_depth_status = DEPTH_STATUS_OK;
          depthValid = true;
        }
      }
      else
      {
        depthValid = false;
      }
    }
    else
    {
      depthValid = false;
      depthDetected = false;
      depthInitialized = false;
      DepthSensorService_ClearReadyFlags();
      g_depth_status = DEPTH_STATUS_I2C_ERROR;
      ++g_i2c_error_count;
      lastDepthRetryMs = now_ms - DEPTH_RETRY_PERIOD_MS;
    }
  }

  if (depthInitialized &&
      ((now_ms - lastDepthDataMs) > DEPTH_STALE_TIMEOUT_MS))
  {
    depthValid = false;
  }

  if (depthInitialized &&
      ((now_ms - lastDepthDataMs) > DEPTH_FAULT_TIMEOUT_MS))
  {
    depthInitialized = false;
    depthDetected = false;
    DepthSensorService_ClearReadyFlags();
    lastDepthRetryMs = now_ms - DEPTH_RETRY_PERIOD_MS;
  }
}

void DepthSensorService_GetSnapshot(DepthSensorSnapshot_t *snapshot)
{
  if (snapshot == NULL)
  {
    return;
  }

  snapshot->detected = depthDetected;
  snapshot->initialized = depthInitialized;
  snapshot->valid = depthValid;
  snapshot->status = g_depth_status;
  snapshot->sensor_detected = g_sensor_detected;
  snapshot->prom_crc_ok = g_prom_crc_ok;
  snapshot->zero_ready = g_zero_ready;
  snapshot->sample_count = g_sample_count;
  snapshot->i2c_error_count = g_i2c_error_count;
  snapshot->raw_pressure = g_raw_pressure;
  snapshot->raw_temperature = g_raw_temperature;
  snapshot->last_data_ms = lastDepthDataMs;
  snapshot->pressure_mbar = g_pressure_mbar;
  snapshot->temperature_c = g_temperature_c;
  snapshot->surface_pressure_mbar = g_surface_pressure_mbar;
  snapshot->depth_m = g_depth_m;
}
