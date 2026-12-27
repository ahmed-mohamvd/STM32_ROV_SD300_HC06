#include "depth_sensor_service.h"

#include "ms5837_30ba.h"
#include "app_mode.h"
#include "raw_stream.h"
#include "FreeRTOS.h"
#include "task.h"

#define DEPTH_SAMPLE_PERIOD_MS       100U
#define DEPTH_SURFACE_SAMPLE_COUNT    32U
#define DEPTH_STALE_TIMEOUT_MS      1000U
#define DEPTH_FAULT_TIMEOUT_MS      2000U
#define DEPTH_RETRY_PERIOD_MS       1000U
#define WATER_DENSITY_KG_M3          997.0f
#define STANDARD_GRAVITY_M_S2          9.80665f
/* Raw pressure identical this many reads in a row = frozen sensor. */
#define DEPTH_FROZEN_SAMPLE_COUNT     10U
/* Consecutive read/init failures before the I2C3 bus is clocked free. */
#define DEPTH_BUS_RECOVER_ERRORS       3U
#define DEPTH_BUS_RECOVER_MIN_GAP_MS 500U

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
static uint32_t lastRawPressure;
static uint16_t sameRawCount;
static uint16_t consecutiveErrors;
static uint32_t lastBusRecoverMs;
static uint32_t busRecoverCount;
static uint32_t frozenEventCount;
static int32_t lastErrorCode;

/* MS5837 on I2C3: PA8 = SCL, PB4 = SDA. Release a slave that holds SDA low
 * (glitch from motor current) by clocking SCL 9 times + STOP, then re-init. */
static void DepthSensorService_RecoverBus(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t pulse;

  /* The IMU task also changes GPIOB pin modes (PB6/PB7). Pin set-up is
   * read-modify-write, so no other task may run in the middle of it. */
  vTaskSuspendAll();
  (void)HAL_I2C_DeInit(depthI2c);

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Pin = GPIO_PIN_8;
  HAL_GPIO_Init(GPIOA, &gpio);
  gpio.Pin = GPIO_PIN_4;
  HAL_GPIO_Init(GPIOB, &gpio);
  (void)xTaskResumeAll();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
  HAL_Delay(1U);

  for (pulse = 0U; pulse < 9U; ++pulse)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
    HAL_Delay(1U);
  }

  /* STOP: SDA low -> high while SCL is high. */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
  HAL_Delay(1U);

  vTaskSuspendAll();
  MX_I2C3_Init();
  (void)xTaskResumeAll();
}

/* Count a failure; after a few in a row, free the bus (rate limited). */
static void DepthSensorService_NoteError(uint32_t now_ms, int32_t code)
{
  lastErrorCode = code;
  if (consecutiveErrors < 0xFFFFU)
  {
    ++consecutiveErrors;
  }
  if ((consecutiveErrors >= DEPTH_BUS_RECOVER_ERRORS) &&
      ((now_ms - lastBusRecoverMs) >= DEPTH_BUS_RECOVER_MIN_GAP_MS))
  {
    lastBusRecoverMs = now_ms;
    ++busRecoverCount;
    consecutiveErrors = 0U;
    DepthSensorService_RecoverBus();
  }
}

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
  lastRawPressure = 0U;
  sameRawCount = 0U;
  consecutiveErrors = 0U;
  lastBusRecoverMs = 0U;
  busRecoverCount = 0U;
  frozenEventCount = 0U;
  lastErrorCode = 0;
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
      ++g_i2c_error_count;
      DepthSensorService_NoteError(now_ms, (int32_t)DEPTH_STATUS_NO_ACK);
      /* Retry soon, not after a full second, while underwater. */
      lastDepthRetryMs = now_ms - DEPTH_RETRY_PERIOD_MS + 200U;
    }
    else
    {
      depthResult = MS5837_Init(&depthSensor, depthI2c);
      if (depthResult == MS5837_OK)
      {
        depthInitialized = true;
        depthValid = false;
        lastDepthDataMs = now_ms;
        lastDepthReadMs = now_ms - DEPTH_SAMPLE_PERIOD_MS;
        g_sensor_detected = 1U;
        g_prom_crc_ok = 1U;
        if (surfaceSampleCount < DEPTH_SURFACE_SAMPLE_COUNT)
        {
          /* First boot (or zero never finished): take the surface zero. */
          surfaceSampleCount = 0U;
          surfacePressureSum = 0.0f;
          surfacePressureMbar = 0.0f;
          g_zero_ready = 0U;
          g_surface_pressure_mbar = 0.0f;
          g_depth_m = 0.0f;
          g_depth_status = DEPTH_STATUS_ZEROING;
        }
        else
        {
          /* Re-init after an I2C error (maybe underwater): KEEP the original
           * surface zero. Re-zeroing here made depth read ~0 at depth and the
           * ROV kept diving. */
          g_zero_ready = 1U;
          g_surface_pressure_mbar = surfacePressureMbar;
          g_depth_status = DEPTH_STATUS_OK;
        }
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
        DepthSensorService_NoteError(now_ms, g_depth_status);
        lastDepthRetryMs = now_ms - DEPTH_RETRY_PERIOD_MS + 200U;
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

      if (depthSensor.raw_pressure == lastRawPressure)
      {
        if (sameRawCount < 0xFFFFU)
        {
          ++sameRawCount;
        }
      }
      else
      {
        sameRawCount = 0U;
        lastRawPressure = depthSensor.raw_pressure;
      }

      if ((sameRawCount + 1U) >= DEPTH_FROZEN_SAMPLE_COUNT)
      {
        /* Frozen: same raw ADC value 10 reads in a row. Real water always
         * shows some noise, so treat it as a dead sensor and re-init. */
        ++frozenEventCount;
        sameRawCount = 0U;
        lastRawPressure = 0U;
        depthValid = false;
        depthInitialized = false;
        depthDetected = false;
        DepthSensorService_ClearReadyFlags();
        g_depth_status = DEPTH_STATUS_I2C_ERROR;
        DepthSensorService_NoteError(now_ms, -5);
        lastDepthRetryMs = now_ms - DEPTH_RETRY_PERIOD_MS + 200U;
      }
      else if ((pressureMbar > 100.0f) && (pressureMbar < 35000.0f) &&
          (temperatureC > -40.0f) && (temperatureC < 100.0f))
      {
        lastDepthDataMs = now_ms;
        consecutiveErrors = 0U;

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
        DepthSensorService_NoteError(now_ms, -6);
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
      DepthSensorService_NoteError(now_ms, (int32_t)DEPTH_STATUS_I2C_ERROR);
      lastDepthRetryMs = now_ms - DEPTH_RETRY_PERIOD_MS;
    }

#if APP_RAW_STREAM_ENABLED
    {
      /* One RD line per read attempt (good or bad) for spike analysis. */
      RawDepth_t raw;
      raw.sample_count = g_sample_count;
      raw.d1 = depthSensor.raw_pressure;
      raw.d2 = depthSensor.raw_temperature;
      raw.pressure_pa = (int32_t)(depthSensor.pressure_mbar * 100.0f);
      raw.temperature_cdeg = (int16_t)(depthSensor.temperature_c * 100.0f);
      raw.depth_mm = (int32_t)(g_depth_m * 1000.0f);
      raw.status = (int8_t)g_depth_status;
      raw.ok = ((depthResult == MS5837_OK) && depthValid) ? 1U : 0U;
      raw.i2c_errors = (uint16_t)g_i2c_error_count;
      raw.bus_recovers = (uint16_t)busRecoverCount;
      RawStream_PushDepth(&raw);
    }
#endif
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

void DepthSensorService_GetStats(DepthSensorStats_t *stats)
{
  if (stats == NULL)
  {
    return;
  }

  stats->sample_count = g_sample_count;
  stats->i2c_error_count = g_i2c_error_count;
  stats->bus_recover_count = busRecoverCount;
  stats->frozen_event_count = frozenEventCount;
  stats->last_error_code = lastErrorCode;
}
