#include "imu_service.h"

#include "app_mode.h"

#if APP_USE_BNO08X

#include "bno08x.h"
#include "FreeRTOS.h"
#include "i2c.h"
#include "task.h"
#include "yaw_kalman.h"
#include <math.h>
#include <stddef.h>

#define IMU_REPORT_US          10000U  /* 100 reports per second           */
#define IMU_POLL_PERIOD_MS         2U
#define IMU_MAX_PACKETS_PER_POLL   4U  /* catch up after a late wake-up    */
#define IMU_RETRY_PERIOD_MS     1000U
#define IMU_FIRST_DATA_MS       1000U  /* no data after a start -> restart */
#define IMU_DATA_LOST_MS         500U  /* data stopped -> restart          */
#define IMU_TASK_STACK_WORDS     512U

/* Below the FreeRTOS timer task: that task takes the ST-Link (RTT) commands,
 * so waiting for the IMU bus must never hold back a command or an ESTOP. */
#if configTIMER_TASK_PRIORITY < 2
#error "The IMU task needs a level between idle and the timer task"
#endif
#define IMU_TASK_PRIORITY        (configTIMER_TASK_PRIORITY - 1)
#define DEG_TO_RAD        0.0174532925f

static StaticTask_t imuTaskControl;
static StackType_t imuTaskStack[IMU_TASK_STACK_WORDS];

/* Shared, only touched inside a critical section. */
static ImuSnapshot_t imuShared;

/* Used by the IMU task only. */
static BNO08X imuChip;
static YawKalman imuFilter;
static float imuYawZeroDeg;
static float imuYawRateDps;
static bool imuHaveGyro;
static bool imuHaveHeading;
static uint32_t imuStartedMs;
static uint32_t imuLastGyroMs;
static uint32_t imuLastHeadingMs;

static void ImuService_SetStopped(ImuServiceStatus_t status, bool detected)
{
  taskENTER_CRITICAL();
  if (imuShared.valid)
  {
    /* The next start has another heading zero: old targets are worthless. */
    imuShared.yaw_epoch++;
  }
  imuShared.valid = false;
  imuShared.running = false;
  imuShared.detected = detected;
  imuShared.status = status;
  taskEXIT_CRITICAL();
}

static bool ImuService_StartChip(void)
{
  switch (BNO08X_Init(&imuChip, &hi2c1, IMU_REPORT_US))
  {
    case BNO_OK:
      break;
    case BNO_NOT_FOUND:
      ImuService_SetStopped(IMU_SERVICE_NOT_FOUND, false);
      return false;
    case BNO_NO_START:
      ImuService_SetStopped(IMU_SERVICE_NO_START, true);
      return false;
    default:
      ImuService_SetStopped(IMU_SERVICE_CONFIG_FAILED, true);
      return false;
  }

  imuHaveGyro = false;
  imuHaveHeading = false;
  imuStartedMs = HAL_GetTick();

  taskENTER_CRITICAL();
  imuShared.detected = true;
  imuShared.running = true;
  imuShared.valid = false;
  imuShared.status = IMU_SERVICE_RUNNING;
  imuShared.last_data_ms = imuStartedMs;
  taskEXIT_CRITICAL();
  return true;
}

static void ImuService_OnGyro(uint32_t now_ms)
{
  /* Turn rate about the vertical axis, also right when the ROV is tilted. */
  const float roll = imuChip.roll * DEG_TO_RAD;
  float cosPitch = cosf(imuChip.pitch * DEG_TO_RAD);
  float rate;

  if (cosPitch < 0.2f)
  {
    cosPitch = 0.2f;
  }
  rate = ((imuChip.gy * sinf(roll)) + (imuChip.gz * cosf(roll))) / cosPitch;

  if (imuHaveHeading)
  {
    const float dtS = (float)(now_ms - imuLastGyroMs) * 0.001f;
    if (dtS < 0.5f)
    {
      YawKalman_Predict(&imuFilter, rate, dtS);
    }
    imuYawRateDps = rate - imuFilter.bias;
  }
  imuLastGyroMs = now_ms;
  imuHaveGyro = true;
}

static void ImuService_OnHeading(uint32_t now_ms)
{
  const float norm = (imuChip.qw * imuChip.qw) + (imuChip.qx * imuChip.qx) +
                     (imuChip.qy * imuChip.qy) + (imuChip.qz * imuChip.qz);

  /* A real rotation has length 1: drop damaged I2C data. */
  if ((norm < 0.8f) || (norm > 1.2f) || (!imuHaveGyro))
  {
    return;
  }

  if (!imuHaveHeading)
  {
    imuYawZeroDeg = imuChip.yaw;
    imuYawRateDps = 0.0f;
    YawKalman_Init(&imuFilter, imuChip.biasZ);
    imuHaveHeading = true;
  }
  YawKalman_CorrectBno(&imuFilter, wrap180(imuChip.yaw - imuYawZeroDeg));
  imuLastHeadingMs = now_ms;

  taskENTER_CRITICAL();
  imuShared.yaw_deg = (float)IMU_YAW_SIGN * imuFilter.yaw;
  imuShared.yaw_rate_dps = (float)IMU_YAW_SIGN * imuYawRateDps;
  imuShared.roll_deg = imuChip.roll;
  imuShared.pitch_deg = imuChip.pitch;
  imuShared.gyro_dps[0] = imuChip.gx;
  imuShared.gyro_dps[1] = imuChip.gy;
  imuShared.gyro_dps[2] = imuChip.gz;
  /* Both reports are needed, so the age is that of the older one. */
  imuShared.last_data_ms =
      ((int32_t)(imuLastGyroMs - imuLastHeadingMs) < 0) ? imuLastGyroMs
                                                        : imuLastHeadingMs;
  imuShared.sample_count++;
  imuShared.valid = true;
  taskEXIT_CRITICAL();
}

/* Reads what is waiting. Returns false when the chip must be started again. */
static bool ImuService_Poll(void)
{
  uint32_t packet;
  uint32_t nowMs;

  for (packet = 0U; packet < IMU_MAX_PACKETS_PER_POLL; ++packet)
  {
    const uint32_t news = BNO08X_Poll(&imuChip);

    if ((news & BNO_WAS_RESET) != 0U)
    {
      return false;
    }
    if (news == 0U)
    {
      break;
    }
    nowMs = HAL_GetTick();
    if ((news & BNO_NEW_GYRO) != 0U)
    {
      ImuService_OnGyro(nowMs);
    }
    if ((news & BNO_NEW_HEADING) != 0U)
    {
      ImuService_OnHeading(nowMs);
    }
  }

  nowMs = HAL_GetTick();
  if (!imuHaveHeading)
  {
    return (nowMs - imuStartedMs) <= IMU_FIRST_DATA_MS;
  }
  return ((nowMs - imuLastHeadingMs) <= IMU_DATA_LOST_MS) &&
         ((nowMs - imuLastGyroMs) <= IMU_DATA_LOST_MS);
}

static void ImuService_Task(void *argument)
{
  (void)argument;

  /* Let the sensor supply settle. */
  vTaskDelay(pdMS_TO_TICKS(100U));

  for (;;)
  {
    if (!ImuService_StartChip())
    {
      vTaskDelay(pdMS_TO_TICKS(IMU_RETRY_PERIOD_MS));
      continue;
    }

    while (ImuService_Poll())
    {
      vTaskDelay(pdMS_TO_TICKS(IMU_POLL_PERIOD_MS));
    }

    /* Sensor reset or data loss: tell everybody first, then start again. */
    ImuService_SetStopped(IMU_SERVICE_STARTING, true);
  }
}

bool ImuService_Start(void)
{
  /* Every other task interrupts this one; it only runs before idle. */
  return xTaskCreateStatic(ImuService_Task, "imuTask", IMU_TASK_STACK_WORDS,
                           NULL, (UBaseType_t)IMU_TASK_PRIORITY, imuTaskStack,
                           &imuTaskControl) != NULL;
}

void ImuService_GetSnapshot(ImuSnapshot_t *snapshot)
{
  if (snapshot == NULL)
  {
    return;
  }

  taskENTER_CRITICAL();
  *snapshot = imuShared;
  taskEXIT_CRITICAL();

  /* Checked here too, so a hung I2C transfer cannot keep old data valid. */
  if ((HAL_GetTick() - snapshot->last_data_ms) > IMU_DATA_STALE_MS)
  {
    snapshot->valid = false;
  }
}

#endif /* APP_USE_BNO08X */
