#include "raw_stream.h"

#include "app_mode.h"
#include "cmsis_os2.h"
#include "queue.h"
#include "task.h"
#include <stddef.h>
#include <string.h>
#include "rtt_link.h"   /* last: may redirect HAL_UART_Transmit* (RTT=1 only) */

#define RAW_QUEUE_LENGTH      48U
#define RAW_TASK_STACK_WORDS 320U
#define RAW_TX_BUFFER_SIZE   384U
#define RAW_LINE_MAX         160U
#define RAW_MUTEX_WAIT_MS    100U

volatile uint32_t g_comm_uart_error_count = 0U;

static UART_HandleTypeDef *rawUart;
static SemaphoreHandle_t rawTxMutex;
static SemaphoreHandle_t rawTxDone;
static QueueHandle_t rawQueue;
static volatile bool rawEnabled = (APP_RAW_STREAM_DEFAULT_ON != 0U);
static volatile uint32_t rawDrops;

static StaticQueue_t rawQueueControl;
static uint8_t rawQueueStorage[RAW_QUEUE_LENGTH * sizeof(RawRecord_t)];
static StaticTask_t rawTaskControl;
static StackType_t rawTaskStack[RAW_TASK_STACK_WORDS];
static char rawTxBuffer[RAW_TX_BUFFER_SIZE];

static size_t Raw_PutStr(char *buf, size_t i, const char *s)
{
  while (*s != '\0')
  {
    buf[i++] = *s++;
  }
  return i;
}

static size_t Raw_PutU(char *buf, size_t i, uint32_t v)
{
  char digits[10];
  size_t n = 0U;

  do
  {
    digits[n++] = (char)('0' + (v % 10U));
    v /= 10U;
  } while ((v != 0U) && (n < sizeof(digits)));
  while (n > 0U)
  {
    buf[i++] = digits[--n];
  }
  return i;
}

static size_t Raw_PutI(char *buf, size_t i, int32_t v)
{
  if (v < 0)
  {
    buf[i++] = '-';
    return Raw_PutU(buf, i, (uint32_t)(-(int64_t)v));
  }
  return Raw_PutU(buf, i, (uint32_t)v);
}

/* " key=value" */
static size_t Raw_KI(char *buf, size_t i, const char *key, int32_t v)
{
  buf[i++] = ' ';
  i = Raw_PutStr(buf, i, key);
  buf[i++] = '=';
  return Raw_PutI(buf, i, v);
}

static size_t Raw_KU(char *buf, size_t i, const char *key, uint32_t v)
{
  buf[i++] = ' ';
  i = Raw_PutStr(buf, i, key);
  buf[i++] = '=';
  return Raw_PutU(buf, i, v);
}

static size_t Raw_Format(char *buf, const RawRecord_t *r)
{
  size_t i = 0U;

  switch (r->type)
  {
    case RAW_REC_DEPTH:
      i = Raw_PutStr(buf, i, "RD");
      i = Raw_KU(buf, i, "t", r->t_ms);
      i = Raw_KU(buf, i, "n", r->u.depth.sample_count);
      i = Raw_KU(buf, i, "d1", r->u.depth.d1);
      i = Raw_KU(buf, i, "d2", r->u.depth.d2);
      i = Raw_KI(buf, i, "p", r->u.depth.pressure_pa);
      i = Raw_KI(buf, i, "tc", r->u.depth.temperature_cdeg);
      i = Raw_KI(buf, i, "z", r->u.depth.depth_mm);
      i = Raw_KI(buf, i, "st", r->u.depth.status);
      i = Raw_KU(buf, i, "ok", r->u.depth.ok);
      i = Raw_KU(buf, i, "e", r->u.depth.i2c_errors);
      i = Raw_KU(buf, i, "rc", r->u.depth.bus_recovers);
      i = Raw_KU(buf, i, "ue", g_comm_uart_error_count);
      i = Raw_KU(buf, i, "dr", rawDrops);
      break;

    case RAW_REC_IMU:
      i = Raw_PutStr(buf, i, "RI");
      i = Raw_KU(buf, i, "t", r->t_ms);
      i = Raw_KI(buf, i, "h", r->u.imu.heading_cdeg);
      i = Raw_KI(buf, i, "r", r->u.imu.roll_cdeg);
      i = Raw_KI(buf, i, "p", r->u.imu.pitch_cdeg);
      i = Raw_KI(buf, i, "ax", r->u.imu.acc[0]);
      i = Raw_KI(buf, i, "ay", r->u.imu.acc[1]);
      i = Raw_KI(buf, i, "az", r->u.imu.acc[2]);
      i = Raw_KI(buf, i, "gx", r->u.imu.gyr[0]);
      i = Raw_KI(buf, i, "gy", r->u.imu.gyr[1]);
      i = Raw_KI(buf, i, "gz", r->u.imu.gyr[2]);
      i = Raw_KI(buf, i, "mx", r->u.imu.mag[0]);
      i = Raw_KI(buf, i, "my", r->u.imu.mag[1]);
      i = Raw_KI(buf, i, "mz", r->u.imu.mag[2]);
      i = Raw_KU(buf, i, "c", r->u.imu.calib);
      i = Raw_KU(buf, i, "ok", r->u.imu.ok);
      break;

    case RAW_REC_DEPTH_PID:
      i = Raw_PutStr(buf, i, "RP");
      i = Raw_KU(buf, i, "t", r->t_ms);
      i = Raw_KI(buf, i, "sp", r->u.pid.setpoint_mm);
      i = Raw_KI(buf, i, "z", r->u.pid.raw_mm);
      i = Raw_KI(buf, i, "f", r->u.pid.filtered_mm);
      i = Raw_KI(buf, i, "v", r->u.pid.velocity_mmps);
      i = Raw_KI(buf, i, "P", r->u.pid.p);
      i = Raw_KI(buf, i, "I", r->u.pid.i);
      i = Raw_KI(buf, i, "D", r->u.pid.d);
      i = Raw_KI(buf, i, "u", r->u.pid.out);
      i = Raw_KU(buf, i, "fl", r->u.pid.flags);
      break;

    case RAW_REC_COMMAND:
    {
      static const char *const statusNames[] = {
        "ok", "bad", "busy", "unknown", "crc", "err"
      };
      uint8_t status = r->u.cmd.status;

      if (status > (uint8_t)RAW_CMD_ERROR)
      {
        status = (uint8_t)RAW_CMD_ERROR;
      }
      i = Raw_PutStr(buf, i, "RC");
      i = Raw_KU(buf, i, "t", r->t_ms);
      i = Raw_PutStr(buf, i, " st=");
      i = Raw_PutStr(buf, i, statusNames[status]);
      i = Raw_PutStr(buf, i, " cmd=");
      i = Raw_PutStr(buf, i, r->u.cmd.text);
      break;
    }

    case RAW_REC_MOTORS:
    {
      char key[3] = {'m', '1', '\0'};
      uint8_t motor;

      i = Raw_PutStr(buf, i, "RM");
      i = Raw_KU(buf, i, "t", r->t_ms);
      i = Raw_KU(buf, i, "arm", r->u.motors.armed);
      i = Raw_KU(buf, i, "es", r->u.motors.estop);
      i = Raw_KU(buf, i, "lk", r->u.motors.link);
      i = Raw_PutStr(buf, i, " mode=");
      i = Raw_PutStr(buf, i, r->u.motors.mode);
      i = Raw_KU(buf, i, "hold", r->u.motors.hold);
      for (motor = 0U; motor < 8U; ++motor)
      {
        key[1] = (char)('1' + motor);
        i = Raw_KU(buf, i, key, r->u.motors.pwm[motor]);
      }
      i = Raw_KI(buf, i, "hv", r->u.motors.heave);
      break;
    }

    default:
      return 0U;
  }

  buf[i++] = '\r';
  buf[i++] = '\n';
  return i;
}

static void Raw_Transmit(size_t length)
{
  /* 11 bits per byte (8 data + parity + stop + start ~= 11 incl. margin). */
  uint32_t timeoutMs =
      (uint32_t)((length * 11U * 1000U) / APP_RAW_STREAM_BAUD) + 20U;

  if (xSemaphoreTake(rawTxMutex, pdMS_TO_TICKS(RAW_MUTEX_WAIT_MS)) != pdTRUE)
  {
    rawDrops += 1U;
    return;
  }

  (void)xSemaphoreTake(rawTxDone, 0U);
  if (HAL_UART_Transmit_IT(rawUart, (uint8_t *)rawTxBuffer,
                           (uint16_t)length) == HAL_OK)
  {
    if (xSemaphoreTake(rawTxDone, pdMS_TO_TICKS(timeoutMs)) != pdTRUE)
    {
      (void)HAL_UART_AbortTransmit(rawUart);
    }
  }
  (void)xSemaphoreGive(rawTxMutex);
}

static void RawStream_Task(void *argument)
{
  RawRecord_t record;
  size_t used;

  (void)argument;

  for (;;)
  {
    if (xQueueReceive(rawQueue, &record, portMAX_DELAY) != pdPASS)
    {
      continue;
    }

    used = 0U;
    do
    {
      if (rawEnabled)
      {
        used += Raw_Format(&rawTxBuffer[used], &record);
      }
    } while (((RAW_TX_BUFFER_SIZE - used) >= RAW_LINE_MAX) &&
             (xQueueReceive(rawQueue, &record, 0U) == pdPASS));

    if (used > 0U)
    {
      Raw_Transmit(used);
    }
  }
}

void RawStream_Init(UART_HandleTypeDef *uart,
                    SemaphoreHandle_t tx_mutex,
                    SemaphoreHandle_t tx_done)
{
  rawUart = uart;
  rawTxMutex = tx_mutex;
  rawTxDone = tx_done;
  rawDrops = 0U;

  rawQueue = xQueueCreateStatic(RAW_QUEUE_LENGTH, sizeof(RawRecord_t),
                                rawQueueStorage, &rawQueueControl);
  if (rawQueue == NULL)
  {
    return;
  }

  /* Same level as the sensor/telemetry tasks (osPriorityLow), well below the
   * control task. It mostly sleeps on the queue or on TX-complete. */
  (void)xTaskCreateStatic(RawStream_Task, "rawStream", RAW_TASK_STACK_WORDS,
                          NULL, (UBaseType_t)osPriorityLow, rawTaskStack,
                          &rawTaskControl);
}

void RawStream_SetEnabled(bool enabled)
{
  rawEnabled = enabled;
}

bool RawStream_IsEnabled(void)
{
  return rawEnabled;
}

uint32_t RawStream_GetDrops(void)
{
  return rawDrops;
}

static void Raw_Enqueue(const RawRecord_t *record)
{
  if ((rawQueue == NULL) || (record == NULL) || (!rawEnabled))
  {
    return;
  }

  if (xQueueSend(rawQueue, record, 0U) != pdPASS)
  {
    rawDrops += 1U;
  }
}

void RawStream_Push(RawRecord_t *record)
{
  if (record == NULL)
  {
    return;
  }

  record->t_ms = HAL_GetTick();
  Raw_Enqueue(record);
}

void RawStream_PushCommand(const char *text, RawCommandStatus_t status,
                           uint32_t received_ms)
{
  /* static: keeps the small uartTask stack free (single caller task). */
  static RawRecord_t record;
  size_t i;
  char ch;

  if (text == NULL)
  {
    return;
  }
  record.type = (uint8_t)RAW_REC_COMMAND;
  record.t_ms = received_ms;
  record.u.cmd.status = (uint8_t)status;
  for (i = 0U; (i < (RAW_CMD_TEXT_SIZE - 1U)) && (text[i] != '\0'); ++i)
  {
    ch = text[i];
    record.u.cmd.text[i] =
        ((ch > ' ') && (ch <= '~') && (ch != ',') && (ch != '"')) ? ch : '_';
  }
  record.u.cmd.text[i] = '\0';
  Raw_Enqueue(&record);
}

void RawStream_UartTxCpltFromISR(void)
{
  BaseType_t woken = pdFALSE;

  if (rawTxDone != NULL)
  {
    (void)xSemaphoreGiveFromISR(rawTxDone, &woken);
  }
  portYIELD_FROM_ISR(woken);
}

void RawStream_PushDepth(const RawDepth_t *depth)
{
  RawRecord_t record;

  if (depth == NULL)
  {
    return;
  }
  record.type = (uint8_t)RAW_REC_DEPTH;
  record.u.depth = *depth;
  RawStream_Push(&record);
}
