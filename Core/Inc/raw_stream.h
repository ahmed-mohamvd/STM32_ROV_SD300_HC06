#ifndef RAW_STREAM_H
#define RAW_STREAM_H

/*
 * Raw sensor / PID-internals stream for the Jetson bench logger.
 *
 * Producers (sensor task, control task) push fixed-size records into a
 * FreeRTOS queue without ever blocking. A dedicated low-priority task formats
 * them as ASCII lines and sends them on the comm UART, sharing the existing TX
 * mutex with telemetry, so control timing is never affected. If the UART is
 * too slow the queue fills and records are dropped (counted in dr=).
 *
 * Lines (all integers, t = STM32 HAL tick in ms):
 *   RD t n d1 d2 p tc z st ok e rc ue dr
 *      MS5837 read attempt: sample count, raw ADC D1 (pressure) / D2 (temp),
 *      pressure Pa, temperature centi-degC, depth mm (pre-controller, the
 *      value the PID sees), service status, ok=1 if this read succeeded,
 *      I2C error count, bus recover count, comm UART error count, drops.
 *   RI t h r p ax ay az gx gy gz mx my mz c ok
 *      BNO055 read: heading/roll/pitch centi-deg, raw accel (1 m/s^2 = 100),
 *      raw gyro (1 dps = 16), raw mag (1 uT = 16), CALIB_STAT byte, ok flag.
 *      BNO08X build: same line, but ax ay az mx my mz c are always 0 (not
 *      measured), and h is relative to the IMU start, not to north.
 *   RP t sp z f v P I D u fl
 *      Depth PID update: setpoint mm, raw depth mm, filtered depth mm,
 *      velocity mm/s, P/I/D terms permille, output permille (after slew),
 *      flags: bit0 snapped-to-raw (jump >= MEASUREMENT_JUMP_M), bit1 failsafe,
 *      bit2 over-depth cutoff, bit3 update rejected (bad input).
 *   RC t st cmd
 *      Command received from the laptop. t = receive time. st = ok, bad (value
 *      out of range), busy, unknown, crc, err. cmd = the text with every space
 *      or comma replaced by '_'. The laptop repeats its binary COMMAND frame
 *      all the time, so a frame is logged only when its content changes:
 *      CONNECT, ESTOP, CLEAR, ARM, DISARM, DEPTH_<m>, HOLD_OFF, AXES joined
 *      with '+'.
 *   RM t arm es lk mode hold m1..m8 hv
 *      10 Hz motor state: armed, emergency stop, command link ok, active mode
 *      name, depth hold active, commanded PWM us (m8 before its ESC gain, same
 *      as the MOT line), vertical command permille (+ = dive direction as in u).
 *
 * ASCII control: "RAW ON" / "RAW OFF" / "RAW" (reply: "RAW ON|OFF dr=<n>").
 */

#include "FreeRTOS.h"
#include "semphr.h"
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  RAW_REC_DEPTH = 1,
  RAW_REC_IMU = 2,
  RAW_REC_DEPTH_PID = 3,
  RAW_REC_COMMAND = 4,
  RAW_REC_MOTORS = 5
} RawRecordType_t;

typedef struct
{
  uint32_t sample_count;
  uint32_t d1;
  uint32_t d2;
  int32_t pressure_pa;
  int16_t temperature_cdeg;
  int32_t depth_mm;
  int8_t status;
  uint8_t ok;
  uint16_t i2c_errors;
  uint16_t bus_recovers;
} RawDepth_t;

typedef struct
{
  int16_t heading_cdeg;
  int16_t roll_cdeg;
  int16_t pitch_cdeg;
  int16_t acc[3];
  int16_t gyr[3];
  int16_t mag[3];
  uint8_t calib;
  uint8_t ok;
} RawImu_t;

typedef struct
{
  int32_t setpoint_mm;
  int32_t raw_mm;
  int32_t filtered_mm;
  int16_t velocity_mmps;
  int16_t p;
  int16_t i;
  int16_t d;
  int16_t out;
  uint8_t flags;
} RawDepthPid_t;

#define RAW_CMD_TEXT_SIZE       41U   /* 40 characters + NUL */

typedef enum
{
  RAW_CMD_OK = 0,
  RAW_CMD_BAD,
  RAW_CMD_BUSY,
  RAW_CMD_UNKNOWN,
  RAW_CMD_CRC,
  RAW_CMD_ERROR
} RawCommandStatus_t;

typedef struct
{
  uint8_t status;                 /* RawCommandStatus_t */
  char text[RAW_CMD_TEXT_SIZE];
} RawCommand_t;

typedef struct
{
  const char *mode;               /* must point to a string constant */
  uint16_t pwm[8];
  int16_t heave;
  uint8_t armed;
  uint8_t estop;
  uint8_t link;
  uint8_t hold;
} RawMotors_t;

typedef struct
{
  uint8_t type;
  uint32_t t_ms;
  union
  {
    RawDepth_t depth;
    RawImu_t imu;
    RawDepthPid_t pid;
    RawCommand_t cmd;
    RawMotors_t motors;
  } u;
} RawRecord_t;

#define RAW_PID_FLAG_SNAPPED    0x01U
#define RAW_PID_FLAG_FAILSAFE   0x02U
#define RAW_PID_FLAG_OVERDEPTH  0x04U
#define RAW_PID_FLAG_REJECTED   0x08U

/* Call once from MX_FREERTOS_Init after the TX mutex/semaphore exist. */
void RawStream_Init(UART_HandleTypeDef *uart,
                    SemaphoreHandle_t tx_mutex,
                    SemaphoreHandle_t tx_done);
void RawStream_SetEnabled(bool enabled);
bool RawStream_IsEnabled(void);
uint32_t RawStream_GetDrops(void);

/* Never blocks; safe from any task (not from ISRs). */
void RawStream_Push(RawRecord_t *record);
void RawStream_PushDepth(const RawDepth_t *depth);
/* Logs one received command (copied and sanitised here). One caller task only. */
void RawStream_PushCommand(const char *text, RawCommandStatus_t status,
                           uint32_t received_ms);

/* JETSON_LOG=1 build only: call from HAL_UART_TxCpltCallback for USART6. */
void RawStream_UartTxCpltFromISR(void);

/* Comm UART receive errors (noise / parity / overrun), shown as ue= in RD. */
extern volatile uint32_t g_comm_uart_error_count;

#endif /* RAW_STREAM_H */
