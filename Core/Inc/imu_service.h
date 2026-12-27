#ifndef IMU_SERVICE_H
#define IMU_SERVICE_H

/*
 * BNO08X heading / attitude service (replaces the BNO055 path).
 *
 * The IMU has its own low-priority task and is the only user of I2C1, so a
 * missing or hung IMU never delays depth, control, the link or motor stop.
 *
 * There is no magnetometer: heading is 0 when the IMU starts, NOT north, and
 * it starts again from 0 after every IMU restart.
 */

#include <stdbool.h>
#include <stdint.h>

/* The one place that sets the heading sign, for yaw AND yaw rate.
 * +1 = keep the BNO08X sign: counter-clockwise positive seen from above.
 * The old BNO055 code computed its yaw from the quaternion with the same
 * formula, so the controller (APP_YAW_HOLD_DIRECTION = -1) already expects
 * counter-clockwise positive. Change to -1 only if a hand test shows that yaw
 * goes DOWN when the ROV is turned LEFT. */
#define IMU_YAW_SIGN              (+1)

/* Older data than this is not valid. */
#define IMU_DATA_STALE_MS         200U

typedef enum
{
  IMU_SERVICE_STARTING = 0,
  IMU_SERVICE_RUNNING,
  IMU_SERVICE_NOT_FOUND,      /* nothing answers on PB6/PB7           */
  IMU_SERVICE_NO_START,       /* answers, but does not boot           */
  IMU_SERVICE_CONFIG_FAILED   /* boots, but refuses the report set-up */
} ImuServiceStatus_t;

typedef struct
{
  ImuServiceStatus_t status;
  bool detected;              /* the chip answered on I2C                  */
  bool running;               /* started and sending; false while retrying */
  bool valid;                 /* values are fresh and may be used          */
  uint32_t yaw_epoch;         /* +1 each time the heading zero is lost     */
  uint32_t sample_count;
  uint32_t last_data_ms;
  float yaw_deg;              /* -180..180, sign set by IMU_YAW_SIGN       */
  float yaw_rate_dps;         /* same sign as yaw_deg                      */
  float roll_deg;
  float pitch_deg;
  float gyro_dps[3];          /* raw, sensor axes, no sign change          */
} ImuSnapshot_t;

/* Creates the task (static memory). Returns at once; never waits for the IMU. */
bool ImuService_Start(void);

/* Safe from any task. */
void ImuService_GetSnapshot(ImuSnapshot_t *snapshot);

#endif /* IMU_SERVICE_H */
