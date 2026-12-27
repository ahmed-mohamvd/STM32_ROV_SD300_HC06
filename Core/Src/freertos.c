/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_mode.h"
#include "comm_interface.h"
#include "comm_encoder.h"
#include "comm_encoder_selftest.h"
#include "comm_parser.h"
#include "comm_parser_selftest.h"
#include "depth_controller.h"
#include "depth_sensor_service.h"
#include "pid_controller.h"
#include "yaw_controller.h"
#include "pitch_controller.h"
#include "kalman_1d.h"
#include "raw_stream.h"
#include "i2c.h"
#if APP_USE_BNO08X
#include "imu_service.h"
#elif APP_USE_BNO055
#include "bno055.h"
#else
#include "mpu6050.h"
#endif
#include "movement.h"
#include "usart.h"
#include "queue.h"
#include "semphr.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "rtt_link.h"   /* last: may redirect HAL_UART_Transmit* (RTT=1 only) */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint8_t motor_index;
  int8_t direction;
} MotorTestRequest_t;

typedef struct
{
  float kp;
  float ki;
  float kd;
} PidTuneRequest_t;

/* dtune <hover_permille> <deadband_m> <dive_boost_us> <rise_boost_us> */
typedef struct
{
  float hover_permille;
  float deadband_m;
  float dive_boost_us;
  float rise_boost_us;
} DepthTuneRequest_t;

typedef enum
{
  MOTION_MODE_OFF = 0,
  MOTION_MODE_FORWARD = 1,
  MOTION_MODE_BACKWARD = 2,
  MOTION_MODE_YAW_TURN = 3,      /* YAW180 / LEFT / RIGHT (closed loop) */
  MOTION_MODE_STRAFE_LEFT = 4,   /* sideways + heading lock */
  MOTION_MODE_STRAFE_RIGHT = 5,
  MOTION_MODE_CRUISE = 6,        /* forward + heading PID (straight line) */
  MOTION_MODE_CRUISE_BACK = 7,   /* backward + heading PID */
  MOTION_MODE_HEADING_HOLD = 8,  /* yaw PID only — home tuning, no surge */
  MOTION_MODE_OPEN_YAW = 9,      /* open-loop yaw (video hardcoded turn) */
  MOTION_MODE_PITCH_HOLD = 10,   /* pitch PID only — tip hull, no surge/yaw */
  MOTION_MODE_OMNI = 11          /* timed surge + sway + yaw mix */
} MotionMode_t;

#if APP_VIDEO_MISSION_ENABLED
typedef enum
{
  VIDEO_PHASE_IDLE = 0,
  VIDEO_PHASE_DEPTH_SETTLE = 1,  /* wait for depth band, then latch yaw */
  VIDEO_PHASE_OUTBOUND = 2,      /* cruise forward for leg time */
  VIDEO_PHASE_TURN180 = 3,       /* IMU closed-loop 180 after outbound */
  VIDEO_PHASE_RETURN = 4,        /* cruise forward back toward start */
  VIDEO_PHASE_HARD_TURN = 5,     /* timed open-loop yaw (no IMU 180) */
  VIDEO_PHASE_POST_TURN_SETTLE = 6, /* quiet, then latch NEW IMU heading */
  VIDEO_PHASE_START_DELAY = 7    /* motors quiet on surface before dive */
} VideoPhase_t;
#endif

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SENSOR_TASK_PERIOD_MS          10U
#define IMU_SAMPLE_PERIOD_MS           20U
#define IMU_STALE_TIMEOUT_MS          500U
#define MAG_SAMPLE_PERIOD_MS           20U
#define MAG_STALE_TIMEOUT_MS          500U
#define SENSOR_FAULT_TIMEOUT_MS      2000U
#define SENSOR_RETRY_PERIOD_MS       1000U
#define SENSOR_I2C_RECOVER_TIMEOUT_MS 1500U
#define SENSOR_I2C_RECOVER_PERIOD_MS  3000U
#define CONTROL_SAFETY_PERIOD_MS       20U
/* BT can glitch for >0.5 s; keep link "ok" a bit longer before failsafe. */
#define COMMAND_LINK_TIMEOUT_MS       2000U
#define SINGLE_MOTOR_TEST_DURATION_MS  2500U
#define DEPTH_PID_GAIN_MAX             50.0f

#if APP_COMM_USE_HC06
#define COMM_UART_HANDLE              huart1
#define COMM_UART_TX_TIMEOUT_MS       100U
#else
#define COMM_UART_HANDLE              huart6
#define COMM_UART_TX_TIMEOUT_MS        20U
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static QueueHandle_t commUartRxQueueHandle;
static QueueHandle_t motorTestQueueHandle;
static QueueHandle_t pidTuneQueueHandle;
static QueueHandle_t depthTuneQueueHandle;

/* dstat: depth-hold health counters (survive link loss; RAM only).
 * Written by controlSafetyTask; uartTask copies under a critical section. */
typedef struct
{
  uint32_t base_samples;
  uint32_t base_errors;
  uint32_t base_recovers;
  uint32_t base_frozen;
  uint32_t dropouts;
  uint32_t longest_dropout_ms;
  uint32_t fallback_ms;
  uint32_t overdepth_events;
  uint32_t failsafe_events;
  int32_t max_depth_mm;
  int32_t min_depth_mm;
  uint32_t dropout_start_ms;
  uint8_t in_dropout;
  uint8_t depth_seen;
  uint8_t failsafe_now;
} DepthStats_t;
static DepthStats_t s_depthStats;
static volatile uint8_t depthStatsClearRequest = 1U;
/* "CLK=HSI" becomes "CLK=HSE" at boot when the 25 MHz crystal is in use. */
static char s_fwVersionLine[] =
    "FW " APP_FW_VERSION_NAME " " __DATE__ " " __TIME__ " CLK=HSI\r\n";
/* Mirrored live gains for ASCII "PID" queries from uartTask. */
static volatile float liveDepthPidKp = APP_DEPTH_HOLD_KP;
static volatile float liveDepthPidKi = APP_DEPTH_HOLD_KI;
static volatile float liveDepthPidKd = APP_DEPTH_HOLD_KD;
/* Same for "DTUNE" (uartTask writes them after queueing a change). */
static DepthTuneRequest_t liveDepthTune = {
  .hover_permille = (float)APP_DEPTH_HOLD_HOVER_BIAS_PERMILLE,
  .deadband_m = APP_DEPTH_HOLD_ERROR_DEADBAND_M,
  .dive_boost_us = APP_DEPTH_HOLD_PWM_BOOST_US,
  .rise_boost_us = APP_DEPTH_HOLD_RISE_BOOST_US
};
/* Open-loop vertical force: 0=off, +1=rise (up), -1=dive (down). */
static volatile int8_t verticalForceMode = 0;
#if APP_MOTION_MODES_ENABLED
static volatile uint8_t motionMode = (uint8_t)MOTION_MODE_OFF;
static volatile uint8_t yawTurnStartRequest = 0U;
/* Latch current mag yaw once when forward/back/strafe starts. */
static volatile uint8_t headingHoldStartRequest = 0U;
#if APP_PITCH_HOLD_ENABLED
static volatile uint8_t pitchHoldStartRequest = 0U;
static volatile int8_t livePitchDirection = (int8_t)APP_PITCH_HOLD_DIRECTION;
#endif
/* Requested yaw turn, degrees; > 0 = right (clockwise), < 0 = left. */
static volatile float yawTurnDeltaDeg = 180.0f;
/* Heading polarity: +1 if measured yaw grows when turning right. */
static volatile int8_t liveYawDirection = (int8_t)APP_YAW_HOLD_DIRECTION;
/* Keep any motion mode alive across Bluetooth drop (pool). */
static volatile uint8_t motionMissionLatched = 0U;
/* 1 = waiting for depth settle before yaw latch + surge. */
static volatile uint8_t cruiseAwaitDepthSettle = 0U;
/* OMNI move: uartTask writes all of these in one critical section. */
static volatile int16_t omniSurgePermille = 0;
static volatile int16_t omniSwayPermille = 0;
static volatile int16_t omniYawPermille = 0;   /* 0 = lock the heading */
static volatile uint32_t omniDurationMs = 0U;
static volatile uint8_t omniStartPending = 0U; /* control task stamps start */
#if APP_VIDEO_MISSION_ENABLED
static volatile uint8_t videoPhase = (uint8_t)VIDEO_PHASE_IDLE;
static volatile uint32_t videoLegDurationMs = 0U;
static volatile int32_t videoDepthSetpointMm = 0;
static volatile uint8_t videoDepthRequest = 0U;
/* 1 = open-loop timed yaw turn; 0 = IMU YAW180 path. */
static volatile uint8_t videoUseHardTurn = 0U;
static volatile uint32_t videoHardTurnMs = 0U;
static volatile int16_t videoHardYawPermille =
    (int16_t)APP_VIDEO_HC_DEFAULT_YAW_PERMILLE;
static volatile uint32_t videoPostSettleMs =
    (uint32_t)(APP_VIDEO_HC_DEFAULT_SETTLE_S * 1000.0f);
/* 1 = RETURN leg must StartHold a NEW yaw before surge resumes. */
static volatile uint8_t videoReturnHeadingPending = 0U;
/* 1 = UART task just started a mission; control task stamps delay start. */
static volatile uint8_t videoStartPending = 0U;
#endif
#endif
/* Last PWM values (us) sent to M1..M8, shown by the GUI via "MOT" lines. */
static volatile uint16_t motorPwmSnapshot[8] =
    {1500U, 1500U, 1500U, 1500U, 1500U, 1500U, 1500U, 1500U};
/* Live yaw-hold debug for the PC (YAWDBG lines). */
static volatile uint8_t yawDbgActive = 0U;
static volatile int16_t yawDbgTargetCdeg = 0;
static volatile int16_t yawDbgMeasuredCdeg = 0;
static volatile int16_t yawDbgErrorCdeg = 0;
static volatile int16_t yawDbgCmdPermille = 0;
/* Live depth-hold debug for the PC (DEPTHDBG lines). */
static volatile uint8_t depthDbgActive = 0U;
static volatile int32_t depthDbgSetMm = 0;
static volatile int32_t depthDbgMeasMm = 0;
static volatile int32_t depthDbgErrMm = 0;
static volatile int16_t depthDbgHeavePermille = 0;
/* IMU raw for logging: accel milli-g, gyro centi-deg/s, attitude cdeg. */
static volatile int16_t imuDbgAccelXMg = 0;
static volatile int16_t imuDbgAccelYMg = 0;
static volatile int16_t imuDbgAccelZMg = 0;
static volatile int16_t imuDbgGyroXCdps = 0;
static volatile int16_t imuDbgGyroYCdps = 0;
static volatile int16_t imuDbgGyroZCdps = 0;
static volatile int16_t imuDbgRollCdeg = 0;
static volatile int16_t imuDbgPitchCdeg = 0;
static QueueHandle_t yawPidTuneQueueHandle;
static volatile float liveYawPidKp = APP_YAW_HOLD_KP;
static volatile float liveYawPidKi = APP_YAW_HOLD_KI;
static volatile float liveYawPidKd = APP_YAW_HOLD_KD;
#if APP_PITCH_HOLD_ENABLED
static QueueHandle_t pitchPidTuneQueueHandle;
static volatile float livePitchPidKp = APP_PITCH_HOLD_KP;
static volatile float livePitchPidKi = APP_PITCH_HOLD_KI;
static volatile float livePitchPidKd = APP_PITCH_HOLD_KD;
#endif
static uint8_t commUartRxByte;
static SemaphoreHandle_t commUartTxMutexHandle;
static SemaphoreHandle_t commUartTxDoneSemaphoreHandle;
static osThreadId_t telemetryTaskHandle;
static osThreadId_t sensorTaskHandle;
static osThreadId_t controlSafetyTaskHandle;
#if APP_USE_BNO08X
/* The BNO08X lives in imu_service.c. */
#elif APP_USE_BNO055
static BNO055_t bno055;
#else
extern MPU6050_t mpu6050;
static HW290_Magnetometer_t hw290Magnetometer;
#endif
static const osThreadAttr_t telemetryTaskAttributes = {
  .name = "telemetryTask",
  .stack_size = 256U * 4U,
  .priority = (osPriority_t)osPriorityLow,
};
static const osThreadAttr_t sensorTaskAttributes = {
  .name = "sensorTask",
  .stack_size = 512U * 4U,
  .priority = (osPriority_t)osPriorityLow,
};
static const osThreadAttr_t controlSafetyTaskAttributes = {
  .name = "controlSafetyTask",
  .stack_size = 512U * 4U,
  .priority = (osPriority_t)osPriorityAboveNormal,
};

/* USER CODE END Variables */
/* Definitions for ledTask */
osThreadId_t ledTaskHandle;
const osThreadAttr_t ledTask_attributes = {
  .name = "ledTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for uartTask */
osThreadId_t uartTaskHandle;
const osThreadAttr_t uartTask_attributes = {
  .name = "uartTask",
  /* 256 words overflowed (PID / DSTAT text formatting) and froze the board. */
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void StartTelemetryTask(void *argument);
#if APP_RAW_STREAM_ENABLED
static bool DescribeCommandFrame(const ControlCommand_t *now, char *text,
                                 size_t size);
static const char *ActiveModeName(bool motor_test, bool depth_hold);
#endif
static void StartSensorTask(void *argument);
static void StartControlSafetyTask(void *argument);
static void CommTest_UART_SendText(const uint8_t *data, uint16_t length);
static void CommTest_UART_SendTextPatient(const uint8_t *data,
                                          uint16_t length);
static bool ParseFloatToken(const char *text, float *out_value,
                            const char **end_out);
static bool ParseTurnCommand(const char *command, const char *name,
                             float *deg_out);
static bool ParseOmniCommand(const char *command, float values[4],
                             bool *valid);
#if APP_VIDEO_MISSION_ENABLED
static bool ParseStartVideoCommand(const char *command, float *depth_m,
                                   float *time_s);
static bool ParseVideoHardCodedCommand(const char *command, float *depth_m,
                                       float *leg_s, float *turn_s,
                                       float *yaw_permille, float *settle_s);
static void VideoMission_Clear(void);
#endif
static bool ParseDepthPidCommand(const char *command,
                                 bool *has_values,
                                 PidTuneRequest_t *values);
static bool ParseYawPidCommand(const char *command,
                               bool *has_values,
                               PidTuneRequest_t *values);
#if APP_PITCH_HOLD_ENABLED
static bool ParsePitchPidCommand(const char *command,
                                 bool *has_values,
                                 PidTuneRequest_t *values);
static void SendPitchPidGainsMessage(float kp, float ki, float kd);
#endif
static void SendDepthPidGainsMessage(float kp, float ki, float kd);
static bool ParseDepthTuneCommand(const char *command, bool *has_values,
                                  DepthTuneRequest_t *values);
static void SendDepthTuneMessage(const DepthTuneRequest_t *values);
static void SendDepthStatsMessage(void);
static void DepthStats_Tick(uint32_t now_ms, bool sample_ok,
                            int32_t depth_mm, bool failsafe_active);
static void SendYawPidGainsMessage(float kp, float ki, float kd);
static int16_t Sensor_DegreesToCentidegrees(float degrees);
static int32_t Sensor_MetresToMillimetres(float metres);
static bool Control_ImuUsable(const TelemetrySnapshot_t *telemetry,
                              uint16_t valid_flag, uint32_t now_ms);
#if APP_USE_BNO055
static float Sensor_Heading360ToYaw180(float heading_deg);
#endif
/* USER CODE END FunctionPrototypes */

void StartLedTask(void *argument);
void StartUartTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  if (ROV_ClockIsHse())
  {
    /* Last letter before "\r\n" and the end of the string. */
    s_fwVersionLine[sizeof(s_fwVersionLine) - 4U] = 'E';
  }

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* Protect the command and telemetry snapshots shared by RTOS tasks. */
  if (!CommInterface_Init())
  {
    Error_Handler();
  }

  /* Serialize diagnostic text and asynchronous telemetry on the selected UART. */
  commUartTxMutexHandle = xSemaphoreCreateMutex();
  if (commUartTxMutexHandle == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* The selected UART TX-complete interrupt wakes the telemetry task. */
  commUartTxDoneSemaphoreHandle = xSemaphoreCreateBinary();
  if (commUartTxDoneSemaphoreHandle == NULL)
  {
    Error_Handler();
  }
#if APP_RAW_STREAM_ENABLED
#if APP_JETSON_LOG_USART6
  /* Own UART (USART6 -> Jetson), own lock: never waits on the HC-06 link. */
  {
    static StaticSemaphore_t rawLogMutexBuf;
    static StaticSemaphore_t rawLogDoneBuf;
    RawStream_Init(&huart6, xSemaphoreCreateMutexStatic(&rawLogMutexBuf),
                   xSemaphoreCreateBinaryStatic(&rawLogDoneBuf));
  }
#else
  RawStream_Init(&COMM_UART_HANDLE, commUartTxMutexHandle,
                 commUartTxDoneSemaphoreHandle);
#endif
#endif
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* The selected UART interrupt puts received bytes here for uartTask. */
  commUartRxQueueHandle = xQueueCreate(128U, sizeof(uint8_t));
  motorTestQueueHandle = xQueueCreate(1U, sizeof(MotorTestRequest_t));
  pidTuneQueueHandle = xQueueCreate(1U, sizeof(PidTuneRequest_t));
  depthTuneQueueHandle = xQueueCreate(1U, sizeof(DepthTuneRequest_t));
  yawPidTuneQueueHandle = xQueueCreate(1U, sizeof(PidTuneRequest_t));
#if APP_PITCH_HOLD_ENABLED
  pitchPidTuneQueueHandle = xQueueCreate(1U, sizeof(PidTuneRequest_t));
#endif
  if ((commUartRxQueueHandle == NULL) || (motorTestQueueHandle == NULL) ||
      (pidTuneQueueHandle == NULL) || (yawPidTuneQueueHandle == NULL) ||
      (depthTuneQueueHandle == NULL)
#if APP_PITCH_HOLD_ENABLED
      || (pitchPidTuneQueueHandle == NULL)
#endif
     )
  {
    Error_Handler();
  }
#if APP_RTT_LINK
  RttLink_Init(commUartRxQueueHandle);
#endif
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ledTask */
  ledTaskHandle = osThreadNew(StartLedTask, NULL, &ledTask_attributes);

  /* creation of uartTask */
  uartTaskHandle = osThreadNew(StartUartTask, NULL, &uartTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  telemetryTaskHandle = osThreadNew(StartTelemetryTask, NULL,
                                    &telemetryTaskAttributes);
  if (telemetryTaskHandle == NULL)
  {
    Error_Handler();
  }

  controlSafetyTaskHandle = osThreadNew(StartControlSafetyTask, NULL,
                                        &controlSafetyTaskAttributes);
  if (controlSafetyTaskHandle == NULL)
  {
    Error_Handler();
  }

#if APP_SENSOR_TASK_ENABLED
  sensorTaskHandle = osThreadNew(StartSensorTask, NULL, &sensorTaskAttributes);
  if (sensorTaskHandle == NULL)
  {
    Error_Handler();
  }
#if APP_USE_BNO08X
  /* No Error_Handler: without the IMU the ROV still has depth and motors. */
  (void)ImuService_Start();
#endif
#endif
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartLedTask */
/**
  * @brief  Function implementing the ledTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartLedTask */
void StartLedTask(void *argument)
{
  /* USER CODE BEGIN StartLedTask */
  (void)argument;

  /* PC13 is the active-low LED on the Blackpill. */
  for(;;)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    osDelay(500U);
  }
  /* USER CODE END StartLedTask */
}

/* USER CODE BEGIN Header_StartUartTask */
/**
* @brief Function implementing the uartTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUartTask */
void StartUartTask(void *argument)
{
  /* USER CODE BEGIN StartUartTask */
  static const uint8_t readyMessage[] = "STM32 READY\r\n";
  static const uint8_t pongMessage[] = "PONG\r\n";
  static const uint8_t selfTestPassMessage[] = "SELFTEST PASS\r\n";
  static const uint8_t encoderTestPassMessage[] = "ENCODERTEST PASS\r\n";
  static const uint8_t mixerTestPassMessage[] = "MIXERTEST PASS\r\n";
  static const uint8_t pwmTestPassMessage[] = "PWMTEST PASS\r\n";
  static const uint8_t bootloaderMessage[] = "BOOTLOADER\r\n";
#if APP_SINGLE_MOTOR_TEST_ENABLED
  static const uint8_t motorTestQueuedMessage[] = "MOTORTEST QUEUED\r\n";
  static const uint8_t motorTestBusyMessage[] = "MOTORTEST BUSY\r\n";
  static uint8_t motorSignMessage[] = "MSIGN0+\r\n";
#endif
  static const uint8_t errorMessage[] = "UNKNOWN\r\n";
  static const uint8_t commandCrcError[] = "CMD ERROR CRC\r\n";
  static const uint8_t commandVersionError[] = "CMD ERROR VERSION\r\n";
  static const uint8_t commandTypeError[] = "CMD ERROR TYPE\r\n";
  static const uint8_t commandLengthError[] = "CMD ERROR LENGTH\r\n";
  static const uint8_t commandRangeError[] = "CMD ERROR RANGE\r\n";
  static const uint8_t commandStoreError[] = "CMD ERROR STORE\r\n";
  uint8_t selfTestFailureMessage[] = "SELFTEST FAIL 0\r\n";
  uint8_t encoderTestFailureMessage[] = "ENCODERTEST FAIL 0\r\n";
  uint8_t mixerTestFailureMessage[] = "MIXERTEST FAIL 0\r\n";
  uint8_t pwmTestFailureMessage[] = "PWMTEST FAIL 0\r\n";
  uint8_t commandOkMessage[] = "CMD OK SEQ=00\r\n";
  static const uint8_t pidBusyMessage[] = "PID BUSY\r\n";
  static const uint8_t pidBadMessage[] = "PID BAD\r\n";
  static const uint8_t riseMessage[] = "RISE ON\r\n";
  static const uint8_t diveMessage[] = "DIVE ON\r\n";
  static const uint8_t vstopMessage[] = "VSTOP\r\n";
  static const uint8_t fwdMessage[] = "FWD ON\r\n";
  static const uint8_t backMessage[] = "BACK ON\r\n";
  static const uint8_t cruiseMessage[] = "CRUISE ON\r\n";
  static const uint8_t cruiseBackMessage[] = "CRUISEBACK ON\r\n";
  static const uint8_t yawHoldMessage[] = "YAWHOLD ON\r\n";
#if APP_PITCH_HOLD_ENABLED
  static const uint8_t pitchHoldMessage[] = "PITCHHOLD ON\r\n";
  static uint8_t pitchDirMessage[] = "PITCHDIR+\r\n";
#endif
  static const uint8_t yaw180Message[] = "YAW180 ON\r\n";
#if APP_VIDEO_MISSION_ENABLED
  static const uint8_t videoStartMessage[] = "VIDEO START\r\n";
  static const uint8_t videoHcStartMessage[] = "VIDEOHC START\r\n";
  static const uint8_t videoBadMessage[] = "VIDEO BAD\r\n";
  float videoDepthM = 0.0f;
  float videoTimeS = 0.0f;
  float videoTurnS = 0.0f;
  float videoYawSpeed = 0.0f;
  float videoSettleS = 0.0f;
#endif
  static const uint8_t leftMessage[] = "LEFT ON\r\n";
  static const uint8_t rightMessage[] = "RIGHT ON\r\n";
  static const uint8_t strafeLeftMessage[] = "SLEFT ON\r\n";
  static const uint8_t strafeRightMessage[] = "SRIGHT ON\r\n";
  static const uint8_t omniMessage[] = "OMNI ON\r\n";
  static const uint8_t omniBadMessage[] = "OMNI BAD\r\n";
  float omniValues[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  bool omniValid = false;
  static uint8_t yawDirMessage[] = "YAWDIR+\r\n";
  static const uint8_t mstopMessage[] = "MSTOP\r\n";
  static const uint8_t yawPidBusyMessage[] = "YAWPID BUSY\r\n";
  static const uint8_t yawPidBadMessage[] = "YAWPID BAD\r\n";
  char command[72];
  size_t commandIndex = 0U;
  uint8_t receivedByte;
  CommParser_t binaryParser;
  ControlCommand_t receivedCommand;
  CommParseResult_t parseResult;
  PidTuneRequest_t pidTuneRequest;
  bool pidHasValues;
  DepthTuneRequest_t depthTuneRequest;
  bool yawPidHasValues;
  float turnDeg = APP_MOTION_TURN_DEFAULT_DEG;
#if APP_RAW_STREAM_ENABLED
  RawCommandStatus_t logStatus = RAW_CMD_OK;   /* for the RC log line only */
  uint32_t logReceivedMs = 0U;
#endif
#if APP_SINGLE_MOTOR_TEST_ENABLED
  MotorTestRequest_t motorTestRequest;
#endif

  (void)argument;

  if (commUartRxQueueHandle == NULL)
  {
    Error_Handler();
  }

  CommParser_Init(&binaryParser);

  if (HAL_UART_Receive_IT(&COMM_UART_HANDLE, &commUartRxByte, 1U) != HAL_OK)
  {
    Error_Handler();
  }

  CommTest_UART_SendText(readyMessage, sizeof(readyMessage) - 1U);
  CommTest_UART_SendTextPatient((const uint8_t *)s_fwVersionLine,
                                (uint16_t)(sizeof(s_fwVersionLine) - 1U));

  for(;;)
  {
    if (xQueueReceive(commUartRxQueueHandle, &receivedByte, portMAX_DELAY) != pdPASS)
    {
      continue;
    }

    /* Once 0xAA is seen, route all bytes to the binary packet parser until
       that frame is complete or rejected. ASCII PING/SELFTEST remain useful
       while the parser is waiting for a new binary frame. */
    if ((binaryParser.state != COMM_PARSER_WAIT_SOF_1) ||
        (receivedByte == COMM_SOF_1))
    {
      parseResult = CommParser_PushByte(&binaryParser, receivedByte,
                                        HAL_GetTick(), &receivedCommand);
      commandIndex = 0U;
#if APP_RAW_STREAM_ENABLED
      logStatus = RAW_CMD_OK;
      logReceivedMs = HAL_GetTick();
#endif

      if (parseResult == COMM_PARSE_COMMAND_READY)
      {
        uint16_t knownFlags = COMM_COMMAND_ARM_REQUEST |
                              COMM_COMMAND_DEPTH_HOLD_ENABLE |
                              COMM_COMMAND_EMERGENCY_STOP;
        bool commandInRange =
            ((receivedCommand.control_flags & (uint16_t)(~knownFlags)) == 0U) &&
            (receivedCommand.surge_permille >= -1000) &&
            (receivedCommand.surge_permille <= 1000) &&
            (receivedCommand.sway_permille >= -1000) &&
            (receivedCommand.sway_permille <= 1000) &&
            (receivedCommand.heave_permille >= -1000) &&
            (receivedCommand.heave_permille <= 1000) &&
            (receivedCommand.yaw_permille >= -1000) &&
            (receivedCommand.yaw_permille <= 1000);

        if (!commandInRange)
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BAD;
#endif
          CommTest_UART_SendText(commandRangeError,
                                 sizeof(commandRangeError) - 1U);
        }
        else if (!CommInterface_SetCommand(&receivedCommand,
                                           pdMS_TO_TICKS(10U)))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_ERROR;
#endif
          CommTest_UART_SendText(commandStoreError,
                                 sizeof(commandStoreError) - 1U);
        }
        else
        {
          static const char hexDigits[] = "0123456789ABCDEF";
          commandOkMessage[11] =
              (uint8_t)hexDigits[(receivedCommand.sequence >> 4) & 0x0FU];
          commandOkMessage[12] =
              (uint8_t)hexDigits[receivedCommand.sequence & 0x0FU];
          CommTest_UART_SendText(commandOkMessage,
                                 sizeof(commandOkMessage) - 1U);
        }
      }
      else if (parseResult == COMM_PARSE_ERROR_CRC)
      {
        CommTest_UART_SendText(commandCrcError,
                               sizeof(commandCrcError) - 1U);
      }
      else if (parseResult == COMM_PARSE_ERROR_VERSION)
      {
        CommTest_UART_SendText(commandVersionError,
                               sizeof(commandVersionError) - 1U);
      }
      else if (parseResult == COMM_PARSE_ERROR_TYPE)
      {
        CommTest_UART_SendText(commandTypeError,
                               sizeof(commandTypeError) - 1U);
      }
      else if (parseResult == COMM_PARSE_ERROR_LENGTH)
      {
        CommTest_UART_SendText(commandLengthError,
                               sizeof(commandLengthError) - 1U);
      }

#if APP_RAW_STREAM_ENABLED
      /* Log only; nothing here changes how the command is handled. */
      if (parseResult == COMM_PARSE_COMMAND_READY)
      {
        static char frameText[RAW_CMD_TEXT_SIZE];

        if (logStatus != RAW_CMD_OK)
        {
          RawStream_PushCommand("FRAME", logStatus, logReceivedMs);
        }
        else if (DescribeCommandFrame(&receivedCommand, frameText,
                                      sizeof(frameText)))
        {
          RawStream_PushCommand(frameText, RAW_CMD_OK, logReceivedMs);
        }
      }
      else if (parseResult == COMM_PARSE_ERROR_CRC)
      {
        RawStream_PushCommand("FRAME", RAW_CMD_CRC, logReceivedMs);
      }
      else if (parseResult != COMM_PARSE_NONE)
      {
        RawStream_PushCommand("FRAME", RAW_CMD_ERROR, logReceivedMs);
      }
#endif

      continue;
    }

    if (receivedByte == '\r')
    {
      continue;
    }

    if (receivedByte == '\n')
    {
      command[commandIndex] = '\0';
#if APP_RAW_STREAM_ENABLED
      logStatus = RAW_CMD_OK;
      logReceivedMs = HAL_GetTick();
#endif

      if (strcmp(command, "PING") == 0)
      {
        CommTest_UART_SendText(pongMessage, sizeof(pongMessage) - 1U);
      }
#if APP_RAW_STREAM_ENABLED
      else if ((strcmp(command, "RAW") == 0) ||
               (strcmp(command, "RAW ON") == 0) ||
               (strcmp(command, "RAW OFF") == 0))
      {
        char rawReply[40];
        int rawLen;

        if (strcmp(command, "RAW ON") == 0)
        {
          RawStream_SetEnabled(true);
        }
        else if (strcmp(command, "RAW OFF") == 0)
        {
          RawStream_SetEnabled(false);
        }
        rawLen = snprintf(rawReply, sizeof(rawReply), "RAW %s dr=%lu ue=%lu\r\n",
                          RawStream_IsEnabled() ? "ON" : "OFF",
                          (unsigned long)RawStream_GetDrops(),
                          (unsigned long)g_comm_uart_error_count);
        if (rawLen > 0)
        {
          CommTest_UART_SendText((const uint8_t *)rawReply, (uint16_t)rawLen);
        }
      }
#endif
      else if (strcmp(command, "SELFTEST") == 0)
      {
        uint8_t failedTest = CommParser_RunSelfTest();

        if (failedTest == 0U)
        {
          CommTest_UART_SendText(selfTestPassMessage,
                                 sizeof(selfTestPassMessage) - 1U);
        }
        else
        {
          selfTestFailureMessage[14] = (uint8_t)('0' + failedTest);
          CommTest_UART_SendText(selfTestFailureMessage,
                                 sizeof(selfTestFailureMessage) - 1U);
        }
      }
      else if (strcmp(command, "ENCODERTEST") == 0)
      {
        uint8_t failedTest = CommEncoder_RunSelfTest();

        if (failedTest == 0U)
        {
          CommTest_UART_SendText(encoderTestPassMessage,
                                 sizeof(encoderTestPassMessage) - 1U);
        }
        else
        {
          encoderTestFailureMessage[17] = (uint8_t)('0' + failedTest);
          CommTest_UART_SendText(encoderTestFailureMessage,
                                 sizeof(encoderTestFailureMessage) - 1U);
        }
      }
      else if (strcmp(command, "MIXERTEST") == 0)
      {
        uint8_t failedTest = Movement_RunSelfTest();

        if (failedTest == 0U)
        {
          CommTest_UART_SendText(mixerTestPassMessage,
                                 sizeof(mixerTestPassMessage) - 1U);
        }
        else
        {
          mixerTestFailureMessage[15] = (uint8_t)('0' + failedTest);
          CommTest_UART_SendText(mixerTestFailureMessage,
                                 sizeof(mixerTestFailureMessage) - 1U);
        }
      }
      else if (strcmp(command, "PWMTEST") == 0)
      {
        uint8_t failedTest = Movement_RunPwmNeutralTest();

        if (failedTest == 0U)
        {
          CommTest_UART_SendText(pwmTestPassMessage,
                                 sizeof(pwmTestPassMessage) - 1U);
        }
        else
        {
          pwmTestFailureMessage[13] = (uint8_t)('0' + failedTest);
          CommTest_UART_SendText(pwmTestFailureMessage,
                                 sizeof(pwmTestFailureMessage) - 1U);
        }
      }
      else if (strcmp(command, "UP") == 0)
      {
        CommTest_UART_SendText(bootloaderMessage,
                               sizeof(bootloaderMessage) - 1U);
#if APP_RAW_STREAM_ENABLED
        RawStream_PushCommand(command, RAW_CMD_OK, logReceivedMs);
#endif
        osDelay(100U);
        ROV_EnterSystemBootloader();
      }
      else if (strcmp(command, "RESET") == 0)
      {
        /* Software reset over Bluetooth (no NRST wire needed). Depth zero is
         * taken again at boot, so only use this with the ROV at the surface. */
        static const uint8_t resetMessage[] = "RESETTING\r\n";

        CommTest_UART_SendText(resetMessage, sizeof(resetMessage) - 1U);
#if APP_RAW_STREAM_ENABLED
        RawStream_PushCommand(command, RAW_CMD_OK, logReceivedMs);
#endif
        osDelay(100U);  /* let the reply leave the UART */
        __disable_irq();
        ROV_ForceNeutralOutputs();
        NVIC_SystemReset();
      }
#if APP_SINGLE_MOTOR_TEST_ENABLED
      else if ((commandIndex == 3U) && (command[0] == 'M') &&
               (command[1] >= '1') && (command[1] <= '8') &&
               ((command[2] == '+') || (command[2] == '-')))
      {
        motorTestRequest.motor_index = (uint8_t)(command[1] - '1');
        motorTestRequest.direction = (command[2] == '+') ? 1 : -1;

        if (xQueueSend(motorTestQueueHandle, &motorTestRequest, 0U) == pdPASS)
        {
          CommTest_UART_SendText(motorTestQueuedMessage,
                                 sizeof(motorTestQueuedMessage) - 1U);
        }
        else
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BUSY;
#endif
          CommTest_UART_SendText(motorTestBusyMessage,
                                 sizeof(motorTestBusyMessage) - 1U);
        }
      }
#endif
      /* S1- .. S8- reverses one thruster (m1..m4 vertical, m5..m8
         horizontal); S1+ restores. */
      else if ((commandIndex == 3U) && (command[0] == 'S') &&
               (command[1] >= '1') && (command[1] <= '8') &&
               ((command[2] == '+') || (command[2] == '-')))
      {
        uint8_t motorIndex = (uint8_t)(command[1] - '1');
        int8_t sign = (command[2] == '+') ? 1 : -1;

        if (Movement_SetMotorSign(motorIndex, sign))
        {
          motorSignMessage[5] = (uint8_t)('1' + motorIndex);
          motorSignMessage[6] = (uint8_t)((sign > 0) ? '+' : '-');
          CommTest_UART_SendText(motorSignMessage,
                                 sizeof(motorSignMessage) - 1U);
        }
        else
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_UNKNOWN;
#endif
          CommTest_UART_SendText(errorMessage, sizeof(errorMessage) - 1U);
        }
      }
      else if (ParseDepthPidCommand(command, &pidHasValues, &pidTuneRequest))
      {
        if (!pidHasValues)
        {
          SendDepthPidGainsMessage(liveDepthPidKp, liveDepthPidKi,
                                   liveDepthPidKd);
          SendDepthTuneMessage(&liveDepthTune);
          CommTest_UART_SendTextPatient(
              (const uint8_t *)s_fwVersionLine,
              (uint16_t)(sizeof(s_fwVersionLine) - 1U));
        }
        else if ((pidTuneRequest.kp < 0.0f) ||
                 (pidTuneRequest.ki < 0.0f) ||
                 (pidTuneRequest.kd < 0.0f) ||
                 (pidTuneRequest.kp > DEPTH_PID_GAIN_MAX) ||
                 (pidTuneRequest.ki > DEPTH_PID_GAIN_MAX) ||
                 (pidTuneRequest.kd > DEPTH_PID_GAIN_MAX))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BAD;
#endif
          CommTest_UART_SendText(pidBadMessage, sizeof(pidBadMessage) - 1U);
        }
        else if ((pidTuneQueueHandle == NULL) ||
                 (xQueueOverwrite(pidTuneQueueHandle,
                                  &pidTuneRequest) != pdPASS))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BUSY;
#endif
          CommTest_UART_SendText(pidBusyMessage, sizeof(pidBusyMessage) - 1U);
        }
        else
        {
          liveDepthPidKp = pidTuneRequest.kp;
          liveDepthPidKi = pidTuneRequest.ki;
          liveDepthPidKd = pidTuneRequest.kd;
          SendDepthPidGainsMessage(pidTuneRequest.kp, pidTuneRequest.ki,
                                   pidTuneRequest.kd);
        }
      }
      else if (strncmp(command, "DTUNE", 5) == 0)
      {
        static const uint8_t tuneBadMessage[] = "DTUNE BAD\r\n";
        static const uint8_t tuneBusyMessage[] = "DTUNE BUSY\r\n";
        const bool tuneParsed = ParseDepthTuneCommand(command, &pidHasValues,
                                                      &depthTuneRequest);

        if (tuneParsed && (!pidHasValues))
        {
          SendDepthTuneMessage(&liveDepthTune);
        }
        else if ((!tuneParsed) ||
                 (depthTuneRequest.hover_permille < -1000.0f) ||
                 (depthTuneRequest.hover_permille > 1000.0f) ||
                 (depthTuneRequest.deadband_m < 0.0f) ||
                 (depthTuneRequest.deadband_m > 0.5f) ||
                 (depthTuneRequest.dive_boost_us < 0.0f) ||
                 (depthTuneRequest.dive_boost_us >
                  APP_DEPTH_HOLD_PWM_LIMIT_US) ||
                 (depthTuneRequest.rise_boost_us < 0.0f) ||
                 (depthTuneRequest.rise_boost_us >
                  APP_DEPTH_HOLD_PWM_LIMIT_US))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BAD;
#endif
          CommTest_UART_SendTextPatient(tuneBadMessage,
                                        sizeof(tuneBadMessage) - 1U);
        }
        else if ((depthTuneQueueHandle == NULL) ||
                 (xQueueOverwrite(depthTuneQueueHandle,
                                  &depthTuneRequest) != pdPASS))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BUSY;
#endif
          CommTest_UART_SendTextPatient(tuneBusyMessage,
                                        sizeof(tuneBusyMessage) - 1U);
        }
        else
        {
          liveDepthTune = depthTuneRequest;
          SendDepthTuneMessage(&liveDepthTune);
        }
      }
      else if (strcmp(command, "DSTAT") == 0)
      {
        SendDepthStatsMessage();
      }
      else if (strcmp(command, "DSTAT CLEAR") == 0)
      {
        depthStatsClearRequest = 1U;
        CommTest_UART_SendText((const uint8_t *)"DSTAT CLEARED\r\n", 15U);
      }
      else if (strcmp(command, "VER") == 0)
      {
        CommTest_UART_SendText((const uint8_t *)s_fwVersionLine,
                               (uint16_t)(sizeof(s_fwVersionLine) - 1U));
      }
      else if (strcmp(command, "RISE") == 0)
      {
        /* Open-loop: all four verticals push ROV up (opposite of dive). */
#if APP_MOTION_MODES_ENABLED
        motionMode = (uint8_t)MOTION_MODE_OFF;
        motionMissionLatched = 0U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 0U;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
#endif
        verticalForceMode = 1;
        CommTest_UART_SendText(riseMessage, sizeof(riseMessage) - 1U);
      }
      else if (strcmp(command, "DIVE") == 0)
      {
#if APP_MOTION_MODES_ENABLED
        motionMode = (uint8_t)MOTION_MODE_OFF;
        motionMissionLatched = 0U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 0U;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
#endif
        verticalForceMode = -1;
        CommTest_UART_SendText(diveMessage, sizeof(diveMessage) - 1U);
      }
      else if (strcmp(command, "VSTOP") == 0)
      {
        verticalForceMode = 0;
        CommTest_UART_SendText(vstopMessage, sizeof(vstopMessage) - 1U);
      }
#if APP_MOTION_MODES_ENABLED
      else if ((strcmp(command, "FWD") == 0) ||
               (strcmp(command, "FORWARD") == 0))
      {
        /* Open-loop surge (may drift). Prefer CRUISE for a straight line. */
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        motionMode = (uint8_t)MOTION_MODE_FORWARD;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 0U;
        CommTest_UART_SendText(fwdMessage, sizeof(fwdMessage) - 1U);
      }
      else if ((strcmp(command, "BACK") == 0) ||
               (strcmp(command, "BACKWARD") == 0))
      {
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        motionMode = (uint8_t)MOTION_MODE_BACKWARD;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 0U;
        CommTest_UART_SendText(backMessage, sizeof(backMessage) - 1U);
      }
      else if (strcmp(command, "CRUISE") == 0)
      {
        /* Lock yaw after depth settles (if hold on) + keep forward surge. */
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        motionMode = (uint8_t)MOTION_MODE_CRUISE;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 1U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 1U;
        CommTest_UART_SendText(cruiseMessage, sizeof(cruiseMessage) - 1U);
      }
      else if (strcmp(command, "CRUISEBACK") == 0)
      {
        /* Same heading lock as CRUISE, surge reversed. */
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        motionMode = (uint8_t)MOTION_MODE_CRUISE_BACK;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 1U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 1U;
        CommTest_UART_SendText(cruiseBackMessage,
                               sizeof(cruiseBackMessage) - 1U);
      }
#if APP_VIDEO_MISSION_ENABLED
      else if (ParseStartVideoCommand(command, &videoDepthM, &videoTimeS))
      {
        /* Dive to depth, latch IMU yaw, cruise out, IMU 180, cruise back. */
        if ((videoDepthM < 0.0f) ||
            (videoDepthM > APP_DEPTH_HOLD_MAX_SETPOINT_M) ||
            (videoTimeS < APP_VIDEO_MIN_LEG_S) ||
            (videoTimeS > APP_VIDEO_MAX_LEG_S))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BAD;
#endif
          CommTest_UART_SendText(videoBadMessage,
                                 sizeof(videoBadMessage) - 1U);
        }
        else
        {
          verticalForceMode = 0;
          videoDepthSetpointMm =
              (int32_t)(videoDepthM * 1000.0f + 0.5f);
          videoLegDurationMs =
              (uint32_t)(videoTimeS * 1000.0f + 0.5f);
          videoUseHardTurn = 0U;
          videoHardTurnMs = 0U;
          videoHardYawPermille =
              (int16_t)APP_VIDEO_HC_DEFAULT_YAW_PERMILLE;
          videoPostSettleMs =
              (uint32_t)(APP_VIDEO_HC_DEFAULT_SETTLE_S * 1000.0f);
          videoReturnHeadingPending = 0U;
          videoDepthRequest = 1U;
          /* Stay quiet on the surface for APP_VIDEO_START_DELAY_MS first;
           * the control task then starts the dive (VIDEO DIVE). */
          videoStartPending = 1U;
          videoPhase = (uint8_t)VIDEO_PHASE_START_DELAY;
          motionMode = (uint8_t)MOTION_MODE_OPEN_YAW;
          motionMissionLatched = 1U;
          cruiseAwaitDepthSettle = 1U;
          yawTurnStartRequest = 0U;
          headingHoldStartRequest = 0U;
          CommTest_UART_SendText(videoStartMessage,
                                 sizeof(videoStartMessage) - 1U);
        }
      }
      else if (ParseVideoHardCodedCommand(command, &videoDepthM, &videoTimeS,
                                          &videoTurnS, &videoYawSpeed,
                                          &videoSettleS))
      {
        /* Same legs, but timed open-loop yaw + settle before new IMU latch. */
        if ((videoDepthM < 0.0f) ||
            (videoDepthM > APP_DEPTH_HOLD_MAX_SETPOINT_M) ||
            (videoTimeS < APP_VIDEO_MIN_LEG_S) ||
            (videoTimeS > APP_VIDEO_MAX_LEG_S) ||
            (videoTurnS < APP_VIDEO_HC_MIN_TURN_S) ||
            (videoTurnS > APP_VIDEO_HC_MAX_TURN_S) ||
            (videoSettleS < APP_VIDEO_HC_MIN_SETTLE_S) ||
            (videoSettleS > APP_VIDEO_HC_MAX_SETTLE_S) ||
            (videoYawSpeed <
             (float)(-APP_VIDEO_HC_MAX_YAW_PERMILLE)) ||
            (videoYawSpeed >
             (float)APP_VIDEO_HC_MAX_YAW_PERMILLE) ||
            (videoYawSpeed == 0.0f))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BAD;
#endif
          CommTest_UART_SendText(videoBadMessage,
                                 sizeof(videoBadMessage) - 1U);
        }
        else
        {
          verticalForceMode = 0;
          videoDepthSetpointMm =
              (int32_t)(videoDepthM * 1000.0f + 0.5f);
          videoLegDurationMs =
              (uint32_t)(videoTimeS * 1000.0f + 0.5f);
          videoHardTurnMs =
              (uint32_t)(videoTurnS * 1000.0f + 0.5f);
          videoHardYawPermille = (int16_t)videoYawSpeed;
          videoPostSettleMs =
              (uint32_t)(videoSettleS * 1000.0f + 0.5f);
          videoUseHardTurn = 1U;
          videoReturnHeadingPending = 0U;
          videoDepthRequest = 1U;
          videoStartPending = 1U;
          videoPhase = (uint8_t)VIDEO_PHASE_START_DELAY;
          motionMode = (uint8_t)MOTION_MODE_OPEN_YAW;
          motionMissionLatched = 1U;
          cruiseAwaitDepthSettle = 1U;
          yawTurnStartRequest = 0U;
          headingHoldStartRequest = 0U;
          CommTest_UART_SendText(videoHcStartMessage,
                                 sizeof(videoHcStartMessage) - 1U);
        }
      }
#endif
      else if ((strcmp(command, "YAWHOLD") == 0) ||
               (strcmp(command, "HEADING") == 0))
      {
        /* No surge: lock current mag yaw so home twist-tests show PID. */
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        motionMode = (uint8_t)MOTION_MODE_HEADING_HOLD;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 1U;
        CommTest_UART_SendText(yawHoldMessage, sizeof(yawHoldMessage) - 1U);
      }
#if APP_PITCH_HOLD_ENABLED
      else if ((strcmp(command, "PITCHHOLD") == 0) ||
               (strcmp(command, "PITCH") == 0))
      {
        /* No surge/yaw: tip nose by hand and watch front/rear verticals. */
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        motionMode = (uint8_t)MOTION_MODE_PITCH_HOLD;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 0U;
        pitchHoldStartRequest = 1U;
        CommTest_UART_SendText(pitchHoldMessage,
                               sizeof(pitchHoldMessage) - 1U);
      }
      else if ((strcmp(command, "PITCHDIR+") == 0) ||
               (strcmp(command, "PITCHDIR-") == 0))
      {
        livePitchDirection = (command[8] == '+') ? 1 : -1;
        pitchDirMessage[8] = (uint8_t)command[8];
        CommTest_UART_SendText(pitchDirMessage, sizeof(pitchDirMessage) - 1U);
      }
#endif
      else if (strcmp(command, "YAW180") == 0)
      {
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        yawTurnDeltaDeg = 180.0f;
        motionMode = (uint8_t)MOTION_MODE_YAW_TURN;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 1U;
        headingHoldStartRequest = 0U;
        CommTest_UART_SendText(yaw180Message, sizeof(yaw180Message) - 1U);
      }
      else if (ParseTurnCommand(command, "LEFT", &turnDeg))
      {
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        yawTurnDeltaDeg = -turnDeg;
        motionMode = (uint8_t)MOTION_MODE_YAW_TURN;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 1U;
        headingHoldStartRequest = 0U;
        CommTest_UART_SendText(leftMessage, sizeof(leftMessage) - 1U);
      }
      else if (ParseTurnCommand(command, "RIGHT", &turnDeg))
      {
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        yawTurnDeltaDeg = turnDeg;
        motionMode = (uint8_t)MOTION_MODE_YAW_TURN;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 1U;
        headingHoldStartRequest = 0U;
        CommTest_UART_SendText(rightMessage, sizeof(rightMessage) - 1U);
      }
      else if (strcmp(command, "SLEFT") == 0)
      {
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        motionMode = (uint8_t)MOTION_MODE_STRAFE_LEFT;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 1U;
        CommTest_UART_SendText(strafeLeftMessage,
                               sizeof(strafeLeftMessage) - 1U);
      }
      else if (strcmp(command, "SRIGHT") == 0)
      {
        verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        motionMode = (uint8_t)MOTION_MODE_STRAFE_RIGHT;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 1U;
        CommTest_UART_SendText(strafeRightMessage,
                               sizeof(strafeRightMessage) - 1U);
      }
      else if (ParseOmniCommand(command, omniValues, &omniValid))
      {
        if (!omniValid)
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BAD;
#endif
          CommTest_UART_SendText(omniBadMessage, sizeof(omniBadMessage) - 1U);
        }
        else
        {
          verticalForceMode = 0;
#if APP_VIDEO_MISSION_ENABLED
          VideoMission_Clear();
#endif
          taskENTER_CRITICAL();
          omniSurgePermille = (int16_t)(omniValues[0] * 10.0f);
          omniSwayPermille = (int16_t)(omniValues[1] * 10.0f);
          omniYawPermille = (int16_t)(omniValues[2] * 10.0f);
          omniDurationMs = (uint32_t)(omniValues[3] * 1000.0f + 0.5f);
          omniStartPending = 1U;
          motionMode = (uint8_t)MOTION_MODE_OMNI;
          motionMissionLatched = 1U;
          cruiseAwaitDepthSettle = 0U;
          yawTurnStartRequest = 0U;
          headingHoldStartRequest = 1U;
          taskEXIT_CRITICAL();
          CommTest_UART_SendText(omniMessage, sizeof(omniMessage) - 1U);
        }
      }
      else if ((strcmp(command, "YAWDIR+") == 0) ||
               (strcmp(command, "YAWDIR-") == 0))
      {
        liveYawDirection = (command[6] == '+') ? 1 : -1;
        yawDirMessage[6] = (uint8_t)command[6];
        CommTest_UART_SendText(yawDirMessage, sizeof(yawDirMessage) - 1U);
      }
      else if (strcmp(command, "MSTOP") == 0)
      {
        motionMode = (uint8_t)MOTION_MODE_OFF;
        motionMissionLatched = 0U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 0U;
#if APP_PITCH_HOLD_ENABLED
        pitchHoldStartRequest = 0U;
#endif
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
#endif
        CommTest_UART_SendText(mstopMessage, sizeof(mstopMessage) - 1U);
      }
#endif
      else if (ParseYawPidCommand(command, &yawPidHasValues, &pidTuneRequest))
      {
        if (!yawPidHasValues)
        {
          SendYawPidGainsMessage(liveYawPidKp, liveYawPidKi, liveYawPidKd);
        }
        else if ((pidTuneRequest.kp < 0.0f) ||
                 (pidTuneRequest.ki < 0.0f) ||
                 (pidTuneRequest.kd < 0.0f) ||
                 (pidTuneRequest.kp > DEPTH_PID_GAIN_MAX) ||
                 (pidTuneRequest.ki > DEPTH_PID_GAIN_MAX) ||
                 (pidTuneRequest.kd > DEPTH_PID_GAIN_MAX))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BAD;
#endif
          CommTest_UART_SendText(yawPidBadMessage,
                                 sizeof(yawPidBadMessage) - 1U);
        }
        else if ((yawPidTuneQueueHandle == NULL) ||
                 (xQueueOverwrite(yawPidTuneQueueHandle,
                                  &pidTuneRequest) != pdPASS))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BUSY;
#endif
          CommTest_UART_SendText(yawPidBusyMessage,
                                 sizeof(yawPidBusyMessage) - 1U);
        }
        else
        {
          liveYawPidKp = pidTuneRequest.kp;
          liveYawPidKi = pidTuneRequest.ki;
          liveYawPidKd = pidTuneRequest.kd;
          SendYawPidGainsMessage(pidTuneRequest.kp, pidTuneRequest.ki,
                                 pidTuneRequest.kd);
        }
      }
#if APP_PITCH_HOLD_ENABLED
      else if (ParsePitchPidCommand(command, &yawPidHasValues, &pidTuneRequest))
      {
        static const uint8_t pitchPidBadMessage[] = "PITCHPID BAD\r\n";
        static const uint8_t pitchPidBusyMessage[] = "PITCHPID BUSY\r\n";

        if (!yawPidHasValues)
        {
          SendPitchPidGainsMessage(livePitchPidKp, livePitchPidKi,
                                   livePitchPidKd);
        }
        else if ((pidTuneRequest.kp < 0.0f) ||
                 (pidTuneRequest.ki < 0.0f) ||
                 (pidTuneRequest.kd < 0.0f) ||
                 (pidTuneRequest.kp > DEPTH_PID_GAIN_MAX) ||
                 (pidTuneRequest.ki > DEPTH_PID_GAIN_MAX) ||
                 (pidTuneRequest.kd > DEPTH_PID_GAIN_MAX))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BAD;
#endif
          CommTest_UART_SendText(pitchPidBadMessage,
                                 sizeof(pitchPidBadMessage) - 1U);
        }
        else if ((pitchPidTuneQueueHandle == NULL) ||
                 (xQueueOverwrite(pitchPidTuneQueueHandle,
                                  &pidTuneRequest) != pdPASS))
        {
#if APP_RAW_STREAM_ENABLED
          logStatus = RAW_CMD_BUSY;
#endif
          CommTest_UART_SendText(pitchPidBusyMessage,
                                 sizeof(pitchPidBusyMessage) - 1U);
        }
        else
        {
          livePitchPidKp = pidTuneRequest.kp;
          livePitchPidKi = pidTuneRequest.ki;
          livePitchPidKd = pidTuneRequest.kd;
          SendPitchPidGainsMessage(pidTuneRequest.kp, pidTuneRequest.ki,
                                   pidTuneRequest.kd);
        }
      }
#endif
      else if (commandIndex > 0U)
      {
#if APP_RAW_STREAM_ENABLED
        logStatus = RAW_CMD_UNKNOWN;
#endif
        CommTest_UART_SendText(errorMessage, sizeof(errorMessage) - 1U);
      }

#if APP_RAW_STREAM_ENABLED
      if (commandIndex > 0U)
      {
        RawStream_PushCommand(command, logStatus, logReceivedMs);
      }
#endif
      commandIndex = 0U;
    }
    else if (commandIndex < (sizeof(command) - 1U))
    {
      command[commandIndex++] = (char)receivedByte;
    }
    else
    {
      /* Discard a line that is longer than the command buffer. */
      commandIndex = 0U;
    }
  }
  /* USER CODE END StartUartTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

static void CommTest_UART_SendText(const uint8_t *data, uint16_t length)
{
  if ((data == NULL) || (length == 0U) || (commUartTxMutexHandle == NULL))
  {
    return;
  }

  if (xSemaphoreTake(commUartTxMutexHandle, pdMS_TO_TICKS(20U)) == pdTRUE)
  {
    (void)HAL_UART_Transmit(&COMM_UART_HANDLE, (uint8_t *)data, length, 200U);
    (void)xSemaphoreGive(commUartTxMutexHandle);
  }
}

/* Like CommTest_UART_SendText, but waits longer for the TX lock (telemetry can
 * hold it for most of each 100 ms period at 9600 baud) and scales the
 * transmit timeout with the length. UART (command) task only: never call it
 * from the control or sensor tasks. Used for the long DSTAT reply. */
static void CommTest_UART_SendTextPatient(const uint8_t *data, uint16_t length)
{
  if ((data == NULL) || (length == 0U) || (commUartTxMutexHandle == NULL))
  {
    return;
  }

  if (xSemaphoreTake(commUartTxMutexHandle, pdMS_TO_TICKS(250U)) == pdTRUE)
  {
    (void)HAL_UART_Transmit(&COMM_UART_HANDLE, (uint8_t *)data, length,
                            50U + (2U * (uint32_t)length));
    (void)xSemaphoreGive(commUartTxMutexHandle);
  }
}

#if APP_VIDEO_MISSION_ENABLED
static void VideoMission_Clear(void)
{
  videoPhase = (uint8_t)VIDEO_PHASE_IDLE;
  videoDepthRequest = 0U;
  videoLegDurationMs = 0U;
  videoUseHardTurn = 0U;
  videoHardTurnMs = 0U;
  videoHardYawPermille = (int16_t)APP_VIDEO_HC_DEFAULT_YAW_PERMILLE;
  videoPostSettleMs =
      (uint32_t)(APP_VIDEO_HC_DEFAULT_SETTLE_S * 1000.0f);
  videoReturnHeadingPending = 0U;
  videoStartPending = 0U;
}

/* STARTVIDEO <depth_m> <time_s> — both tokens required. */
static bool ParseStartVideoCommand(const char *command, float *depth_m,
                                   float *time_s)
{
  static const char kName[] = "STARTVIDEO";
  size_t nameLength = sizeof(kName) - 1U;
  const char *end = NULL;
  float depth = 0.0f;
  float seconds = 0.0f;

  if ((command == NULL) || (depth_m == NULL) || (time_s == NULL))
  {
    return false;
  }

  if (strncmp(command, kName, nameLength) != 0)
  {
    return false;
  }

  if (command[nameLength] != ' ')
  {
    return false;
  }

  if (!ParseFloatToken(&command[nameLength], &depth, &end) || (end == NULL))
  {
    return false;
  }

  if (!ParseFloatToken(end, &seconds, &end))
  {
    return false;
  }

  *depth_m = depth;
  *time_s = seconds;
  return true;
}

/* VIDEOHC <depth_m> <leg_s> <turn_s> [yaw_permille] [settle_s] */
static bool ParseVideoHardCodedCommand(const char *command, float *depth_m,
                                       float *leg_s, float *turn_s,
                                       float *yaw_permille, float *settle_s)
{
  static const char kName[] = "VIDEOHC";
  size_t nameLength = sizeof(kName) - 1U;
  const char *end = NULL;
  float depth = 0.0f;
  float leg = 0.0f;
  float turn = 0.0f;
  float yawSpeed = (float)APP_VIDEO_HC_DEFAULT_YAW_PERMILLE;
  float settle = APP_VIDEO_HC_DEFAULT_SETTLE_S;

  if ((command == NULL) || (depth_m == NULL) || (leg_s == NULL) ||
      (turn_s == NULL) || (yaw_permille == NULL) || (settle_s == NULL))
  {
    return false;
  }

  if (strncmp(command, kName, nameLength) != 0)
  {
    return false;
  }

  if (command[nameLength] != ' ')
  {
    return false;
  }

  if (!ParseFloatToken(&command[nameLength], &depth, &end) || (end == NULL))
  {
    return false;
  }

  if (!ParseFloatToken(end, &leg, &end) || (end == NULL))
  {
    return false;
  }

  if (!ParseFloatToken(end, &turn, &end))
  {
    return false;
  }

  /* Optional yaw speed and settle time. */
  if ((end != NULL) && (*end != '\0'))
  {
    const char *afterYaw = NULL;
    if (!ParseFloatToken(end, &yawSpeed, &afterYaw))
    {
      return false;
    }
    end = afterYaw;
    if ((end != NULL) && (*end != '\0'))
    {
      if (!ParseFloatToken(end, &settle, &end))
      {
        return false;
      }
    }
  }

  *depth_m = depth;
  *leg_s = leg;
  *turn_s = turn;
  *yaw_permille = yawSpeed;
  *settle_s = settle;
  return true;
}
#endif

/* OMNI <forward%> <side%> <turn%> <seconds>. Returns true for any OMNI line;
 * *valid is false if a value is missing, extra or out of range. */
static bool ParseOmniCommand(const char *command, float values[4],
                             bool *valid)
{
  const char *p = &command[4];
  uint8_t i;

  *valid = false;
  if ((strncmp(command, "OMNI", 4U) != 0) ||
      ((command[4] != ' ') && (command[4] != '\0')))
  {
    return false;
  }

  for (i = 0U; i < 4U; ++i)
  {
    if ((*p != ' ') || (!ParseFloatToken(p, &values[i], &p)))
    {
      return true;
    }
  }

  *valid = (*p == '\0') &&
           (values[0] >= -100.0f) && (values[0] <= 100.0f) &&
           (values[1] >= -100.0f) && (values[1] <= 100.0f) &&
           (values[2] >= -100.0f) && (values[2] <= 100.0f) &&
           (values[3] >= APP_OMNI_MIN_TIME_S) &&
           (values[3] <= APP_OMNI_MAX_TIME_S) &&
           ((values[0] != 0.0f) || (values[1] != 0.0f) ||
            (values[2] != 0.0f));
  return true;
}

/* Matches "NAME" or "NAME <degrees>"; deg_out keeps default when omitted. */
static bool ParseTurnCommand(const char *command, const char *name,
                             float *deg_out)
{
  size_t nameLength = strlen(name);
  const char *end = NULL;
  float value = 0.0f;

  if (strncmp(command, name, nameLength) != 0)
  {
    return false;
  }

  if (command[nameLength] == '\0')
  {
    *deg_out = APP_MOTION_TURN_DEFAULT_DEG;
    return true;
  }

  if (command[nameLength] != ' ')
  {
    return false;
  }

  if (!ParseFloatToken(&command[nameLength], &value, &end))
  {
    return false;
  }

  if (value < 1.0f)
  {
    value = 1.0f;
  }
  else if (value > 180.0f)
  {
    value = 180.0f;
  }
  *deg_out = value;
  return true;
}

static bool ParseFloatToken(const char *text, float *out_value,
                            const char **end_out)
{
  const char *p = text;
  float sign = 1.0f;
  float value = 0.0f;
  float place = 0.1f;
  int sawDigit = 0;

  if ((p == NULL) || (out_value == NULL))
  {
    return false;
  }

  while ((*p == ' ') || (*p == '\t'))
  {
    ++p;
  }

  if (*p == '-')
  {
    sign = -1.0f;
    ++p;
  }
  else if (*p == '+')
  {
    ++p;
  }

  while ((*p >= '0') && (*p <= '9'))
  {
    value = (value * 10.0f) + (float)(*p - '0');
    sawDigit = 1;
    ++p;
  }

  if (*p == '.')
  {
    ++p;
    while ((*p >= '0') && (*p <= '9'))
    {
      value += (float)(*p - '0') * place;
      place *= 0.1f;
      sawDigit = 1;
      ++p;
    }
  }

  if (sawDigit == 0)
  {
    return false;
  }

  *out_value = sign * value;
  if (end_out != NULL)
  {
    *end_out = p;
  }
  return true;
}

static bool ParseDepthPidCommand(const char *command,
                                 bool *has_values,
                                 PidTuneRequest_t *values)
{
  const char *cursor;
  float kp;
  float ki;
  float kd;

  if ((command == NULL) || (has_values == NULL) || (values == NULL))
  {
    return false;
  }

  if ((command[0] != 'P') || (command[1] != 'I') || (command[2] != 'D'))
  {
    return false;
  }

  cursor = &command[3];
  while (*cursor == ' ')
  {
    cursor++;
  }

  if (*cursor == '\0')
  {
    *has_values = false;
    return true;
  }

  if (!ParseFloatToken(cursor, &kp, &cursor) ||
      !ParseFloatToken(cursor, &ki, &cursor) ||
      !ParseFloatToken(cursor, &kd, &cursor))
  {
    return false;
  }

  while ((*cursor == ' ') || (*cursor == '\t'))
  {
    cursor++;
  }
  if (*cursor != '\0')
  {
    return false;
  }

  values->kp = kp;
  values->ki = ki;
  values->kd = kd;
  *has_values = true;
  return true;
}

static void SendDepthPidGainsMessage(float kp, float ki, float kd)
{
  char message[48];
  int written;
  int kp_x100 = (int)((kp * 100.0f) + ((kp >= 0.0f) ? 0.5f : -0.5f));
  int ki_x100 = (int)((ki * 100.0f) + ((ki >= 0.0f) ? 0.5f : -0.5f));
  int kd_x100 = (int)((kd * 100.0f) + ((kd >= 0.0f) ? 0.5f : -0.5f));

  if (kp_x100 < 0)
  {
    kp_x100 = -kp_x100;
  }
  if (ki_x100 < 0)
  {
    ki_x100 = -ki_x100;
  }
  if (kd_x100 < 0)
  {
    kd_x100 = -kd_x100;
  }

  written = snprintf(message, sizeof(message),
                     "PID %d.%02d %d.%02d %d.%02d\r\n",
                     kp_x100 / 100, kp_x100 % 100,
                     ki_x100 / 100, ki_x100 % 100,
                     kd_x100 / 100, kd_x100 % 100);
  if (written > 0)
  {
    CommTest_UART_SendTextPatient((const uint8_t *)message, (uint16_t)written);
  }
}

/* "DTUNE" reads; "DTUNE h db dive rise" sets. False on a malformed line. */
static bool ParseDepthTuneCommand(const char *command, bool *has_values,
                                  DepthTuneRequest_t *values)
{
  const char *cursor = &command[5];

  if ((*cursor != '\0') && (*cursor != ' '))
  {
    return false;
  }
  while (*cursor == ' ')
  {
    ++cursor;
  }
  if (*cursor == '\0')
  {
    *has_values = false;
    return true;
  }

  *has_values = true;
  if (!ParseFloatToken(cursor, &values->hover_permille, &cursor) ||
      !ParseFloatToken(cursor, &values->deadband_m, &cursor) ||
      !ParseFloatToken(cursor, &values->dive_boost_us, &cursor) ||
      !ParseFloatToken(cursor, &values->rise_boost_us, &cursor))
  {
    return false;
  }
  while ((*cursor == ' ') || (*cursor == '\t'))
  {
    ++cursor;
  }
  return *cursor == '\0';
}

/* "DTUNE h=-350 db=0.040 dive=40 rise=120" (permille, m, us, us) */
static void SendDepthTuneMessage(const DepthTuneRequest_t *values)
{
  char message[72];
  const int hover = (int)(values->hover_permille +
                          ((values->hover_permille >= 0.0f) ? 0.5f : -0.5f));
  const int deadbandMm = (int)((values->deadband_m * 1000.0f) + 0.5f);
  const int written = snprintf(
      message, sizeof(message), "DTUNE h=%d db=%d.%03d dive=%d rise=%d\r\n",
      hover, deadbandMm / 1000, deadbandMm % 1000,
      (int)(values->dive_boost_us + 0.5f),
      (int)(values->rise_boost_us + 0.5f));

  if ((written > 0) && (written < (int)sizeof(message)))
  {
    CommTest_UART_SendTextPatient((const uint8_t *)message, (uint16_t)written);
  }
}

/* Called every control tick while depth hold is requested. */
static void DepthStats_Tick(uint32_t now_ms, bool sample_ok,
                            int32_t depth_mm, bool failsafe_active)
{
  DepthStats_t *st = &s_depthStats;

  taskENTER_CRITICAL();
  if (sample_ok)
  {
    if (st->in_dropout != 0U)
    {
      uint32_t length = now_ms - st->dropout_start_ms;
      if (length > st->longest_dropout_ms)
      {
        st->longest_dropout_ms = length;
      }
      st->in_dropout = 0U;
    }
    if ((st->depth_seen == 0U) || (depth_mm > st->max_depth_mm))
    {
      st->max_depth_mm = depth_mm;
    }
    if ((st->depth_seen == 0U) || (depth_mm < st->min_depth_mm))
    {
      st->min_depth_mm = depth_mm;
    }
    st->depth_seen = 1U;
  }
  else if (st->in_dropout == 0U)
  {
    st->in_dropout = 1U;
    st->dropout_start_ms = now_ms;
    ++st->dropouts;
  }
  else
  {
    uint32_t length = now_ms - st->dropout_start_ms;
    if (length > st->longest_dropout_ms)
    {
      st->longest_dropout_ms = length;
    }
  }

  if (failsafe_active)
  {
    st->fallback_ms += CONTROL_SAFETY_PERIOD_MS;
  }
  st->failsafe_now = failsafe_active ? 1U : 0U;
  taskEXIT_CRITICAL();
}

/* Two lines: FW version, then the counters since the last clear / arm. */
static void SendDepthStatsMessage(void)
{
  DepthStats_t st;
  DepthSensorStats_t sensor;
  char message[200];
  int written;

  taskENTER_CRITICAL();
  st = s_depthStats;
  taskEXIT_CRITICAL();
  DepthSensorService_GetStats(&sensor);

  CommTest_UART_SendTextPatient((const uint8_t *)s_fwVersionLine,
                                (uint16_t)(sizeof(s_fwVersionLine) - 1U));
  written = snprintf(
      message, sizeof(message),
      "DSTAT n=%lu err=%lu rec=%lu frz=%lu drop=%lu maxdrop=%lums "
      "fs=%lu fsms=%lu fsnow=%u over=%lu dmax=%ldmm dmin=%ldmm last=%ld\r\n",
      (unsigned long)(sensor.sample_count - st.base_samples),
      (unsigned long)(sensor.i2c_error_count - st.base_errors),
      (unsigned long)(sensor.bus_recover_count - st.base_recovers),
      (unsigned long)(sensor.frozen_event_count - st.base_frozen),
      (unsigned long)st.dropouts,
      (unsigned long)st.longest_dropout_ms,
      (unsigned long)st.failsafe_events,
      (unsigned long)st.fallback_ms,
      (unsigned int)st.failsafe_now,
      (unsigned long)st.overdepth_events,
      (long)(st.depth_seen ? st.max_depth_mm : 0),
      (long)(st.depth_seen ? st.min_depth_mm : 0),
      (long)sensor.last_error_code);
  if (written > 0)
  {
    if (written >= (int)sizeof(message))
    {
      written = (int)sizeof(message) - 1;
    }
    CommTest_UART_SendTextPatient((const uint8_t *)message, (uint16_t)written);
  }
}

static bool ParseYawPidCommand(const char *command,
                               bool *has_values,
                               PidTuneRequest_t *values)
{
  const char *cursor;
  float kp;
  float ki;
  float kd;

  if ((command == NULL) || (has_values == NULL) || (values == NULL))
  {
    return false;
  }

  if (strncmp(command, "YAWPID", 6) != 0)
  {
    return false;
  }

  cursor = &command[6];
  while (*cursor == ' ')
  {
    cursor++;
  }

  if (*cursor == '\0')
  {
    *has_values = false;
    return true;
  }

  if (!ParseFloatToken(cursor, &kp, &cursor) ||
      !ParseFloatToken(cursor, &ki, &cursor) ||
      !ParseFloatToken(cursor, &kd, &cursor))
  {
    return false;
  }

  while ((*cursor == ' ') || (*cursor == '\t'))
  {
    cursor++;
  }
  if (*cursor != '\0')
  {
    return false;
  }

  values->kp = kp;
  values->ki = ki;
  values->kd = kd;
  *has_values = true;
  return true;
}

static void SendYawPidGainsMessage(float kp, float ki, float kd)
{
  char message[56];
  int written;
  int kp_x100 = (int)((kp * 100.0f) + ((kp >= 0.0f) ? 0.5f : -0.5f));
  int ki_x100 = (int)((ki * 100.0f) + ((ki >= 0.0f) ? 0.5f : -0.5f));
  int kd_x100 = (int)((kd * 100.0f) + ((kd >= 0.0f) ? 0.5f : -0.5f));

  if (kp_x100 < 0)
  {
    kp_x100 = -kp_x100;
  }
  if (ki_x100 < 0)
  {
    ki_x100 = -ki_x100;
  }
  if (kd_x100 < 0)
  {
    kd_x100 = -kd_x100;
  }

  written = snprintf(message, sizeof(message),
                     "YAWPID %d.%02d %d.%02d %d.%02d\r\n",
                     kp_x100 / 100, kp_x100 % 100,
                     ki_x100 / 100, ki_x100 % 100,
                     kd_x100 / 100, kd_x100 % 100);
  if (written > 0)
  {
    CommTest_UART_SendText((const uint8_t *)message, (uint16_t)written);
  }
}

#if APP_PITCH_HOLD_ENABLED
static bool ParsePitchPidCommand(const char *command,
                                 bool *has_values,
                                 PidTuneRequest_t *values)
{
  const char *cursor;
  float kp;
  float ki;
  float kd;

  if ((command == NULL) || (has_values == NULL) || (values == NULL))
  {
    return false;
  }

  if (strncmp(command, "PITCHPID", 8) != 0)
  {
    return false;
  }

  cursor = &command[8];
  while (*cursor == ' ')
  {
    cursor++;
  }

  if (*cursor == '\0')
  {
    *has_values = false;
    return true;
  }

  if (!ParseFloatToken(cursor, &kp, &cursor) ||
      !ParseFloatToken(cursor, &ki, &cursor) ||
      !ParseFloatToken(cursor, &kd, &cursor))
  {
    return false;
  }

  while ((*cursor == ' ') || (*cursor == '\t'))
  {
    cursor++;
  }
  if (*cursor != '\0')
  {
    return false;
  }

  values->kp = kp;
  values->ki = ki;
  values->kd = kd;
  *has_values = true;
  return true;
}

static void SendPitchPidGainsMessage(float kp, float ki, float kd)
{
  char message[64];
  int written;
  int kp_x100 = (int)((kp * 100.0f) + ((kp >= 0.0f) ? 0.5f : -0.5f));
  int ki_x100 = (int)((ki * 100.0f) + ((ki >= 0.0f) ? 0.5f : -0.5f));
  int kd_x100 = (int)((kd * 100.0f) + ((kd >= 0.0f) ? 0.5f : -0.5f));

  if (kp_x100 < 0)
  {
    kp_x100 = -kp_x100;
  }
  if (ki_x100 < 0)
  {
    ki_x100 = -ki_x100;
  }
  if (kd_x100 < 0)
  {
    kd_x100 = -kd_x100;
  }

  written = snprintf(message, sizeof(message),
                     "PITCHPID %d.%02d %d.%02d %d.%02d\r\n",
                     kp_x100 / 100, kp_x100 % 100,
                     ki_x100 / 100, ki_x100 % 100,
                     kd_x100 / 100, kd_x100 % 100);
  if (written > 0)
  {
    CommTest_UART_SendText((const uint8_t *)message, (uint16_t)written);
  }
}
#endif

static void PublishMotorSnapshot(const MotorOutputs_t *outputs)
{
  motorPwmSnapshot[0] = outputs->vertical_fl;
  motorPwmSnapshot[1] = outputs->vertical_fr;
  motorPwmSnapshot[2] = outputs->vertical_rl;
  motorPwmSnapshot[3] = outputs->vertical_rr;
  motorPwmSnapshot[4] = outputs->horizontal_fl;
  motorPwmSnapshot[5] = outputs->horizontal_fr;
  motorPwmSnapshot[6] = outputs->horizontal_rl;
  motorPwmSnapshot[7] = outputs->horizontal_rr;
}

static size_t AppendUnsigned(char *buffer, size_t index, uint32_t value)
{
  char digits[10];
  size_t count = 0U;

  do
  {
    digits[count++] = (char)('0' + (value % 10U));
    value /= 10U;
  } while ((value != 0U) && (count < sizeof(digits)));

  while (count > 0U)
  {
    buffer[index++] = digits[--count];
  }
  return index;
}

static size_t AppendSigned(char *buffer, size_t index, int32_t value)
{
  if (value < 0)
  {
    buffer[index++] = '-';
    value = -value;
  }
  return AppendUnsigned(buffer, index, (uint32_t)value);
}

static void PublishYawDebug(float target_deg,
                            float measured_deg,
                            float error_deg,
                            int16_t yaw_permille,
                            uint8_t active)
{
  yawDbgActive = active;
  yawDbgTargetCdeg = (int16_t)(target_deg * 100.0f);
  yawDbgMeasuredCdeg = (int16_t)(measured_deg * 100.0f);
  yawDbgErrorCdeg = (int16_t)(error_deg * 100.0f);
  yawDbgCmdPermille = yaw_permille;
}

static void PublishDepthDebug(float setpoint_m,
                              float measured_m,
                              int16_t heave_permille,
                              uint8_t active)
{
  depthDbgActive = active;
  depthDbgSetMm = (int32_t)(setpoint_m * 1000.0f);
  depthDbgMeasMm = (int32_t)(measured_m * 1000.0f);
  depthDbgErrMm = depthDbgSetMm - depthDbgMeasMm;
  depthDbgHeavePermille = heave_permille;
}

/* Millimetres + heave: "DEPTHDBG s=500 m=480 e=20 h=-400 a=1\r\n" */
static size_t BuildDepthDbgLine(char *buffer)
{
  size_t index = 0U;

  buffer[index++] = 'D';
  buffer[index++] = 'E';
  buffer[index++] = 'P';
  buffer[index++] = 'T';
  buffer[index++] = 'H';
  buffer[index++] = 'D';
  buffer[index++] = 'B';
  buffer[index++] = 'G';
  buffer[index++] = ' ';
  buffer[index++] = 's';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, depthDbgSetMm);
  buffer[index++] = ' ';
  buffer[index++] = 'm';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, depthDbgMeasMm);
  buffer[index++] = ' ';
  buffer[index++] = 'e';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, depthDbgErrMm);
  buffer[index++] = ' ';
  buffer[index++] = 'h';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)depthDbgHeavePermille);
  buffer[index++] = ' ';
  buffer[index++] = 'a';
  buffer[index++] = '=';
  buffer[index++] = (depthDbgActive != 0U) ? '1' : '0';
  buffer[index++] = '\r';
  buffer[index++] = '\n';
  return index;
}

/* Centidegrees: "YAWDBG t=19000 y=18520 e=480 u=-120 d=L m=8 a=1\r\n" */
static size_t BuildYawDbgLine(char *buffer)
{
  size_t index = 0U;
  int16_t cmd = yawDbgCmdPermille;
  char dir = 'H';

  if (cmd > 20)
  {
    dir = 'R';
  }
  else if (cmd < -20)
  {
    dir = 'L';
  }

  buffer[index++] = 'Y';
  buffer[index++] = 'A';
  buffer[index++] = 'W';
  buffer[index++] = 'D';
  buffer[index++] = 'B';
  buffer[index++] = 'G';
  buffer[index++] = ' ';
  buffer[index++] = 't';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)yawDbgTargetCdeg);
  buffer[index++] = ' ';
  buffer[index++] = 'y';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)yawDbgMeasuredCdeg);
  buffer[index++] = ' ';
  buffer[index++] = 'e';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)yawDbgErrorCdeg);
  buffer[index++] = ' ';
  buffer[index++] = 'u';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)cmd);
  buffer[index++] = ' ';
  buffer[index++] = 'd';
  buffer[index++] = '=';
  buffer[index++] = dir;
  buffer[index++] = ' ';
  buffer[index++] = 'm';
  buffer[index++] = '=';
#if APP_MOTION_MODES_ENABLED
  index = AppendUnsigned(buffer, index, motionMode);
#else
  buffer[index++] = '0';
#endif
  buffer[index++] = ' ';
  buffer[index++] = 'a';
  buffer[index++] = '=';
  buffer[index++] = (yawDbgActive != 0U) ? '1' : '0';
  buffer[index++] = ' ';
  buffer[index++] = 'a';
  buffer[index++] = 'x';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)imuDbgAccelXMg);
  buffer[index++] = ' ';
  buffer[index++] = 'a';
  buffer[index++] = 'y';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)imuDbgAccelYMg);
  buffer[index++] = ' ';
  buffer[index++] = 'a';
  buffer[index++] = 'z';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)imuDbgAccelZMg);
  buffer[index++] = ' ';
  buffer[index++] = 'g';
  buffer[index++] = 'x';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)imuDbgGyroXCdps);
  buffer[index++] = ' ';
  buffer[index++] = 'g';
  buffer[index++] = 'y';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)imuDbgGyroYCdps);
  buffer[index++] = ' ';
  buffer[index++] = 'g';
  buffer[index++] = 'z';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)imuDbgGyroZCdps);
  buffer[index++] = ' ';
  buffer[index++] = 'r';
  buffer[index++] = 'o';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)imuDbgRollCdeg);
  buffer[index++] = ' ';
  buffer[index++] = 'p';
  buffer[index++] = 'i';
  buffer[index++] = '=';
  index = AppendSigned(buffer, index, (int32_t)imuDbgPitchCdeg);
  buffer[index++] = '\r';
  buffer[index++] = '\n';
  return index;
}

#if APP_RAW_STREAM_ENABLED
/* Log only: turns a binary COMMAND frame into readable text, but only for what
 * changed since the previous frame. Returns false when nothing changed. */
static bool DescribeCommandFrame(const ControlCommand_t *now, char *text,
                                 size_t size)
{
  static ControlCommand_t last;
  static bool haveLast = false;
  const uint16_t changed = haveLast ?
      (uint16_t)(now->control_flags ^ last.control_flags) : 0xFFFFU;
  const bool holdOn =
      (now->control_flags & COMM_COMMAND_DEPTH_HOLD_ENABLE) != 0U;
  size_t n = 0U;
  const char *parts[6];
  uint8_t count = 0U;
  uint8_t k;
  static char depthText[16];

  if (!haveLast)
  {
    parts[count++] = "CONNECT";
  }
  if ((changed & COMM_COMMAND_EMERGENCY_STOP) != 0U)
  {
    parts[count++] =
        ((now->control_flags & COMM_COMMAND_EMERGENCY_STOP) != 0U) ?
            "ESTOP" : "CLEAR";
  }
  if ((changed & COMM_COMMAND_ARM_REQUEST) != 0U)
  {
    parts[count++] =
        ((now->control_flags & COMM_COMMAND_ARM_REQUEST) != 0U) ?
            "ARM" : "DISARM";
  }
  if (holdOn && (((changed & COMM_COMMAND_DEPTH_HOLD_ENABLE) != 0U) ||
                 (now->depth_setpoint_mm != last.depth_setpoint_mm)))
  {
    int32_t mm = now->depth_setpoint_mm;
    size_t d = 0U;
    uint32_t frac;

    (void)memcpy(depthText, "DEPTH ", 6U);
    d = 6U;
    if ((mm < 0) || (mm > 99999))
    {
      depthText[d++] = '?';
    }
    else
    {
      d = AppendUnsigned(depthText, d, (uint32_t)mm / 1000U);
      frac = (uint32_t)mm % 1000U;
      depthText[d++] = '.';
      depthText[d++] = (char)('0' + (frac / 100U));
      depthText[d++] = (char)('0' + ((frac / 10U) % 10U));
      depthText[d++] = (char)('0' + (frac % 10U));
    }
    depthText[d] = '\0';
    parts[count++] = depthText;
  }
  else if ((!holdOn) && ((changed & COMM_COMMAND_DEPTH_HOLD_ENABLE) != 0U))
  {
    parts[count++] = "HOLD OFF";
  }
  if (haveLast && ((now->surge_permille != last.surge_permille) ||
                   (now->sway_permille != last.sway_permille) ||
                   (now->heave_permille != last.heave_permille) ||
                   (now->yaw_permille != last.yaw_permille)))
  {
    parts[count++] = "AXES";
  }

  last = *now;
  haveLast = true;
  for (k = 0U; k < count; ++k)
  {
    const char *s = parts[k];
    if ((k != 0U) && (n < (size - 1U)))
    {
      text[n++] = '+';
    }
    while ((*s != '\0') && (n < (size - 1U)))
    {
      text[n++] = *s++;
    }
  }
  text[n] = '\0';
  return count != 0U;
}

/* Log only: readable name of what is driving the motors right now. */
static const char *ActiveModeName(bool motor_test, bool depth_hold)
{
  static const char *const motionNames[] = {
    "idle", "fwd", "back", "turn", "strafe_left", "strafe_right", "cruise",
    "cruise_back", "yawhold", "open_yaw", "pitchhold", "omni"
  };
  static const char *const videoNames[] = {
    "idle", "video_dive", "video_out", "video_turn180", "video_return",
    "video_hardturn", "video_settle", "video_delay"
  };
  const int8_t vertical = verticalForceMode;
#if APP_MOTION_MODES_ENABLED
  const uint8_t motion = motionMode;
#else
  const uint8_t motion = 0U;
#endif
#if APP_VIDEO_MISSION_ENABLED
  const uint8_t video = videoPhase;
#else
  const uint8_t video = 0U;
#endif

  if (vertical != 0)
  {
    return (vertical > 0) ? "rise" : "dive";
  }
  if (motor_test)
  {
    return "motortest";
  }
  if ((video != 0U) && (video < (sizeof(videoNames) / sizeof(videoNames[0]))))
  {
    return videoNames[video];
  }
  if ((motion != 0U) &&
      (motion < (sizeof(motionNames) / sizeof(motionNames[0]))))
  {
    return motionNames[motion];
  }
  return depth_hold ? "depthhold" : "idle";
}
#endif

/* "MOT p1,..,p8 m=<motion> v=<vertical>\r\n" for the PC GUI. */
static size_t BuildMotorLine(char *buffer)
{
  size_t index = 0U;
  uint8_t motor;
  uint8_t mode = 0U;
  uint8_t vertical = 0U;

  buffer[index++] = 'M';
  buffer[index++] = 'O';
  buffer[index++] = 'T';
  buffer[index++] = ' ';
  for (motor = 0U; motor < 8U; ++motor)
  {
    if (motor != 0U)
    {
      buffer[index++] = ',';
    }
    index = AppendUnsigned(buffer, index, motorPwmSnapshot[motor]);
  }

#if APP_MOTION_MODES_ENABLED
  mode = motionMode;
#endif
  if (verticalForceMode > 0)
  {
    vertical = 1U;
  }
  else if (verticalForceMode < 0)
  {
    vertical = 2U;
  }

  buffer[index++] = ' ';
  buffer[index++] = 'm';
  buffer[index++] = '=';
  index = AppendUnsigned(buffer, index, mode);
  buffer[index++] = ' ';
  buffer[index++] = 'v';
  buffer[index++] = '=';
  index = AppendUnsigned(buffer, index, vertical);
  buffer[index++] = '\r';
  buffer[index++] = '\n';
  return index;
}

static void StartTelemetryTask(void *argument)
{
  char motorLine[64];
  char yawDbgLine[220];
  char depthDbgLine[96];
  uint8_t motorLineDivider = 0U;
  TelemetrySnapshot_t telemetry = {
    .uptime_ms = 0U,
    .depth_mm = 0,
    .roll_cdeg = 0,
    .pitch_cdeg = 0,
    .yaw_cdeg = 0,
    .status_flags = 0U,
    .last_command_sequence = 0U
  };
  ControlCommand_t latestCommand;
  uint8_t frame[COMM_TELEMETRY_FRAME_SIZE];
  uint8_t sequence = 0U;
  uint16_t frameLength;
  bool linkOk;
  bool failsafeActive;
  TickType_t lastWakeTime;

  (void)argument;

  /* Sensor fields remain zero and invalid until a sensor reader updates them. */
  if (!CommInterface_SetTelemetry(&telemetry, pdMS_TO_TICKS(10U)))
  {
    Error_Handler();
  }

  lastWakeTime = xTaskGetTickCount();

  for (;;)
  {
    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(100U));

    if (!CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)))
    {
      continue;
    }

    telemetry.uptime_ms = HAL_GetTick();
    if (CommInterface_GetCommand(&latestCommand, 0U))
    {
      telemetry.last_command_sequence = latestCommand.sequence;
    }

    telemetry.status_flags &=
        (uint16_t)~(COMM_STATUS_ARMED |
                    COMM_STATUS_COMMAND_LINK_OK |
                    COMM_STATUS_FAILSAFE_ACTIVE);

    if (CommInterface_GetSafetyState(&linkOk, &failsafeActive, 0U))
    {
      if (linkOk)
      {
        telemetry.status_flags |= COMM_STATUS_COMMAND_LINK_OK;
      }

      if (failsafeActive)
      {
        telemetry.status_flags |= COMM_STATUS_FAILSAFE_ACTIVE;
      }

#if APP_MOTOR_OUTPUTS_ENABLED
      if (linkOk && (!failsafeActive) &&
          ((latestCommand.control_flags & COMM_COMMAND_ARM_REQUEST) != 0U))
      {
        telemetry.status_flags |= COMM_STATUS_ARMED;
      }
#endif
    }

    frameLength = CommEncoder_BuildTelemetry(&telemetry, sequence, frame,
                                             sizeof(frame));
    if (frameLength == 0U)
    {
      continue;
    }

    if (xSemaphoreTake(commUartTxMutexHandle, pdMS_TO_TICKS(20U)) != pdTRUE)
    {
      continue;
    }

    /* Remove a stale completion token before starting a new transfer. */
    (void)xSemaphoreTake(commUartTxDoneSemaphoreHandle, 0U);

    if (HAL_UART_Transmit_IT(&COMM_UART_HANDLE, frame, frameLength) == HAL_OK)
    {
      ++sequence;
      if (xSemaphoreTake(commUartTxDoneSemaphoreHandle,
                         pdMS_TO_TICKS(COMM_UART_TX_TIMEOUT_MS)) != pdTRUE)
      {
        (void)HAL_UART_AbortTransmit(&COMM_UART_HANDLE);
      }
    }

    /* Every frame (~100 ms): MOT + YAWDBG while moving (denser CSV). */
    {
      size_t motorLineLength = BuildMotorLine(motorLine);

      (void)xSemaphoreTake(commUartTxDoneSemaphoreHandle, 0U);
      if (HAL_UART_Transmit_IT(&COMM_UART_HANDLE, (uint8_t *)motorLine,
                               (uint16_t)motorLineLength) == HAL_OK)
      {
        if (xSemaphoreTake(commUartTxDoneSemaphoreHandle,
                           pdMS_TO_TICKS(COMM_UART_TX_TIMEOUT_MS)) != pdTRUE)
        {
          (void)HAL_UART_AbortTransmit(&COMM_UART_HANDLE);
        }
      }

      if ((yawDbgActive != 0U)
#if APP_MOTION_MODES_ENABLED
          || (motionMode != (uint8_t)MOTION_MODE_OFF)
#endif
         )
      {
        size_t yawDbgLength = BuildYawDbgLine(yawDbgLine);

        (void)xSemaphoreTake(commUartTxDoneSemaphoreHandle, 0U);
        if (HAL_UART_Transmit_IT(&COMM_UART_HANDLE, (uint8_t *)yawDbgLine,
                                 (uint16_t)yawDbgLength) == HAL_OK)
        {
          if (xSemaphoreTake(commUartTxDoneSemaphoreHandle,
                             pdMS_TO_TICKS(COMM_UART_TX_TIMEOUT_MS)) != pdTRUE)
          {
            (void)HAL_UART_AbortTransmit(&COMM_UART_HANDLE);
          }
        }
      }

      if (depthDbgActive != 0U)
      {
        size_t depthDbgLength = BuildDepthDbgLine(depthDbgLine);

        (void)xSemaphoreTake(commUartTxDoneSemaphoreHandle, 0U);
        if (HAL_UART_Transmit_IT(&COMM_UART_HANDLE, (uint8_t *)depthDbgLine,
                                 (uint16_t)depthDbgLength) == HAL_OK)
        {
          if (xSemaphoreTake(commUartTxDoneSemaphoreHandle,
                             pdMS_TO_TICKS(COMM_UART_TX_TIMEOUT_MS)) != pdTRUE)
          {
            (void)HAL_UART_AbortTransmit(&COMM_UART_HANDLE);
          }
        }
      }
    }
    (void)motorLineDivider;

    (void)xSemaphoreGive(commUartTxMutexHandle);
  }
}

static void StartControlSafetyTask(void *argument)
{
  ControlCommand_t activeCommand;
  MotorOutputs_t motorOutputs;
  TelemetrySnapshot_t telemetry;
  DepthController_t depthController;
  YawController_t yawController;
  const DepthControllerConfig_t depthControllerConfig = {
    .kp = APP_DEPTH_HOLD_KP,
    .ki = APP_DEPTH_HOLD_KI,
    .kd = APP_DEPTH_HOLD_KD,
    .ke = APP_DEPTH_HOLD_KE,
    .ku = APP_DEPTH_HOLD_KU,
    .sat = APP_DEPTH_HOLD_SAT,
    .kn = APP_DEPTH_HOLD_KN,
    .sample_time_s = APP_DEPTH_HOLD_SAMPLE_TIME_S,
    .minimum_setpoint_m = 0.0f,
    .maximum_setpoint_m = APP_DEPTH_HOLD_MAX_SETPOINT_M,
    .minimum_measurement_m = -0.5f,
    .maximum_measurement_m = 31.0f,
    .measurement_filter_tau_s = APP_DEPTH_HOLD_MEASUREMENT_TAU_S,
    .maximum_output_rate_per_s = APP_DEPTH_HOLD_OUTPUT_RATE_PER_S,
    .error_deadband_m = APP_DEPTH_HOLD_ERROR_DEADBAND_M,
    .measurement_jump_m = APP_DEPTH_HOLD_MEASUREMENT_JUMP_M,
    .pwm_boost_us = APP_DEPTH_HOLD_PWM_BOOST_US,
    .rise_boost_us = APP_DEPTH_HOLD_RISE_BOOST_US,
    .pwm_limit_us = APP_DEPTH_HOLD_PWM_LIMIT_US,
    .hover_bias_permille = (float)APP_DEPTH_HOLD_HOVER_BIAS_PERMILLE,
    .overdepth_margin_m = APP_DEPTH_HOLD_OVERDEPTH_MARGIN_M,
    .absolute_max_depth_m = APP_DEPTH_HOLD_ABSOLUTE_MAX_M,
    .heave_direction = APP_DEPTH_HOLD_HEAVE_DIRECTION
  };
  const YawControllerConfig_t yawControllerConfig = {
    .kp = APP_YAW_HOLD_KP,
    .ki = APP_YAW_HOLD_KI,
    .kd = APP_YAW_HOLD_KD,
    .ke = APP_YAW_HOLD_KE,
    .ku = APP_YAW_HOLD_KU,
    .sat = APP_YAW_HOLD_SAT,
    .kn = APP_YAW_HOLD_KN,
    .sample_time_s = APP_YAW_HOLD_SAMPLE_TIME_S,
    .deadband_deg = APP_YAW_HOLD_DEADBAND_DEG,
    .complete_deg = APP_YAW_HOLD_COMPLETE_DEG,
    .pwm_boost_us = APP_YAW_HOLD_PWM_BOOST_US,
    .pwm_limit_us = APP_YAW_HOLD_PWM_LIMIT_US,
    .yaw_direction = APP_YAW_HOLD_DIRECTION
  };
#if APP_PITCH_HOLD_ENABLED
  PitchController_t pitchController;
  const PitchControllerConfig_t pitchControllerConfig = {
    .kp = APP_PITCH_HOLD_KP,
    .ki = APP_PITCH_HOLD_KI,
    .kd = APP_PITCH_HOLD_KD,
    .ke = APP_PITCH_HOLD_KE,
    .ku = APP_PITCH_HOLD_KU,
    .sat = APP_PITCH_HOLD_SAT,
    .kn = APP_PITCH_HOLD_KN,
    .sample_time_s = APP_PITCH_HOLD_SAMPLE_TIME_S,
    .deadband_deg = APP_PITCH_HOLD_DEADBAND_DEG,
    .pwm_boost_us = APP_PITCH_HOLD_PWM_BOOST_US,
    .pwm_limit_us = APP_PITCH_HOLD_PWM_LIMIT_US,
    .pitch_direction = APP_PITCH_HOLD_DIRECTION
  };
#endif
  uint32_t nowMs;
  uint32_t lastDepthSampleMs = 0U;
  uint32_t lastYawUpdateMs = 0U;
  uint32_t yawEpochSeen = 0U;
#if APP_PITCH_HOLD_ENABLED
  uint32_t lastPitchUpdateMs = 0U;
  float pitchUpdatePeriodS;
  int16_t motionPitchPermille = 0;
#endif
  uint32_t yawTurnStartMs = 0U;
  uint32_t omniStartMs = 0U;
  uint32_t cruiseDepthSettleStartMs = 0U;
#if APP_VIDEO_MISSION_ENABLED
  uint32_t videoLegStartMs = 0U;
  /* Heading held on the outbound leg; RETURN aims outbound + 180 + extra. */
  float videoOutboundYawDeg = 0.0f;
  bool videoOutboundYawValid = false;
  /* Average yaw over settle (sin/cos) so RETURN latches the NEW heading. */
  float videoSettleYawSinSum = 0.0f;
  float videoSettleYawCosSum = 0.0f;
  uint32_t videoSettleYawSamples = 0U;
#endif
  float depthUpdatePeriodS;
  float yawUpdatePeriodS;
  int16_t depthHeavePermille = 0;
  DepthTuneRequest_t depthTuneRequest;
  DepthSensorStats_t depthSensorStats;
  uint32_t depthSeenSampleMs = 0U;   /* newest sample already looked at */
  uint32_t depthLastGoodMs = 0U;     /* newest sample the PID accepted */
  uint32_t depthFrozenCount = 0U;
  uint32_t depthFailsafeRaw = 0U;
  uint8_t depthFailsafeGood = 0U;
  bool depthHadSample = false;       /* PID ran at least once in this hold */
  int16_t motionYawPermille = 0;
  PidTuneRequest_t pidTuneRequest;
  bool yawTurnComplete = false;
#if APP_SINGLE_MOTOR_TEST_ENABLED
  MotorTestRequest_t motorTestRequest;
  uint32_t motorTestEndMs = 0U;
#endif
  TickType_t lastWakeTime;
  bool linkOk = false;
  bool failsafeActive;
  bool commandSafe;
  bool controlFault;
  bool depthHoldActive;
  bool depthMissionLatched = false;
  bool statsWasArmed = false;
  bool emergencyStopLatched = false;
  int32_t latchedDepthSetpointMm = 0;
#if APP_SINGLE_MOTOR_TEST_ENABLED
  bool motorTestActive = false;
#endif

  (void)argument;
  Movement_SetNeutral(&motorOutputs);

  if ((PidController_RunSelfTest() != 0U) ||
      (DepthController_RunSelfTest() != 0U) ||
      (!DepthController_Init(&depthController, &depthControllerConfig)) ||
      (!YawController_Init(&yawController, &yawControllerConfig))
#if APP_PITCH_HOLD_ENABLED
      || (!PitchController_Init(&pitchController, &pitchControllerConfig))
#endif
     )
  {
    Error_Handler();
  }

  liveDepthPidKp = depthControllerConfig.kp;
  liveDepthPidKi = depthControllerConfig.ki;
  liveDepthPidKd = depthControllerConfig.kd;
  liveYawPidKp = yawControllerConfig.kp;
  liveYawPidKi = yawControllerConfig.ki;
  liveYawPidKd = yawControllerConfig.kd;
#if APP_PITCH_HOLD_ENABLED
  livePitchPidKp = pitchControllerConfig.kp;
  livePitchPidKi = pitchControllerConfig.ki;
  livePitchPidKd = pitchControllerConfig.kd;
#endif

#if APP_MOTOR_OUTPUTS_ENABLED || APP_MOTOR_NEUTRAL_TEST
  /* ESCs see neutral only during their startup/arming interval. */
  if (!Movement_StartPwmNeutral())
  {
    Error_Handler();
  }
  osDelay(3000U);
#endif

  lastWakeTime = xTaskGetTickCount();

  for (;;)
  {
    nowMs = HAL_GetTick();
    commandSafe = false;
    controlFault = false;
    depthHoldActive = false;

    if ((pidTuneQueueHandle != NULL) &&
        (xQueueReceive(pidTuneQueueHandle, &pidTuneRequest, 0U) == pdPASS))
    {
      if (DepthController_SetPidGains(&depthController,
                                      pidTuneRequest.kp,
                                      pidTuneRequest.ki,
                                      pidTuneRequest.kd))
      {
        liveDepthPidKp = pidTuneRequest.kp;
        liveDepthPidKi = pidTuneRequest.ki;
        liveDepthPidKd = pidTuneRequest.kd;
      }
    }

    if ((depthTuneQueueHandle != NULL) &&
        (xQueueReceive(depthTuneQueueHandle, &depthTuneRequest, 0U) == pdPASS))
    {
      (void)DepthController_SetTuning(&depthController,
                                      depthTuneRequest.hover_permille,
                                      depthTuneRequest.deadband_m,
                                      depthTuneRequest.dive_boost_us,
                                      depthTuneRequest.rise_boost_us);
    }

    /* dstat clear (command, boot, or each new arm). */
    {
      const bool armedNow =
          ((activeCommand.control_flags & COMM_COMMAND_ARM_REQUEST) != 0U);
      if (armedNow && !statsWasArmed)
      {
        depthStatsClearRequest = 1U;
      }
      statsWasArmed = armedNow;
    }
    if (depthStatsClearRequest != 0U)
    {
      DepthSensorStats_t sensorStats;

      depthStatsClearRequest = 0U;
      DepthSensorService_GetStats(&sensorStats);
      taskENTER_CRITICAL();
      (void)memset(&s_depthStats, 0, sizeof(s_depthStats));
      s_depthStats.base_samples = sensorStats.sample_count;
      s_depthStats.base_errors = sensorStats.i2c_error_count;
      s_depthStats.base_recovers = sensorStats.bus_recover_count;
      s_depthStats.base_frozen = sensorStats.frozen_event_count;
      taskEXIT_CRITICAL();
      depthController.overdepth_events = 0U;
      depthController.failsafe_events = 0U;
    }
    taskENTER_CRITICAL();
    s_depthStats.overdepth_events = depthController.overdepth_events;
    s_depthStats.failsafe_events = depthController.failsafe_events;
    taskEXIT_CRITICAL();

    if ((yawPidTuneQueueHandle != NULL) &&
        (xQueueReceive(yawPidTuneQueueHandle, &pidTuneRequest, 0U) == pdPASS))
    {
      if (YawController_SetPidGains(&yawController,
                                    pidTuneRequest.kp,
                                    pidTuneRequest.ki,
                                    pidTuneRequest.kd))
      {
        liveYawPidKp = pidTuneRequest.kp;
        liveYawPidKi = pidTuneRequest.ki;
        liveYawPidKd = pidTuneRequest.kd;
      }
    }

#if APP_PITCH_HOLD_ENABLED
    if ((pitchPidTuneQueueHandle != NULL) &&
        (xQueueReceive(pitchPidTuneQueueHandle, &pidTuneRequest, 0U) == pdPASS))
    {
      if (PitchController_SetPidGains(&pitchController,
                                      pidTuneRequest.kp,
                                      pidTuneRequest.ki,
                                      pidTuneRequest.kd))
      {
        livePitchPidKp = pidTuneRequest.kp;
        livePitchPidKi = pidTuneRequest.ki;
        livePitchPidKd = pidTuneRequest.kd;
      }
    }
#endif

    if (CommInterface_UpdateCommandSafety(nowMs,
                                           COMMAND_LINK_TIMEOUT_MS,
                                           pdMS_TO_TICKS(10U)) &&
        CommInterface_GetSafetyState(&linkOk, &failsafeActive,
                                     pdMS_TO_TICKS(10U)) &&
        CommInterface_GetCommand(&activeCommand, pdMS_TO_TICKS(10U)))
    {
      commandSafe = linkOk && (!failsafeActive);

      /* Capture an explicit Emergency Stop while the link is still alive. */
      if (linkOk &&
          ((activeCommand.control_flags & COMM_COMMAND_EMERGENCY_STOP) != 0U))
      {
        emergencyStopLatched = true;
        depthMissionLatched = false;
        verticalForceMode = 0;
#if APP_MOTION_MODES_ENABLED
        motionMode = (uint8_t)MOTION_MODE_OFF;
        motionMissionLatched = 0U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 0U;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
        videoLegStartMs = 0U;
#endif
#endif
      }

#if APP_VIDEO_MISSION_ENABLED
      /* STARTVIDEO latches its own depth target even before binary hold sync. */
      if (videoDepthRequest != 0U)
      {
        depthMissionLatched = true;
        latchedDepthSetpointMm = videoDepthSetpointMm;
        videoDepthRequest = 0U;
      }
#endif

      if (commandSafe)
      {
        emergencyStopLatched = false;

        if (((activeCommand.control_flags & COMM_COMMAND_ARM_REQUEST) != 0U) &&
            ((activeCommand.control_flags &
              COMM_COMMAND_DEPTH_HOLD_ENABLE) != 0U))
        {
          depthMissionLatched = true;
          latchedDepthSetpointMm = activeCommand.depth_setpoint_mm;
        }
#if APP_VIDEO_MISSION_ENABLED
        else if (((activeCommand.control_flags &
                   COMM_COMMAND_ARM_REQUEST) != 0U) &&
                 (videoPhase != (uint8_t)VIDEO_PHASE_IDLE))
        {
          /* Keep depth hold alive for the whole video mission. */
          depthMissionLatched = true;
          activeCommand.control_flags =
              (uint16_t)(activeCommand.control_flags |
                         COMM_COMMAND_DEPTH_HOLD_ENABLE);
          activeCommand.depth_setpoint_mm = latchedDepthSetpointMm;
        }
#endif
        else
        {
          /* disarm / hold off from the laptop clears the underwater mission. */
          depthMissionLatched = false;
#if APP_MOTION_MODES_ENABLED
          /* Intentional disarm (link still up) stops latched motion too. */
          if ((activeCommand.control_flags & COMM_COMMAND_ARM_REQUEST) == 0U)
          {
            motionMissionLatched = 0U;
            motionMode = (uint8_t)MOTION_MODE_OFF;
            cruiseAwaitDepthSettle = 0U;
#if APP_VIDEO_MISSION_ENABLED
            VideoMission_Clear();
            videoLegStartMs = 0U;
#endif
          }
#endif
        }
      }
#if APP_DEPTH_HOLD_SURVIVES_LINK_LOSS || APP_MOTION_SURVIVES_LINK_LOSS
      else if ((!emergencyStopLatched) &&
               (
#if APP_DEPTH_HOLD_SURVIVES_LINK_LOSS
                depthMissionLatched
#else
                false
#endif
#if APP_MOTION_SURVIVES_LINK_LOSS
                || (motionMissionLatched != 0U)
#endif
               ))
      {
        /* BT drop must NOT cancel depth or motion — keep last mission. */
        (void)memset(&activeCommand, 0, sizeof(activeCommand));
        activeCommand.control_flags = (uint16_t)COMM_COMMAND_ARM_REQUEST;
#if APP_DEPTH_HOLD_SURVIVES_LINK_LOSS
        if (depthMissionLatched)
        {
          activeCommand.control_flags =
              (uint16_t)(activeCommand.control_flags |
                         COMM_COMMAND_DEPTH_HOLD_ENABLE);
          activeCommand.depth_setpoint_mm = latchedDepthSetpointMm;
        }
#endif
        commandSafe = true;
      }
#endif

#if !APP_MANUAL_HORIZONTAL_ENABLED
      /* Laptop horizontal axes ignored; motion modes inject surge/yaw below. */
      activeCommand.surge_permille = 0;
      activeCommand.sway_permille = 0;
      activeCommand.yaw_permille = 0;
#endif
      activeCommand.pitch_permille = 0;

      /* Open-loop rise/dive test overrides closed-loop depth hold. */
      if (verticalForceMode != 0)
      {
        depthMissionLatched = false;
        DepthController_Disable(&depthController);
        lastDepthSampleMs = 0U;
        depthHeavePermille = 0;
        activeCommand.heave_permille = 0;
        activeCommand.control_flags =
            (uint16_t)(activeCommand.control_flags &
                       (uint16_t)(~COMM_COMMAND_DEPTH_HOLD_ENABLE));
#if APP_MOTION_MODES_ENABLED
        motionMode = (uint8_t)MOTION_MODE_OFF;
        motionMissionLatched = 0U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 0U;
        YawController_Cancel(&yawController);
        motionYawPermille = 0;
#if APP_VIDEO_MISSION_ENABLED
        VideoMission_Clear();
        videoLegStartMs = 0U;
#endif
#endif
      }

#if APP_VIDEO_MISSION_ENABLED
      /* Video start delay: stay quiet on the surface, then begin the dive. */
      if (videoPhase == (uint8_t)VIDEO_PHASE_START_DELAY)
      {
        if (videoStartPending != 0U)
        {
          videoStartPending = 0U;
          videoLegStartMs = nowMs;
        }

        if ((nowMs - videoLegStartMs) >= APP_VIDEO_START_DELAY_MS)
        {
          videoPhase = (uint8_t)VIDEO_PHASE_DEPTH_SETTLE;
          motionMode = (uint8_t)MOTION_MODE_CRUISE;
          cruiseAwaitDepthSettle = 1U;
          cruiseDepthSettleStartMs = 0U;
          headingHoldStartRequest = 1U;
          YawController_Cancel(&yawController);
          lastYawUpdateMs = 0U;
          videoOutboundYawValid = false;
          videoLegStartMs = nowMs;
          CommTest_UART_SendText((const uint8_t *)"VIDEO DIVE\r\n", 12U);
        }
        else
        {
          /* No depth hold yet: verticals stay neutral during the delay. */
          activeCommand.control_flags =
              (uint16_t)(activeCommand.control_flags &
                         (uint16_t)(~COMM_COMMAND_DEPTH_HOLD_ENABLE));
          activeCommand.heave_permille = 0;
        }
      }
#endif

      if (commandSafe &&
          (verticalForceMode == 0) &&
          ((activeCommand.control_flags & COMM_COMMAND_ARM_REQUEST) != 0U) &&
          ((activeCommand.control_flags &
            COMM_COMMAND_DEPTH_HOLD_ENABLE) != 0U))
      {
#if APP_DEPTH_HOLD_ENABLED
        const bool telemetryOk =
            CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U));
        /* Signed ages: a sample can be slightly newer than nowMs. */
        const bool sampleValid = telemetryOk &&
            ((telemetry.status_flags & COMM_STATUS_DEPTH_VALID) != 0U) &&
            (telemetry.depth_sample_at_ms != 0U) &&
            ((int32_t)(nowMs - telemetry.depth_sample_at_ms) <=
             (int32_t)APP_DEPTH_HOLD_SENSOR_STALE_MS);
        const bool freshSample = sampleValid &&
            (telemetry.depth_sample_at_ms != depthSeenSampleMs);
        bool sensorFrozen;
        bool logDepthPid = false;

        DepthSensorService_GetStats(&depthSensorStats);
        sensorFrozen = depthHadSample &&
            (depthSensorStats.frozen_event_count != depthFrozenCount);
        depthFrozenCount = depthSensorStats.frozen_event_count;

        if ((!depthController.failsafe_active) && depthHadSample &&
            (sensorFrozen ||
             ((!freshSample) &&
              ((int32_t)(nowMs - depthLastGoodMs) >
               (int32_t)APP_DEPTH_HOLD_SENSOR_STALE_MS))))
        {
          /* Depth lost: rise. The ROV is heavy, so zero thrust would sink and
           * the last command could be a dive. If this hold never had a good
           * sample (sensor missing at arm) the verticals stay at neutral. */
          depthController.failsafe_active = true;
          ++depthController.failsafe_events;
          DepthController_Disable(&depthController);
          lastDepthSampleMs = 0U;
          depthFailsafeGood = 0U;
          depthFailsafeRaw = g_raw_pressure;
          depthHeavePermille =
              (int16_t)(-APP_DEPTH_HOLD_FAILSAFE_RISE_PERMILLE *
                        APP_DEPTH_HOLD_HEAVE_DIRECTION);
          logDepthPid = true;
        }
        else if (depthController.failsafe_active)
        {
          if (freshSample)
          {
            /* A frozen sensor repeats the same raw value: not a good sample. */
            const uint32_t rawNow = g_raw_pressure;
            if (rawNow != depthFailsafeRaw)
            {
              ++depthFailsafeGood;
            }
            depthFailsafeRaw = rawNow;
            depthLastGoodMs = telemetry.depth_sample_at_ms;
            logDepthPid = true;
            if (depthFailsafeGood >= APP_DEPTH_HOLD_FAILSAFE_GOOD_SAMPLES)
            {
              depthController.failsafe_active = false;
            }
          }
          else if (sensorFrozen ||
                   ((int32_t)(nowMs - depthLastGoodMs) >
                    (int32_t)APP_DEPTH_HOLD_SENSOR_STALE_MS))
          {
            depthFailsafeGood = 0U;   /* good samples must be in a row */
          }
        }

        if (freshSample)
        {
          depthSeenSampleMs = telemetry.depth_sample_at_ms;
        }

        if (freshSample && (!depthController.failsafe_active))
        {
          depthUpdatePeriodS = (lastDepthSampleMs == 0U) ? 0.02f :
              ((float)(telemetry.depth_sample_at_ms - lastDepthSampleMs) /
               1000.0f);

          if (!DepthController_Update(
                  &depthController,
                  (float)activeCommand.depth_setpoint_mm / 1000.0f,
                  (float)telemetry.depth_mm / 1000.0f,
                  depthUpdatePeriodS,
                  &depthHeavePermille))
          {
            /* Rejected: keep the last heave; no accepted sample for
             * SENSOR_STALE_MS then starts the rise above. */
            controlFault = true;
            lastDepthSampleMs = 0U;
          }
          else
          {
            lastDepthSampleMs = telemetry.depth_sample_at_ms;
            depthLastGoodMs = telemetry.depth_sample_at_ms;
            depthHadSample = true;
          }
          logDepthPid = true;
        }

#if APP_RAW_STREAM_ENABLED
        if (logDepthPid)
        {
          /* P = PID part (us), I = dive/rise boost (us), D = 0,
           * u = final heave permille. Failsafe start and samples seen during
           * it are logged too (flag bit1), over-depth is bit2. */
          RawRecord_t rp;
          rp.type = (uint8_t)RAW_REC_DEPTH_PID;
          rp.u.pid.setpoint_mm = activeCommand.depth_setpoint_mm;
          rp.u.pid.raw_mm = sampleValid ? telemetry.depth_mm : depthDbgMeasMm;
          rp.u.pid.filtered_mm =
              (int32_t)(depthController.filtered_depth_m * 1000.0f);
          rp.u.pid.velocity_mmps =
              (int16_t)(depthController.velocity_mps * 1000.0f);
          rp.u.pid.p = (int16_t)depthController.p_permille;
          rp.u.pid.i = (int16_t)depthController.integral_permille;
          rp.u.pid.d = (int16_t)depthController.d_permille;
          rp.u.pid.out = depthHeavePermille;
          rp.u.pid.flags = 0U;
          if (depthController.failsafe_active)
          {
            rp.u.pid.flags |= RAW_PID_FLAG_FAILSAFE;
          }
          else
          {
            if (depthController.last_snapped)
            {
              rp.u.pid.flags |= RAW_PID_FLAG_SNAPPED;
            }
            if (depthController.overdepth_active)
            {
              rp.u.pid.flags |= RAW_PID_FLAG_OVERDEPTH;
            }
          }
          if (controlFault)
          {
            rp.u.pid.flags |= RAW_PID_FLAG_REJECTED;
          }
          RawStream_Push(&rp);
        }
#endif

        if (telemetryOk)
        {
          DepthStats_Tick(nowMs, sampleValid && (!controlFault),
                          telemetry.depth_mm,
                          depthController.failsafe_active);
        }
        activeCommand.heave_permille = depthHeavePermille;
        depthHoldActive = sampleValid || (depthHeavePermille != 0) ||
                          depthMissionLatched;
        PublishDepthDebug(
            (float)activeCommand.depth_setpoint_mm / 1000.0f,
            sampleValid ? ((float)telemetry.depth_mm / 1000.0f) :
                          ((float)depthDbgMeasMm / 1000.0f),
            depthHeavePermille,
            depthHoldActive ? 1U : 0U);
#else
        /* Depth hold compiled out — ignore quietly. */
#endif
      }
      else
      {
        DepthController_Disable(&depthController);
        lastDepthSampleMs = 0U;
        depthHeavePermille = 0;
        depthController.failsafe_active = false;
        depthHadSample = false;
        depthSeenSampleMs = 0U;
        /* Until depth-hold is armed from the laptop, keep heave neutral too. */
        activeCommand.heave_permille = 0;
        PublishDepthDebug(0.0f, 0.0f, 0, 0U);
      }

#if APP_MOTION_MODES_ENABLED
      /* Forward / back / yaw180 can run together with depth-hold. */
      {
        const bool motionArmed =
            ((activeCommand.control_flags & COMM_COMMAND_ARM_REQUEST) != 0U);

        if ((!motionArmed) && (motionMode != (uint8_t)MOTION_MODE_OFF))
        {
          motionMode = (uint8_t)MOTION_MODE_OFF;
          motionMissionLatched = 0U;
        cruiseAwaitDepthSettle = 0U;
          yawTurnStartRequest = 0U;
          headingHoldStartRequest = 0U;
          YawController_Cancel(&yawController);
          motionYawPermille = 0;
          lastYawUpdateMs = 0U;
        }
      }

      /* The IMU restarted: its heading zero moved, so every remembered yaw is
       * wrong now. Never steer to an old target. A turn is stopped (nobody
       * knows how far it got); a heading hold steers 0 until the yaw is valid
       * again and then locks the heading of that moment. */
      if (CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)) &&
          (telemetry.yaw_epoch != yawEpochSeen))
      {
        const bool yawWasActive = YawController_IsActive(&yawController);

        yawEpochSeen = telemetry.yaw_epoch;
        YawController_Cancel(&yawController);
        motionYawPermille = 0;
        lastYawUpdateMs = 0U;
#if APP_VIDEO_MISSION_ENABLED
        videoOutboundYawValid = false;
        videoSettleYawSinSum = 0.0f;
        videoSettleYawCosSum = 0.0f;
        videoSettleYawSamples = 0U;
#endif
        if (yawWasActive && (motionMode == (uint8_t)MOTION_MODE_YAW_TURN))
        {
          motionMode = (uint8_t)MOTION_MODE_OFF;
          motionMissionLatched = 0U;
#if APP_VIDEO_MISSION_ENABLED
          VideoMission_Clear();
          videoLegStartMs = 0U;
#endif
          CommTest_UART_SendText((const uint8_t *)"YAW LOST\r\n", 10U);
        }
        else if (yawWasActive)
        {
          headingHoldStartRequest = 1U;
          CommTest_UART_SendText((const uint8_t *)"YAW RELOCK\r\n", 12U);
        }
      }

      if ((verticalForceMode == 0) &&
          (motionMode != (uint8_t)MOTION_MODE_OFF) &&
          ((activeCommand.control_flags & COMM_COMMAND_ARM_REQUEST) != 0U))
      {
        int16_t omniSurge = 0;
        int16_t omniSway = 0;
        int16_t omniYaw = 0;
        bool omniDone = false;

        activeCommand.sway_permille = 0;

        /* Timed here, not on the laptop, so a Bluetooth drop cannot leave the
         * ROV driving. A new OMNI line restarts the clock. */
        taskENTER_CRITICAL();
        if (motionMode == (uint8_t)MOTION_MODE_OMNI)
        {
          if (omniStartPending != 0U)
          {
            omniStartPending = 0U;
            omniStartMs = nowMs;
          }
          if ((nowMs - omniStartMs) >= omniDurationMs)
          {
            motionMode = (uint8_t)MOTION_MODE_OFF;
            motionMissionLatched = 0U;
            headingHoldStartRequest = 0U;
            omniDone = true;
          }
          else
          {
            omniSurge = omniSurgePermille;
            omniSway = omniSwayPermille;
            omniYaw = omniYawPermille;
          }
        }
        taskEXIT_CRITICAL();

        if (omniDone)
        {
          YawController_Cancel(&yawController);
          motionYawPermille = 0;
          lastYawUpdateMs = 0U;
          PublishYawDebug(0.0f, 0.0f, 0.0f, 0, 0U);
          CommTest_UART_SendText((const uint8_t *)"OMNI DONE\r\n", 11U);
        }

        if ((motionMode == (uint8_t)MOTION_MODE_FORWARD) ||
            (motionMode == (uint8_t)MOTION_MODE_BACKWARD))
        {
          /* Plain forward/back: open-loop surge only (can drift). */
          float yawDegLog = 0.0f;

          YawController_Cancel(&yawController);
          activeCommand.surge_permille =
              (motionMode == (uint8_t)MOTION_MODE_FORWARD) ?
                  (int16_t)APP_MOTION_SURGE_PERMILLE :
                  (int16_t)(-APP_MOTION_SURGE_PERMILLE);
          activeCommand.yaw_permille = 0;
          motionYawPermille = 0;
          if (CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)) &&
              ((telemetry.status_flags & COMM_STATUS_YAW_VALID) != 0U))
          {
            yawDegLog = (float)telemetry.yaw_cdeg / 100.0f;
          }
          /* Open-loop: no heading target — log measured only (target stays 0). */
          PublishYawDebug(0.0f, yawDegLog, 0.0f, 0, 1U);
        }
        else if (motionMode == (uint8_t)MOTION_MODE_OPEN_YAW)
        {
          /* Timed spin for video hardcoded turn / post-turn settle (yaw=0). */
          float yawDegLog = 0.0f;
          int16_t openYawCmd = 0;

          YawController_Cancel(&yawController);
          activeCommand.surge_permille = 0;
          activeCommand.sway_permille = 0;
#if APP_VIDEO_MISSION_ENABLED
          if (videoPhase == (uint8_t)VIDEO_PHASE_HARD_TURN)
          {
            openYawCmd = videoHardYawPermille;
          }
#endif
          motionYawPermille = openYawCmd;
          activeCommand.yaw_permille = openYawCmd;
          if (CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)) &&
              ((telemetry.status_flags & COMM_STATUS_YAW_VALID) != 0U))
          {
            yawDegLog = (float)telemetry.yaw_cdeg / 100.0f;
#if APP_VIDEO_MISSION_ENABLED
            /* Collect heading samples while quiet so RETURN does not reuse
             * the outbound target or a single noisy mag reading. */
            if (videoPhase == (uint8_t)VIDEO_PHASE_POST_TURN_SETTLE)
            {
              const float yawRad = yawDegLog * 0.01745329252f;
              videoSettleYawSinSum += sinf(yawRad);
              videoSettleYawCosSum += cosf(yawRad);
              videoSettleYawSamples++;
            }
#endif
          }
          PublishYawDebug(0.0f, yawDegLog, 0.0f, openYawCmd, 1U);
        }
        else if ((motionMode == (uint8_t)MOTION_MODE_OMNI) && (omniYaw != 0))
        {
          /* Turning while moving: open-loop yaw, no heading lock. */
          float yawDegLog = 0.0f;

          YawController_Cancel(&yawController);
          lastYawUpdateMs = 0U;
          activeCommand.surge_permille = omniSurge;
          activeCommand.sway_permille = omniSway;
          activeCommand.yaw_permille = omniYaw;
          motionYawPermille = omniYaw;
          if (CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)) &&
              ((telemetry.status_flags & COMM_STATUS_YAW_VALID) != 0U))
          {
            yawDegLog = (float)telemetry.yaw_cdeg / 100.0f;
          }
          PublishYawDebug(0.0f, yawDegLog, 0.0f, omniYaw, 1U);
        }
        else if ((motionMode == (uint8_t)MOTION_MODE_CRUISE) ||
                 (motionMode == (uint8_t)MOTION_MODE_OMNI) ||
                 (motionMode == (uint8_t)MOTION_MODE_CRUISE_BACK) ||
                 (motionMode == (uint8_t)MOTION_MODE_STRAFE_LEFT) ||
                 (motionMode == (uint8_t)MOTION_MODE_STRAFE_RIGHT) ||
                 (motionMode == (uint8_t)MOTION_MODE_HEADING_HOLD))
        {
          bool cruiseReady = true;
#if APP_CRUISE_WAIT_DEPTH_SETTLE
          /* With depth-hold armed, hold surge/yaw-latch until depth is stable
           * near the setpoint so batched "depth + cruise" locks heading deep. */
          if (((motionMode == (uint8_t)MOTION_MODE_CRUISE) ||
               (motionMode == (uint8_t)MOTION_MODE_CRUISE_BACK)) &&
              (cruiseAwaitDepthSettle != 0U) &&
              (depthMissionLatched ||
               ((activeCommand.control_flags &
                 COMM_COMMAND_DEPTH_HOLD_ENABLE) != 0U)))
          {
            float depthSetM;
            float depthMeasM;
            float depthErrM;

            cruiseReady = false;
            depthSetM = (float)((depthMissionLatched != false) ?
                                latchedDepthSetpointMm :
                                activeCommand.depth_setpoint_mm) /
                        1000.0f;

            if (CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)) &&
                ((telemetry.status_flags & COMM_STATUS_DEPTH_VALID) != 0U))
            {
              depthMeasM = (float)telemetry.depth_mm / 1000.0f;
              depthErrM = depthSetM - depthMeasM;
              if (depthErrM < 0.0f)
              {
                depthErrM = -depthErrM;
              }

              {
                float settleBandM = APP_CRUISE_DEPTH_SETTLE_BAND_M;
                uint32_t settleHoldMs = APP_CRUISE_DEPTH_SETTLE_MS;
#if APP_VIDEO_MISSION_ENABLED
                if (videoPhase == (uint8_t)VIDEO_PHASE_DEPTH_SETTLE)
                {
                  settleBandM = APP_VIDEO_DEPTH_SETTLE_BAND_M;
                  settleHoldMs = APP_VIDEO_DEPTH_SETTLE_MS;
                }
#endif
                if (depthErrM <= settleBandM)
                {
                  if (cruiseDepthSettleStartMs == 0U)
                  {
                    cruiseDepthSettleStartMs = nowMs;
                  }
                  if ((nowMs - cruiseDepthSettleStartMs) >= settleHoldMs)
                  {
                    cruiseReady = true;
                    cruiseAwaitDepthSettle = 0U;
                    cruiseDepthSettleStartMs = 0U;
                    /* Relatch heading now that we are near target depth. */
                    headingHoldStartRequest = 1U;
                    YawController_Cancel(&yawController);
                    lastYawUpdateMs = 0U;
                  }
                }
                else
                {
                  cruiseDepthSettleStartMs = 0U;
                }
              }
            }
            else
            {
              cruiseDepthSettleStartMs = 0U;
            }
          }
          else if ((motionMode == (uint8_t)MOTION_MODE_CRUISE) ||
                   (motionMode == (uint8_t)MOTION_MODE_CRUISE_BACK))
          {
            /* Surface cruise (no depth hold): start immediately. */
            cruiseAwaitDepthSettle = 0U;
            cruiseDepthSettleStartMs = 0U;
          }
#endif

          if (motionMode == (uint8_t)MOTION_MODE_CRUISE)
          {
            {
              int16_t surgeCmd = (int16_t)APP_MOTION_SURGE_PERMILLE;
#if APP_VIDEO_MISSION_ENABLED
              if ((videoPhase == (uint8_t)VIDEO_PHASE_OUTBOUND) ||
                  (videoPhase == (uint8_t)VIDEO_PHASE_RETURN))
              {
                surgeCmd = (int16_t)APP_VIDEO_SURGE_PERMILLE;
              }
#endif
              activeCommand.surge_permille = cruiseReady ? surgeCmd : 0;
            }
#if APP_VIDEO_MISSION_ENABLED
            /* After a video turn: wait until NEW heading is latched. */
            if ((videoReturnHeadingPending != 0U) &&
                (videoPhase == (uint8_t)VIDEO_PHASE_RETURN))
            {
              activeCommand.surge_permille = 0;
            }
#endif
          }
          else if (motionMode == (uint8_t)MOTION_MODE_CRUISE_BACK)
          {
            activeCommand.surge_permille =
                cruiseReady ? (int16_t)(-APP_MOTION_SURGE_PERMILLE) : 0;
          }
          else if (motionMode == (uint8_t)MOTION_MODE_OMNI)
          {
            activeCommand.surge_permille = omniSurge;
            activeCommand.sway_permille = omniSway;
          }
          else if (motionMode == (uint8_t)MOTION_MODE_HEADING_HOLD)
          {
            /* Yaw PID only — keep surge/sway at zero for home tuning. */
            activeCommand.surge_permille = 0;
            activeCommand.sway_permille = 0;
          }
          else
          {
            /* Positive sway = strafe right (diagonal pairs FL+RR vs FR+RL). */
            activeCommand.surge_permille = 0;
            activeCommand.sway_permille =
                (motionMode == (uint8_t)MOTION_MODE_STRAFE_RIGHT) ?
                    (int16_t)APP_MOTION_SWAY_PERMILLE :
                    (int16_t)(-APP_MOTION_SWAY_PERMILLE);
          }

#if APP_MOTION_HEADING_HOLD_ENABLED
          /* Yaw PID locks heading so the path stays a straight line.
           * Depth hold is not required — leave hold off for surface tests. */
          if (cruiseReady &&
              CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)) &&
              Control_ImuUsable(&telemetry, COMM_STATUS_YAW_VALID, nowMs))
          {
            float yawDeg = (float)telemetry.yaw_cdeg / 100.0f;
            bool holdComplete = false;

            if (headingHoldStartRequest != 0U)
            {
              float latchYawDeg = yawDeg;
#if APP_VIDEO_MISSION_ENABLED
              /* Prefer settle-window average so RETURN is not the outbound target. */
              if ((videoReturnHeadingPending != 0U) &&
                  (videoSettleYawSamples > 0U))
              {
                latchYawDeg = YawController_Wrap180(
                    atan2f(videoSettleYawSinSum, videoSettleYawCosSum) *
                    57.2957795f);
              }
#endif
              (void)YawController_SetDirection(&yawController,
                                               liveYawDirection);
              if (YawController_StartHold(&yawController, latchYawDeg))
              {
                headingHoldStartRequest = 0U;
                lastYawUpdateMs = nowMs;
#if APP_VIDEO_MISSION_ENABLED
                videoReturnHeadingPending = 0U;
                videoSettleYawSinSum = 0.0f;
                videoSettleYawCosSum = 0.0f;
                videoSettleYawSamples = 0U;
#endif
              }
            }

            if (lastYawUpdateMs == 0U)
            {
              yawUpdatePeriodS = 0.02f;
            }
            else
            {
              yawUpdatePeriodS =
                  (float)(nowMs - lastYawUpdateMs) / 1000.0f;
            }
            if (yawUpdatePeriodS < 0.001f)
            {
              yawUpdatePeriodS = 0.02f;
            }
            else if (yawUpdatePeriodS > 0.2f)
            {
              /* Never kill cruise on a stalled sample — clamp and continue. */
              yawUpdatePeriodS = 0.2f;
            }

            if (YawController_Update(&yawController,
                                     yawDeg,
                                     yawUpdatePeriodS,
                                     &motionYawPermille,
                                     &holdComplete))
            {
              lastYawUpdateMs = nowMs;
              /* Cruise: limit yaw authority so a bad correction cannot spin. */
              if (((motionMode == (uint8_t)MOTION_MODE_CRUISE) ||
                   (motionMode == (uint8_t)MOTION_MODE_OMNI) ||
                   (motionMode == (uint8_t)MOTION_MODE_CRUISE_BACK)) &&
                  (motionYawPermille > (int16_t)APP_CRUISE_YAW_CMD_LIMIT_PERMILLE))
              {
                motionYawPermille =
                    (int16_t)APP_CRUISE_YAW_CMD_LIMIT_PERMILLE;
              }
              else if (((motionMode == (uint8_t)MOTION_MODE_CRUISE) ||
                        (motionMode == (uint8_t)MOTION_MODE_OMNI) ||
                        (motionMode == (uint8_t)MOTION_MODE_CRUISE_BACK)) &&
                       (motionYawPermille <
                        (int16_t)(-APP_CRUISE_YAW_CMD_LIMIT_PERMILLE)))
              {
                motionYawPermille =
                    (int16_t)(-APP_CRUISE_YAW_CMD_LIMIT_PERMILLE);
              }
              activeCommand.yaw_permille = motionYawPermille;
              PublishYawDebug(
                  YawController_GetTargetDeg(&yawController),
                  yawDeg,
                  YawController_Wrap180(
                      YawController_GetTargetDeg(&yawController) - yawDeg),
                  motionYawPermille,
                  1U);
            }
            else
            {
              /* Keep surge/sway; only drop the yaw correction this tick. */
              motionYawPermille = 0;
              activeCommand.yaw_permille = 0;
              PublishYawDebug(
                  YawController_GetTargetDeg(&yawController),
                  yawDeg, 0.0f, 0, 1U);
            }
            (void)holdComplete;
          }
          else
          {
            /* No mag yaw yet — keep open-loop surge/strafe running. */
            activeCommand.yaw_permille = 0;
            PublishYawDebug(0.0f, 0.0f, 0.0f, 0, 0U);
          }
#else
          YawController_Cancel(&yawController);
          activeCommand.yaw_permille = 0;
          motionYawPermille = 0;
          PublishYawDebug(0.0f, 0.0f, 0.0f, 0, 0U);
#endif
        }
        else if (motionMode == (uint8_t)MOTION_MODE_YAW_TURN)
        {
          activeCommand.surge_permille = 0;
          if (CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)) &&
              Control_ImuUsable(&telemetry, COMM_STATUS_YAW_VALID, nowMs))
          {
            float yawDeg = (float)telemetry.yaw_cdeg / 100.0f;

            if (yawTurnStartRequest != 0U)
            {
              (void)YawController_SetDirection(&yawController,
                                               liveYawDirection);
              if (YawController_StartTurn(&yawController, yawDeg,
                                          yawTurnDeltaDeg))
              {
                yawTurnStartRequest = 0U;
                lastYawUpdateMs = nowMs;
                yawTurnStartMs = nowMs;
              }
              else
              {
                motionMode = (uint8_t)MOTION_MODE_OFF;
#if APP_VIDEO_MISSION_ENABLED
                VideoMission_Clear();
                videoLegStartMs = 0U;
#endif
              }
            }

            if (lastYawUpdateMs == 0U)
            {
              yawUpdatePeriodS = 0.02f;
            }
            else
            {
              yawUpdatePeriodS =
                  (float)(nowMs - lastYawUpdateMs) / 1000.0f;
            }
            if (yawUpdatePeriodS < 0.001f)
            {
              yawUpdatePeriodS = 0.02f;
            }

            yawTurnComplete = false;
            if (!YawController_Update(&yawController,
                                      yawDeg,
                                      yawUpdatePeriodS,
                                      &motionYawPermille,
                                      &yawTurnComplete))
            {
              controlFault = true;
              motionMode = (uint8_t)MOTION_MODE_OFF;
              motionYawPermille = 0;
#if APP_VIDEO_MISSION_ENABLED
              VideoMission_Clear();
              videoLegStartMs = 0U;
#endif
            }
            else
            {
              lastYawUpdateMs = nowMs;
#if APP_VIDEO_MISSION_ENABLED
              /* Soften only the STARTVIDEO IMU 180 (leave left/right normal). */
              if (videoPhase == (uint8_t)VIDEO_PHASE_TURN180)
              {
                if (motionYawPermille >
                    (int16_t)APP_VIDEO_TURN_YAW_CMD_LIMIT_PERMILLE)
                {
                  motionYawPermille =
                      (int16_t)APP_VIDEO_TURN_YAW_CMD_LIMIT_PERMILLE;
                }
                else if (motionYawPermille <
                         (int16_t)(-APP_VIDEO_TURN_YAW_CMD_LIMIT_PERMILLE))
                {
                  motionYawPermille =
                      (int16_t)(-APP_VIDEO_TURN_YAW_CMD_LIMIT_PERMILLE);
                }
              }
#endif
              activeCommand.yaw_permille = motionYawPermille;
              if (yawTurnComplete)
              {
#if APP_VIDEO_MISSION_ENABLED
                if (videoPhase == (uint8_t)VIDEO_PHASE_TURN180)
                {
                  /* After 180: cruise back on the NEW heading (re-latch). */
                  videoPhase = (uint8_t)VIDEO_PHASE_RETURN;
                  motionMode = (uint8_t)MOTION_MODE_CRUISE;
                  cruiseAwaitDepthSettle = 0U;
                  yawTurnStartRequest = 0U;
                  headingHoldStartRequest = 1U;
                  videoReturnHeadingPending = 1U;
                  videoSettleYawSinSum = 0.0f;
                  videoSettleYawCosSum = 0.0f;
                  videoSettleYawSamples = 0U;
                  YawController_Cancel(&yawController);
                  (void)YawController_SetDirection(&yawController,
                                                   liveYawDirection);
                  {
                    /* Aim exactly opposite the outbound line (+ extra),
                     * not wherever the turn happened to stop. */
                    float returnYawDeg = yawDeg;
                    if (videoOutboundYawValid)
                    {
                      returnYawDeg = YawController_Wrap180(
                          videoOutboundYawDeg +
                          ((float)yawController.config.yaw_direction *
                           (float)APP_VIDEO_TURN_SIGN *
                           (180.0f + APP_VIDEO_TURN_EXTRA_DEG)));
                    }
                    if (YawController_StartHold(&yawController, returnYawDeg))
                    {
                      headingHoldStartRequest = 0U;
                      videoReturnHeadingPending = 0U;
                      lastYawUpdateMs = nowMs;
                    }
                  }
                  videoOutboundYawValid = false;
                  videoLegStartMs = nowMs;
                  activeCommand.yaw_permille = 0;
                  CommTest_UART_SendText((const uint8_t *)"VIDEO RETURN\r\n",
                                         14U);
                }
                else
#endif
                {
                  motionMode = (uint8_t)MOTION_MODE_OFF;
                  activeCommand.yaw_permille = 0;
                  CommTest_UART_SendText((const uint8_t *)"YAW DONE\r\n",
                                         10U);
                }
              }
              else if (yawController.active &&
                       ((nowMs - yawTurnStartMs) >
                        APP_MOTION_TURN_TIMEOUT_MS))
              {
                /* Wrong heading polarity or stuck: give up instead of spinning. */
                motionMode = (uint8_t)MOTION_MODE_OFF;
                YawController_Cancel(&yawController);
                motionYawPermille = 0;
                activeCommand.yaw_permille = 0;
#if APP_VIDEO_MISSION_ENABLED
                VideoMission_Clear();
                videoLegStartMs = 0U;
#endif
                CommTest_UART_SendText((const uint8_t *)"YAW TIMEOUT\r\n",
                                       13U);
              }
            }
          }
          else
          {
            /* No valid mag yaw yet — hold still and wait. */
            activeCommand.yaw_permille = 0;
          }
        }

#if APP_VIDEO_MISSION_ENABLED
        /* Sequencer runs after cruise/turn update so settle flags are fresh. */
        if (videoPhase == (uint8_t)VIDEO_PHASE_DEPTH_SETTLE)
        {
          /* Do not eat the video's time budget: after the timeout drive on
           * (depth PID keeps working) and latch heading where we are. */
          if ((motionMode == (uint8_t)MOTION_MODE_CRUISE) &&
              (cruiseAwaitDepthSettle != 0U) &&
              ((nowMs - videoLegStartMs) >=
               APP_VIDEO_DEPTH_SETTLE_TIMEOUT_MS))
          {
            cruiseAwaitDepthSettle = 0U;
            cruiseDepthSettleStartMs = 0U;
            headingHoldStartRequest = 1U;
            YawController_Cancel(&yawController);
            lastYawUpdateMs = 0U;
            CommTest_UART_SendText((const uint8_t *)"VIDEO DEPTH SLOW\r\n",
                                   18U);
          }

          if ((motionMode == (uint8_t)MOTION_MODE_CRUISE) &&
              (cruiseAwaitDepthSettle == 0U))
          {
            videoPhase = (uint8_t)VIDEO_PHASE_OUTBOUND;
            videoLegStartMs = nowMs;
            CommTest_UART_SendText((const uint8_t *)"VIDEO OUT\r\n", 11U);
          }
        }
        else if (videoPhase == (uint8_t)VIDEO_PHASE_OUTBOUND)
        {
          if ((videoLegDurationMs > 0U) &&
              ((nowMs - videoLegStartMs) >= videoLegDurationMs))
          {
            if (videoUseHardTurn != 0U)
            {
              /* Timed open-loop yaw — does NOT use IMU to decide 180°. */
              videoPhase = (uint8_t)VIDEO_PHASE_HARD_TURN;
              motionMode = (uint8_t)MOTION_MODE_OPEN_YAW;
              yawTurnStartRequest = 0U;
              headingHoldStartRequest = 0U;
              cruiseAwaitDepthSettle = 0U;
              activeCommand.surge_permille = 0;
              activeCommand.yaw_permille = videoHardYawPermille;
              YawController_Cancel(&yawController);
              lastYawUpdateMs = 0U;
              videoLegStartMs = nowMs;
              CommTest_UART_SendText((const uint8_t *)"VIDEO HTURN\r\n",
                                     13U);
            }
            else
            {
              /* Remember the outbound heading so RETURN can aim exactly
               * outbound + 180 + extra (the PID turn stops ~6° short). */
              videoOutboundYawValid =
                  (yawController.active && yawController.hold_mode);
              videoOutboundYawDeg = yawController.target_yaw_deg;
              videoPhase = (uint8_t)VIDEO_PHASE_TURN180;
              motionMode = (uint8_t)MOTION_MODE_YAW_TURN;
              /* Force RIGHT/CW for video: keep |delta| <= 179 so shortest-path
               * wrap cannot flip to CCW (180+extra used to become -175°). */
              {
                /* Biggest turn that keeps the direction; RETURN hold adds
                 * the rest (180 + APP_VIDEO_TURN_EXTRA_DEG). */
                float videoTurnDeg = 179.0f;
                if (videoTurnDeg > 179.0f)
                {
                  videoTurnDeg = 179.0f;
                }
                else if (videoTurnDeg < 1.0f)
                {
                  videoTurnDeg = 1.0f;
                }
#if (APP_VIDEO_TURN_SIGN < 0)
                yawTurnDeltaDeg = -videoTurnDeg;
#else
                yawTurnDeltaDeg = videoTurnDeg;
#endif
              }
              yawTurnStartRequest = 1U;
              headingHoldStartRequest = 0U;
              cruiseAwaitDepthSettle = 0U;
              activeCommand.surge_permille = 0;
              activeCommand.yaw_permille = 0;
              YawController_Cancel(&yawController);
              lastYawUpdateMs = 0U;
              CommTest_UART_SendText((const uint8_t *)"VIDEO TURN\r\n",
                                     12U);
            }
          }
        }
        else if (videoPhase == (uint8_t)VIDEO_PHASE_HARD_TURN)
        {
          if ((videoHardTurnMs > 0U) &&
              ((nowMs - videoLegStartMs) >= videoHardTurnMs))
          {
            /* Quiet pause so mag/IMU settle before latching return heading. */
            videoPhase = (uint8_t)VIDEO_PHASE_POST_TURN_SETTLE;
            motionMode = (uint8_t)MOTION_MODE_OPEN_YAW;
            activeCommand.surge_permille = 0;
            activeCommand.yaw_permille = 0;
            motionYawPermille = 0;
            YawController_Cancel(&yawController);
            headingHoldStartRequest = 0U;
            videoSettleYawSinSum = 0.0f;
            videoSettleYawCosSum = 0.0f;
            videoSettleYawSamples = 0U;
            videoLegStartMs = nowMs;
            CommTest_UART_SendText((const uint8_t *)"VIDEO SETTLE\r\n",
                                   14U);
          }
        }
        else if (videoPhase == (uint8_t)VIDEO_PHASE_POST_TURN_SETTLE)
        {
          if ((videoPostSettleMs > 0U) &&
              ((nowMs - videoLegStartMs) >= videoPostSettleMs))
          {
            float latchYawDeg = 0.0f;
            bool haveLatchYaw = false;

            /* NEW IMU target from settle average (not the outbound target). */
            if (videoSettleYawSamples > 0U)
            {
              latchYawDeg = YawController_Wrap180(
                  atan2f(videoSettleYawSinSum, videoSettleYawCosSum) *
                  57.2957795f);
              haveLatchYaw = true;
            }
            else if (CommInterface_GetTelemetry(&telemetry,
                                                pdMS_TO_TICKS(10U)) &&
                     ((telemetry.status_flags & COMM_STATUS_YAW_VALID) != 0U))
            {
              latchYawDeg = (float)telemetry.yaw_cdeg / 100.0f;
              haveLatchYaw = true;
            }

            videoPhase = (uint8_t)VIDEO_PHASE_RETURN;
            motionMode = (uint8_t)MOTION_MODE_CRUISE;
            cruiseAwaitDepthSettle = 0U;
            yawTurnStartRequest = 0U;
            headingHoldStartRequest = 1U;
            videoReturnHeadingPending = 1U;
            YawController_Cancel(&yawController);
            if (haveLatchYaw)
            {
              (void)YawController_SetDirection(&yawController,
                                               liveYawDirection);
              if (YawController_StartHold(&yawController, latchYawDeg))
              {
                headingHoldStartRequest = 0U;
                videoReturnHeadingPending = 0U;
                lastYawUpdateMs = nowMs;
                videoSettleYawSinSum = 0.0f;
                videoSettleYawCosSum = 0.0f;
                videoSettleYawSamples = 0U;
              }
            }
            videoLegStartMs = nowMs;
            activeCommand.yaw_permille = 0;
            CommTest_UART_SendText((const uint8_t *)"VIDEO RETURN\r\n",
                                   14U);
          }
        }
        else if (videoPhase == (uint8_t)VIDEO_PHASE_RETURN)
        {
          if ((videoLegDurationMs > 0U) &&
              ((nowMs - videoLegStartMs) >= videoLegDurationMs))
          {
            videoPhase = (uint8_t)VIDEO_PHASE_IDLE;
            motionMode = (uint8_t)MOTION_MODE_OFF;
            motionMissionLatched = 0U;
            cruiseAwaitDepthSettle = 0U;
            yawTurnStartRequest = 0U;
            headingHoldStartRequest = 0U;
            activeCommand.surge_permille = 0;
            activeCommand.yaw_permille = 0;
            YawController_Cancel(&yawController);
            videoLegStartMs = 0U;
            videoUseHardTurn = 0U;
            CommTest_UART_SendText((const uint8_t *)"VIDEO DONE\r\n", 12U);
          }
        }
#endif
      }
#if APP_PITCH_HOLD_ENABLED
      else if (motionMode == (uint8_t)MOTION_MODE_PITCH_HOLD)
      {
        /* Pitch PID only — no surge/yaw so home tip-tests stay clean. */
        activeCommand.surge_permille = 0;
        activeCommand.sway_permille = 0;
        activeCommand.yaw_permille = 0;
        YawController_Cancel(&yawController);
        motionYawPermille = 0;
        lastYawUpdateMs = 0U;
        PublishYawDebug(0.0f, 0.0f, 0.0f, 0, 0U);
      }
#endif
      else if (motionMode == (uint8_t)MOTION_MODE_OFF)
      {
        YawController_Cancel(&yawController);
        motionYawPermille = 0;
        lastYawUpdateMs = 0U;
        PublishYawDebug(0.0f, 0.0f, 0.0f, 0, 0U);
      }
#endif

#if APP_PITCH_HOLD_ENABLED
      /* IMU pitch PID on vertical front/rear.
       * Default: only MOTION_MODE_PITCH_HOLD (home tip test).
       * APP_PITCH_HOLD_IN_MOTION=1 also runs it during cruise/video/turns. */
      if ((verticalForceMode == 0) &&
          ((activeCommand.control_flags & COMM_COMMAND_ARM_REQUEST) != 0U) &&
          (
#if APP_PITCH_HOLD_IN_MOTION
           (motionMode != (uint8_t)MOTION_MODE_OFF)
#else
           (motionMode == (uint8_t)MOTION_MODE_PITCH_HOLD)
#endif
          ))
      {
        if (CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)) &&
            Control_ImuUsable(&telemetry, COMM_STATUS_ATTITUDE_VALID, nowMs))
        {
          float pitchDeg = (float)telemetry.pitch_cdeg / 100.0f;
          float pitchTargetDeg = 0.0f;

#if APP_PITCH_HOLD_TARGET_LEVEL
          pitchTargetDeg = 0.0f;
#else
          pitchTargetDeg = pitchDeg;
#endif

          if ((pitchHoldStartRequest != 0U) ||
              (!PitchController_IsActive(&pitchController)))
          {
            (void)PitchController_SetDirection(&pitchController,
                                               livePitchDirection);
            if (PitchController_StartHold(&pitchController, pitchTargetDeg))
            {
              pitchHoldStartRequest = 0U;
              lastPitchUpdateMs = nowMs;
            }
          }

          if (lastPitchUpdateMs == 0U)
          {
            pitchUpdatePeriodS = 0.02f;
          }
          else
          {
            pitchUpdatePeriodS =
                (float)(nowMs - lastPitchUpdateMs) / 1000.0f;
          }
          if (pitchUpdatePeriodS < 0.001f)
          {
            pitchUpdatePeriodS = 0.02f;
          }
          else if (pitchUpdatePeriodS > 0.2f)
          {
            pitchUpdatePeriodS = 0.2f;
          }

          if (PitchController_Update(&pitchController,
                                     pitchDeg,
                                     pitchUpdatePeriodS,
                                     &motionPitchPermille))
          {
            lastPitchUpdateMs = nowMs;
            if (motionPitchPermille > (int16_t)APP_PITCH_CMD_LIMIT_PERMILLE)
            {
              motionPitchPermille = (int16_t)APP_PITCH_CMD_LIMIT_PERMILLE;
            }
            else if (motionPitchPermille <
                     (int16_t)(-APP_PITCH_CMD_LIMIT_PERMILLE))
            {
              motionPitchPermille =
                  (int16_t)(-APP_PITCH_CMD_LIMIT_PERMILLE);
            }
            activeCommand.pitch_permille = motionPitchPermille;
          }
          else
          {
            motionPitchPermille = 0;
            activeCommand.pitch_permille = 0;
          }
        }
        else
        {
          activeCommand.pitch_permille = 0;
        }
      }
      else
      {
        PitchController_Cancel(&pitchController);
        motionPitchPermille = 0;
        lastPitchUpdateMs = 0U;
        pitchHoldStartRequest = 0U;
        activeCommand.pitch_permille = 0;
      }
#endif

      if (!Movement_Compute(&activeCommand, &motorOutputs))
      {
        controlFault = true;
      }
      /* controlFault must NOT clear commandSafe / latches — that was stopping
       * cruise after a few minutes on a stale depth or yaw sample. */
      (void)controlFault;
    }
    else if (
#if APP_MOTION_MODES_ENABLED
             (motionMissionLatched != 0U) ||
#endif
             depthMissionLatched)
    {
      /* Mutex miss this tick: keep last PWM, do not drop the mission. */
      commandSafe = true;
    }

    if (!commandSafe && (verticalForceMode == 0))
    {
      /* Only full-stop when NOTHING is latched (idle / after mstop). */
#if APP_MOTION_MODES_ENABLED
      if ((motionMissionLatched == 0U) && (!depthMissionLatched))
#endif
      {
        Movement_SetNeutral(&motorOutputs);
        DepthController_Disable(&depthController);
        lastDepthSampleMs = 0U;
        depthHeavePermille = 0;
      }
    }
    else if (!commandSafe && (verticalForceMode != 0))
    {
      /* Keep open-loop rise/dive alive even if binary command link times out. */
      Movement_SetNeutral(&motorOutputs);
      DepthController_Disable(&depthController);
    }

    (void)CommInterface_UpdateTelemetryStatus(
        (uint16_t)((controlFault ? COMM_STATUS_CONTROL_FAULT : 0U) |
                   (depthHoldActive ? COMM_STATUS_DEPTH_HOLD_ACTIVE : 0U)),
        (uint16_t)((controlFault ? 0U : COMM_STATUS_CONTROL_FAULT) |
                   (depthHoldActive ? 0U : COMM_STATUS_DEPTH_HOLD_ACTIVE)),
        pdMS_TO_TICKS(10U));

#if APP_SINGLE_MOTOR_TEST_ENABLED
    if (motorTestActive &&
        ((int32_t)(HAL_GetTick() - motorTestEndMs) >= 0))
    {
      motorTestActive = false;
    }

    if ((!motorTestActive) &&
        (motorTestQueueHandle != NULL) &&
        (xQueueReceive(motorTestQueueHandle, &motorTestRequest, 0U) == pdPASS))
    {
      motorTestActive = true;
      motorTestEndMs = HAL_GetTick() + SINGLE_MOTOR_TEST_DURATION_MS;
    }
#if APP_AUTO_MOTOR_TEST
    {
      static uint8_t autoMotorIndex = 0U;
      static uint32_t autoMotorNextMs = 0U;

      if (autoMotorNextMs == 0U)
      {
        autoMotorNextMs = HAL_GetTick() + 10000U; /* ESC arm time */
      }
      if ((!motorTestActive) && (autoMotorIndex < 8U) &&
          ((int32_t)(HAL_GetTick() - autoMotorNextMs) >= 0))
      {
        motorTestRequest.motor_index = autoMotorIndex;
        motorTestRequest.direction = 1;
        motorTestActive = true;
        motorTestEndMs = HAL_GetTick() + SINGLE_MOTOR_TEST_DURATION_MS;
        autoMotorNextMs = motorTestEndMs + 2000U;
        autoMotorIndex++;
      }
    }
#endif
#endif

#if APP_MOTOR_OUTPUTS_ENABLED
    /* A validation-build hardware boundary: never exceed the configured
       low-power PWM delta even if a valid packet requests full thrust. */
    Movement_LimitPwmDelta(&motorOutputs, APP_MOTOR_OUTPUT_LIMIT_US);

    if (verticalForceMode != 0)
    {
      /* Match depth-hold heave polarity: +heave dives when HEAVE_DIRECTION=+1. */
      int16_t forceHeave =
          (int16_t)((verticalForceMode > 0) ?
                        (-1000 * APP_DEPTH_HOLD_HEAVE_DIRECTION) :
                        (1000 * APP_DEPTH_HOLD_HEAVE_DIRECTION));
      (void)Movement_SetAllVerticalHeave(&motorOutputs, forceHeave);
      Movement_LimitPwmDelta(&motorOutputs, APP_MOTOR_OUTPUT_LIMIT_US);
    }
#if APP_SINGLE_MOTOR_TEST_ENABLED
    else if (motorTestActive)
    {
      (void)Movement_SetSingleMotorTest(&motorOutputs,
                                        motorTestRequest.motor_index,
                                        motorTestRequest.direction);
    }
#endif
    PublishMotorSnapshot(&motorOutputs);
    Movement_Apply(&motorOutputs);
#if APP_RAW_STREAM_ENABLED
    /* 10 Hz log record, queued without blocking after the PWM is applied. */
    {
      static uint32_t lastMotorLogMs = 0U;

      if ((HAL_GetTick() - lastMotorLogMs) >= 100U)
      {
        RawRecord_t rm;
#if APP_SINGLE_MOTOR_TEST_ENABLED
        const bool motorTest = motorTestActive;
#else
        const bool motorTest = false;
#endif
        const uint16_t flags = activeCommand.control_flags;

        lastMotorLogMs = HAL_GetTick();
        rm.type = (uint8_t)RAW_REC_MOTORS;
        rm.u.motors.mode = ActiveModeName(motorTest, depthHoldActive);
        rm.u.motors.pwm[0] = motorOutputs.vertical_fl;
        rm.u.motors.pwm[1] = motorOutputs.vertical_fr;
        rm.u.motors.pwm[2] = motorOutputs.vertical_rl;
        rm.u.motors.pwm[3] = motorOutputs.vertical_rr;
        rm.u.motors.pwm[4] = motorOutputs.horizontal_fl;
        rm.u.motors.pwm[5] = motorOutputs.horizontal_fr;
        rm.u.motors.pwm[6] = motorOutputs.horizontal_rl;
        rm.u.motors.pwm[7] = motorOutputs.horizontal_rr;
        if (verticalForceMode != 0)
        {
          rm.u.motors.heave = (int16_t)((verticalForceMode > 0) ?
              (-1000 * APP_DEPTH_HOLD_HEAVE_DIRECTION) :
              (1000 * APP_DEPTH_HOLD_HEAVE_DIRECTION));
        }
        else
        {
          rm.u.motors.heave = (commandSafe && (!motorTest)) ?
              activeCommand.heave_permille : 0;
        }
        rm.u.motors.armed =
            (commandSafe && ((flags & COMM_COMMAND_ARM_REQUEST) != 0U)) ?
                1U : 0U;
        rm.u.motors.estop =
            (emergencyStopLatched ||
             ((flags & COMM_COMMAND_EMERGENCY_STOP) != 0U)) ? 1U : 0U;
        rm.u.motors.link = linkOk ? 1U : 0U;
        rm.u.motors.hold = depthHoldActive ? 1U : 0U;
        RawStream_Push(&rm);
      }
    }
#endif
#elif APP_MOTOR_NEUTRAL_TEST
    Movement_SetNeutral(&motorOutputs);
#if APP_SINGLE_MOTOR_TEST_ENABLED
    if (motorTestActive)
    {
      (void)Movement_SetSingleMotorTest(&motorOutputs,
                                        motorTestRequest.motor_index,
                                        motorTestRequest.direction);
    }
#endif
    PublishMotorSnapshot(&motorOutputs);
    Movement_Apply(&motorOutputs);
#else
    (void)motorOutputs;
#endif

    vTaskDelayUntil(&lastWakeTime,
                    pdMS_TO_TICKS(CONTROL_SAFETY_PERIOD_MS));
  }
}

#if !APP_USE_BNO08X /* the BNO08X driver frees its own bus */
/* I2C1 (BNO055, or legacy MPU6050 + HW-290) can hang after a reset or a
 * glitch (slave holding SDA low). Release the pins, clock the bus free with
 * up to nine SCL pulses, then re-initialise the peripheral. */
static void Sensor_RecoverI2c1(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t pulse;

  (void)HAL_I2C_DeInit(&hi2c1);

  gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &gpio);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);

  for (pulse = 0U; pulse < 9U; ++pulse)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1U);
  }

  /* STOP condition: SDA low -> high while SCL is high. */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  HAL_Delay(1U);

  MX_I2C1_Init();
}
#endif

#if APP_RAW_STREAM_ENABLED && APP_USE_BNO08X
static int16_t Sensor_GyroToRaw(float dps)
{
  const float scaled = dps * 16.0f; /* RI line: 1 dps = 16, as before */

  if (scaled > 32767.0f)
  {
    return 32767;
  }
  if (scaled < -32768.0f)
  {
    return -32768;
  }
  return (int16_t)scaled;
}

static void Sensor_PushRawImu(const ImuSnapshot_t *imu, uint8_t ok)
{
  RawRecord_t record;
  uint8_t axis;

  record.type = (uint8_t)RAW_REC_IMU;
  record.u.imu.heading_cdeg = Sensor_DegreesToCentidegrees(imu->yaw_deg);
  record.u.imu.roll_cdeg = Sensor_DegreesToCentidegrees(imu->roll_deg);
  record.u.imu.pitch_cdeg = Sensor_DegreesToCentidegrees(imu->pitch_deg);
  for (axis = 0U; axis < 3U; ++axis)
  {
    record.u.imu.gyr[axis] = Sensor_GyroToRaw(imu->gyro_dps[axis]);
    record.u.imu.acc[axis] = 0; /* not measured */
    record.u.imu.mag[axis] = 0; /* not measured */
  }
  record.u.imu.calib = 0U;      /* the BNO08X path has no such value */
  record.u.imu.ok = ok;
  RawStream_Push(&record);
}
#endif

#if APP_RAW_STREAM_ENABLED && APP_USE_BNO055
static void Sensor_PushRawImu(uint8_t ok)
{
  RawRecord_t record;
  uint8_t axis;

  record.type = (uint8_t)RAW_REC_IMU;
  record.u.imu.heading_cdeg =
      Sensor_DegreesToCentidegrees(Sensor_Heading360ToYaw180(bno055.heading_deg));
  record.u.imu.roll_cdeg = Sensor_DegreesToCentidegrees(bno055.roll_deg);
  record.u.imu.pitch_cdeg = Sensor_DegreesToCentidegrees(bno055.pitch_deg);
  for (axis = 0U; axis < 3U; ++axis)
  {
    record.u.imu.acc[axis] = bno055.acc_raw[axis];
    record.u.imu.gyr[axis] = bno055.gyr_raw[axis];
    record.u.imu.mag[axis] = bno055.mag_raw[axis];
  }
  record.u.imu.calib = bno055.calib_raw;
  record.u.imu.ok = ok;
  RawStream_Push(&record);
}
#endif

static void StartSensorTask(void *argument)
{
#if !APP_USE_BNO08X
  uint32_t lastI2c1RecoverMs = 0U;
  uint8_t magFailCount = 0U;
#endif
  TelemetrySnapshot_t telemetry;
  DepthSensorSnapshot_t depthSnapshot;
  uint32_t nowMs;
  uint32_t lastImuDataMs = 0U;
  bool imuDetected = false;
  bool imuInitialized = false;
  bool imuValid = false;
  float filteredYawDeg = 0.0f;
  TickType_t lastWakeTime;
#if !APP_USE_BNO08X
  uint32_t lastMagDataMs = 0U;
  uint32_t lastImuRetryMs;
  bool magDetected = false;
  bool magInitialized = false;
  bool magValid = false;
#endif
#if APP_USE_BNO08X
  ImuSnapshot_t imuSnapshot;
#if APP_RAW_STREAM_ENABLED
  uint32_t lastImuLogMs = 0U;
  uint32_t lastImuLogSample = 0U;
#endif
#elif APP_USE_BNO055
  uint32_t lastBnoReadMs = 0U;
  uint8_t bnoAddr = BNO055_ADDR_A_7BIT;
  const uint8_t bnoCandidates[2] = {BNO055_ADDR_A_7BIT, BNO055_ADDR_B_7BIT};
  uint8_t bnoIndex;
#else
  uint32_t lastImuStartMs = 0U;
  uint32_t lastMagReadMs = 0U;
  uint32_t lastMagRetryMs;
  uint8_t imuAddress = MPU6050_ADDR;
  HAL_StatusTypeDef magReadStatus;
#if APP_KALMAN_ENABLED
  uint32_t lastYawFilterMs = 0U;
  float yawDtS;
  Kalman1D_t yawKalman;
#endif
#endif

  (void)argument;

  /* Let power and the shared telemetry snapshot settle before sensor reset. */
  osDelay(100U);
  nowMs = HAL_GetTick();
#if !APP_USE_BNO08X
  lastImuRetryMs = nowMs - SENSOR_RETRY_PERIOD_MS;
#endif
#if APP_USE_MPU6050
  lastMagRetryMs = nowMs - SENSOR_RETRY_PERIOD_MS;
#if APP_KALMAN_ENABLED
  Kalman1D_Init(&yawKalman, APP_KALMAN_YAW_Q, APP_KALMAN_YAW_R);
#endif
#endif
  DepthSensorService_Init(&hi2c3);
  DepthSensorService_ResetRetry(nowMs);
  lastWakeTime = xTaskGetTickCount();

  for (;;)
  {
    nowMs = HAL_GetTick();

    /* Depth first: depth hold must never wait for the IMU / magnetometer. */
    DepthSensorService_Update(nowMs);

#if !APP_USE_BNO08X
    /* Attitude path dead for too long -> free and restart I2C1. */
    if (imuInitialized &&
        (((nowMs - lastImuDataMs) > SENSOR_I2C_RECOVER_TIMEOUT_MS) ||
         (magFailCount >= 10U)) &&
        ((nowMs - lastI2c1RecoverMs) > SENSOR_I2C_RECOVER_PERIOD_MS))
    {
      lastI2c1RecoverMs = nowMs;
      Sensor_RecoverI2c1();
      imuInitialized = false;
      magInitialized = false;
      imuDetected = false;
      magDetected = false;
      imuValid = false;
      magValid = false;
      magFailCount = 0U;
#if APP_USE_MPU6050 && APP_KALMAN_ENABLED
      Kalman1D_Reset(&yawKalman);
#endif
      lastImuRetryMs = nowMs;
#if APP_USE_MPU6050
      lastMagRetryMs = nowMs;
#endif
      nowMs = HAL_GetTick();
    }
#endif /* !APP_USE_BNO08X */

#if APP_USE_BNO08X
    /* The IMU task does all the I2C work; this only copies the result. */
    ImuService_GetSnapshot(&imuSnapshot);
    nowMs = HAL_GetTick();
    imuDetected = imuSnapshot.detected;
    imuInitialized = imuSnapshot.running;
    imuValid = imuSnapshot.valid;
    lastImuDataMs = imuSnapshot.last_data_ms;
    filteredYawDeg = imuSnapshot.yaw_deg;
    if (imuValid)
    {
      /* imuDbgAccel and imuDbgGyro stay 0: the old build put the BNO055
       * calibration levels there and the BNO08X path has none. */
      imuDbgRollCdeg = Sensor_DegreesToCentidegrees(imuSnapshot.roll_deg);
      imuDbgPitchCdeg = Sensor_DegreesToCentidegrees(imuSnapshot.pitch_deg);
    }
#if APP_RAW_STREAM_ENABLED
    if (imuInitialized && RawStream_IsEnabled() &&
        ((nowMs - lastImuLogMs) >= IMU_SAMPLE_PERIOD_MS))
    {
      lastImuLogMs = nowMs;
      Sensor_PushRawImu(&imuSnapshot,
                        (imuValid &&
                         (imuSnapshot.sample_count != lastImuLogSample)) ?
                            1U : 0U);
      lastImuLogSample = imuSnapshot.sample_count;
    }
#endif
#elif APP_USE_BNO055
    /* Adafruit BNO055 NDOF on I2C1 (ADR low=0x28, high=0x29). */
    if ((!imuInitialized) &&
        ((nowMs - lastImuRetryMs) >= SENSOR_RETRY_PERIOD_MS) &&
        (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY))
    {
      lastImuRetryMs = nowMs;
      imuDetected = false;
      magDetected = false;

      for (bnoIndex = 0U; bnoIndex < 2U; ++bnoIndex)
      {
        bnoAddr = bnoCandidates[bnoIndex];
        if (BNO055_Init(&bno055, &hi2c1, bnoAddr) == BNO055_OK)
        {
          imuDetected = true;
          magDetected = true; /* internal mag fused in NDOF */
          imuInitialized = true;
          magInitialized = true;
          imuValid = false;
          magValid = false;
          lastBnoReadMs = nowMs - IMU_SAMPLE_PERIOD_MS;
          lastImuDataMs = nowMs;
          lastMagDataMs = nowMs;
          break;
        }
      }
      nowMs = HAL_GetTick();
    }

    if (imuInitialized &&
        ((nowMs - lastBnoReadMs) >= IMU_SAMPLE_PERIOD_MS) &&
        (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY))
    {
      lastBnoReadMs = nowMs;

      if ((BNO055_ReadOrientation(&bno055) == BNO055_OK) &&
          (BNO055_ReadCalibration(&bno055) == BNO055_OK))
      {
        filteredYawDeg = Sensor_Heading360ToYaw180(bno055.heading_deg);
        imuValid = true;
        magValid = true;
        lastImuDataMs = nowMs;
        lastMagDataMs = nowMs;
        magFailCount = 0U;
        imuDbgRollCdeg = Sensor_DegreesToCentidegrees(bno055.roll_deg);
        imuDbgPitchCdeg = Sensor_DegreesToCentidegrees(bno055.pitch_deg);
        /* Pack calib into unused accel debug slots: sys/gyro/accel/mag 0..3. */
        imuDbgAccelXMg = (int16_t)bno055.calib_sys;
        imuDbgAccelYMg = (int16_t)bno055.calib_gyro;
        imuDbgAccelZMg = (int16_t)bno055.calib_accel;
        imuDbgGyroXCdps = (int16_t)bno055.calib_mag;
#if APP_RAW_STREAM_ENABLED
        if (RawStream_IsEnabled())
        {
          (void)BNO055_ReadRaw(&bno055);
          Sensor_PushRawImu(1U);
        }
#endif
      }
      else
      {
        if (magFailCount < 255U)
        {
          ++magFailCount;
        }
#if APP_RAW_STREAM_ENABLED
        if (RawStream_IsEnabled())
        {
          Sensor_PushRawImu(0U);
        }
#endif
      }
    }

    if (imuInitialized &&
        ((nowMs - lastImuDataMs) > IMU_STALE_TIMEOUT_MS))
    {
      imuValid = false;
      magValid = false;
    }
#else
    /* Detect and initialize the IMU. AD0 selects either 0x68 or 0x69. */
    if ((!imuInitialized) &&
        ((nowMs - lastImuRetryMs) >= SENSOR_RETRY_PERIOD_MS))
    {
      lastImuRetryMs = nowMs;
      imuDetected = false;

      if (HAL_I2C_IsDeviceReady(&hi2c1, MPU6050_ADDR, 2U, 5U) == HAL_OK)
      {
        imuAddress = MPU6050_ADDR;
        imuDetected = true;
      }
      else if (HAL_I2C_IsDeviceReady(&hi2c1, MPU6050_ADDR_ALT,
                                     2U, 5U) == HAL_OK)
      {
        imuAddress = MPU6050_ADDR_ALT;
        imuDetected = true;
      }

      if (imuDetected &&
          (MPU6050_Init(&mpu6050, &hi2c1, imuAddress) == HAL_OK))
      {
        imuInitialized = true;
        imuValid = false;
        lastImuStartMs = nowMs - IMU_SAMPLE_PERIOD_MS;
        lastImuDataMs = nowMs;
      }
    }

    /* Process a completed MPU6050 DMA sample before sharing I2C1. */
    if (imuInitialized)
    {
      if (mpu6050.data_ready != 0U)
      {
        MPU6050_ProcessData(&mpu6050);

        if ((mpu6050.roll >= -180.0f) && (mpu6050.roll <= 180.0f) &&
            (mpu6050.pitch >= -90.0f) && (mpu6050.pitch <= 90.0f))
        {
          imuValid = true;
          lastImuDataMs = nowMs;
          imuDbgAccelXMg = (int16_t)(mpu6050.accel_x * 1000.0f);
          imuDbgAccelYMg = (int16_t)(mpu6050.accel_y * 1000.0f);
          imuDbgAccelZMg = (int16_t)(mpu6050.accel_z * 1000.0f);
          imuDbgGyroXCdps = (int16_t)(mpu6050.gyro_x * 100.0f);
          imuDbgGyroYCdps = (int16_t)(mpu6050.gyro_y * 100.0f);
          imuDbgGyroZCdps = (int16_t)(mpu6050.gyro_z * 100.0f);
          imuDbgRollCdeg = Sensor_DegreesToCentidegrees(mpu6050.roll);
          imuDbgPitchCdeg = Sensor_DegreesToCentidegrees(mpu6050.pitch);
        }
      }

      if ((nowMs - lastImuDataMs) > IMU_STALE_TIMEOUT_MS)
      {
        imuValid = false;
      }
    }

    /* The HW-290 magnetometer is exposed on I2C1 through MPU6050 bypass. */
    if (imuInitialized && (!magInitialized) &&
        ((nowMs - lastMagRetryMs) >= SENSOR_RETRY_PERIOD_MS) &&
        (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY))
    {
      lastMagRetryMs = nowMs;
      magDetected =
          (HAL_I2C_IsDeviceReady(&hi2c1, HW290_QMC5883L_ADDR,
                                 2U, 5U) == HAL_OK) ||
          (HAL_I2C_IsDeviceReady(&hi2c1, HW290_HMC5883L_ADDR,
                                 2U, 5U) == HAL_OK);

      if (magDetected &&
          (HW290_Magnetometer_Init(&hw290Magnetometer, &hi2c1) == HAL_OK))
      {
        magInitialized = true;
        magValid = false;
        lastMagReadMs = nowMs - MAG_SAMPLE_PERIOD_MS;
        lastMagDataMs = nowMs;
      }
    }

    if (magInitialized &&
        ((nowMs - lastMagReadMs) >= MAG_SAMPLE_PERIOD_MS) &&
        (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY))
    {
      lastMagReadMs = nowMs;
      magReadStatus = HW290_Magnetometer_Read(&hw290Magnetometer);

      if (magReadStatus == HAL_OK)
      {
        (void)HW290_Magnetometer_ComputeYaw(&hw290Magnetometer,
                                            mpu6050.roll,
                                            mpu6050.pitch);
#if APP_KALMAN_ENABLED
        if (lastYawFilterMs == 0U)
        {
          yawDtS = 0.02f;
        }
        else
        {
          yawDtS = (float)(nowMs - lastYawFilterMs) * 0.001f;
        }
        lastYawFilterMs = nowMs;
        /* Gyro predicts; tilt-compensated mag corrects (wraps ±180°). */
        filteredYawDeg = Kalman1D_PredictUpdateAngleDeg(
            &yawKalman,
            mpu6050.gyro_z,
            yawDtS,
            hw290Magnetometer.yaw_deg);
#else
        filteredYawDeg = hw290Magnetometer.yaw_deg;
#endif
        magValid = true;
        lastMagDataMs = nowMs;
        magFailCount = 0U;
      }
      else if (magReadStatus == HAL_ERROR)
      {
        if (magFailCount < 255U)
        {
          ++magFailCount;
        }
      }
    }

    if (magInitialized &&
        ((nowMs - lastMagDataMs) > MAG_STALE_TIMEOUT_MS))
    {
      magValid = false;
    }

    /* Start MPU DMA last so no blocking magnetometer access overlaps it. */
    if (imuInitialized &&
        ((nowMs - lastImuStartMs) >= IMU_SAMPLE_PERIOD_MS) &&
        (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY) &&
        (MPU6050_ReadAll_DMA(&mpu6050) == HAL_OK))
    {
      lastImuStartMs = nowMs;
    }
#endif /* IMU type */

    /* Proven SD300/MS5837 driver on the robot's original I2C3 connector. */
    DepthSensorService_GetSnapshot(&depthSnapshot);

    if (CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)))
    {
      telemetry.status_flags &=
          (uint16_t)~(COMM_STATUS_IMU_DETECTED |
                      COMM_STATUS_DEPTH_SENSOR_DETECTED |
                      COMM_STATUS_MAGNETOMETER_DETECTED |
                      COMM_STATUS_SENSOR_FAULT |
                      COMM_STATUS_DEPTH_VALID |
                      COMM_STATUS_ATTITUDE_VALID |
                      COMM_STATUS_YAW_VALID);

      if (imuDetected)
      {
        telemetry.status_flags |= COMM_STATUS_IMU_DETECTED;
      }

      if (depthSnapshot.detected)
      {
        telemetry.status_flags |= COMM_STATUS_DEPTH_SENSOR_DETECTED;
      }

#if APP_USE_BNO08X
      /* No magnetometer in use: MAGNETOMETER_DETECTED stays off. */
      telemetry.yaw_epoch = imuSnapshot.yaw_epoch;
#else
      if (magDetected)
      {
        telemetry.status_flags |= COMM_STATUS_MAGNETOMETER_DETECTED;
      }
#endif

      if (imuValid)
      {
        telemetry.imu_sample_at_ms = lastImuDataMs;
#if APP_USE_BNO08X
        telemetry.roll_cdeg =
            Sensor_DegreesToCentidegrees(imuSnapshot.roll_deg);
        telemetry.pitch_cdeg =
            Sensor_DegreesToCentidegrees(imuSnapshot.pitch_deg);
#elif APP_USE_BNO055
        telemetry.roll_cdeg = Sensor_DegreesToCentidegrees(bno055.roll_deg);
        telemetry.pitch_cdeg = Sensor_DegreesToCentidegrees(bno055.pitch_deg);
#else
        telemetry.roll_cdeg = Sensor_DegreesToCentidegrees(mpu6050.roll);
        telemetry.pitch_cdeg = Sensor_DegreesToCentidegrees(mpu6050.pitch);
#endif
        telemetry.status_flags |= COMM_STATUS_ATTITUDE_VALID;
      }
      else
      {
        telemetry.roll_cdeg = 0;
        telemetry.pitch_cdeg = 0;
      }

#if APP_USE_BNO08X
      if (imuValid)
#else
      if (imuValid && magValid)
#endif
      {
        telemetry.yaw_cdeg =
            Sensor_DegreesToCentidegrees(filteredYawDeg);
        telemetry.status_flags |= COMM_STATUS_YAW_VALID;
      }
      else
      {
        telemetry.yaw_cdeg = 0;
      }

      if (depthSnapshot.valid)
      {
        telemetry.depth_mm =
            Sensor_MetresToMillimetres(depthSnapshot.depth_m);
        telemetry.depth_sample_at_ms = depthSnapshot.last_data_ms;
        telemetry.pressure_pa =
            (int32_t)(depthSnapshot.pressure_mbar * 100.0f);
        telemetry.temperature_cdeg =
            Sensor_DegreesToCentidegrees(depthSnapshot.temperature_c);
        telemetry.status_flags |= COMM_STATUS_DEPTH_VALID;
      }
      else
      {
        telemetry.depth_mm = 0;
      }

      if ((!imuInitialized) || (!depthSnapshot.initialized) ||
#if !APP_USE_BNO08X
          (!magInitialized) ||
          (magInitialized &&
           ((nowMs - lastMagDataMs) > SENSOR_FAULT_TIMEOUT_MS)) ||
#endif
          (imuInitialized &&
           ((nowMs - lastImuDataMs) > SENSOR_FAULT_TIMEOUT_MS)) ||
          (depthSnapshot.initialized &&
           ((nowMs - depthSnapshot.last_data_ms) >
            SENSOR_FAULT_TIMEOUT_MS)))
      {
        telemetry.status_flags |= COMM_STATUS_SENSOR_FAULT;
      }

      (void)CommInterface_SetTelemetry(&telemetry, pdMS_TO_TICKS(10U));
    }

    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(SENSOR_TASK_PERIOD_MS));
  }
}

/* The flag alone is not enough: a slow depth sensor recovery can delay the
 * task that clears it, so the control task checks the sample age as well. */
static bool Control_ImuUsable(const TelemetrySnapshot_t *telemetry,
                              uint16_t valid_flag, uint32_t now_ms)
{
  return ((telemetry->status_flags & valid_flag) != 0U) &&
         ((int32_t)(now_ms - telemetry->imu_sample_at_ms) <=
          (int32_t)APP_YAW_SENSOR_STALE_MS);
}

static int16_t Sensor_DegreesToCentidegrees(float degrees)
{
  float scaled = degrees * 100.0f;

  if (scaled > 32767.0f)
  {
    return 32767;
  }
  if (scaled < -32768.0f)
  {
    return -32768;
  }

  scaled += (scaled >= 0.0f) ? 0.5f : -0.5f;
  return (int16_t)scaled;
}

#if APP_USE_BNO055
/* BNO heading is 0..360; yaw PID / telemetry use signed ±180. */
static float Sensor_Heading360ToYaw180(float heading_deg)
{
  float yaw = heading_deg;

  while (yaw > 180.0f)
  {
    yaw -= 360.0f;
  }
  while (yaw <= -180.0f)
  {
    yaw += 360.0f;
  }
  return yaw;
}
#endif

static int32_t Sensor_MetresToMillimetres(float metres)
{
  float scaled = metres * 1000.0f;
  scaled += (scaled >= 0.0f) ? 0.5f : -0.5f;
  return (int32_t)scaled;
}

void CommTest_UART_RxCpltCallback(void)
{
  BaseType_t higherPriorityTaskWoken = pdFALSE;
  uint8_t receivedByte = commUartRxByte;

  if (commUartRxQueueHandle != NULL)
  {
    (void)xQueueSendFromISR(commUartRxQueueHandle, &receivedByte,
                            &higherPriorityTaskWoken);
  }

  (void)HAL_UART_Receive_IT(&COMM_UART_HANDLE, &commUartRxByte, 1U);
  portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void CommTest_UART_ErrorCallback(void)
{
  ++g_comm_uart_error_count;
#if APP_COMM_UART_ERROR_RECOVERY
  /* After an overrun the HAL has ended interrupt reception: re-arm it. For
   * parity/noise/framing errors RX is still running and RxState is busy. */
  if (COMM_UART_HANDLE.RxState == HAL_UART_STATE_READY)
  {
    (void)HAL_UART_Receive_IT(&COMM_UART_HANDLE, &commUartRxByte, 1U);
  }
#endif
}

void CommTest_UART_TxCpltCallback(void)
{
  BaseType_t higherPriorityTaskWoken = pdFALSE;

  if (commUartTxDoneSemaphoreHandle != NULL)
  {
    (void)xSemaphoreGiveFromISR(commUartTxDoneSemaphoreHandle,
                                &higherPriorityTaskWoken);
  }

  portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

/* USER CODE END Application */

