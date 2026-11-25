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
#include "kalman_1d.h"
#include "i2c.h"
#include "mpu6050.h"
#include "movement.h"
#include "usart.h"
#include "queue.h"
#include "semphr.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
  MOTION_MODE_HEADING_HOLD = 8   /* yaw PID only — home tuning, no surge */
} MotionMode_t;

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
/* Mirrored live gains for ASCII "PID" queries from uartTask. */
static volatile float liveDepthPidKp = APP_DEPTH_HOLD_KP;
static volatile float liveDepthPidKi = APP_DEPTH_HOLD_KI;
static volatile float liveDepthPidKd = APP_DEPTH_HOLD_KD;
/* Open-loop vertical force: 0=off, +1=rise (up), -1=dive (down). */
static volatile int8_t verticalForceMode = 0;
#if APP_MOTION_MODES_ENABLED
static volatile uint8_t motionMode = (uint8_t)MOTION_MODE_OFF;
static volatile uint8_t yawTurnStartRequest = 0U;
/* Latch current mag yaw once when forward/back/strafe starts. */
static volatile uint8_t headingHoldStartRequest = 0U;
/* Requested yaw turn, degrees; > 0 = right (clockwise), < 0 = left. */
static volatile float yawTurnDeltaDeg = 180.0f;
/* Heading polarity: +1 if measured yaw grows when turning right. */
static volatile int8_t liveYawDirection = (int8_t)APP_YAW_HOLD_DIRECTION;
/* Keep any motion mode alive across Bluetooth drop (pool). */
static volatile uint8_t motionMissionLatched = 0U;
/* 1 = waiting for depth settle before yaw latch + surge. */
static volatile uint8_t cruiseAwaitDepthSettle = 0U;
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
static uint8_t commUartRxByte;
static SemaphoreHandle_t commUartTxMutexHandle;
static SemaphoreHandle_t commUartTxDoneSemaphoreHandle;
static osThreadId_t telemetryTaskHandle;
static osThreadId_t sensorTaskHandle;
static osThreadId_t controlSafetyTaskHandle;
extern MPU6050_t mpu6050;
static HW290_Magnetometer_t hw290Magnetometer;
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
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void StartTelemetryTask(void *argument);
static void StartSensorTask(void *argument);
static void StartControlSafetyTask(void *argument);
static void CommTest_UART_SendText(const uint8_t *data, uint16_t length);
static bool ParseFloatToken(const char *text, float *out_value,
                            const char **end_out);
static bool ParseTurnCommand(const char *command, const char *name,
                             float *deg_out);
static bool ParseDepthPidCommand(const char *command,
                                 bool *has_values,
                                 PidTuneRequest_t *values);
static bool ParseYawPidCommand(const char *command,
                               bool *has_values,
                               PidTuneRequest_t *values);
static void SendDepthPidGainsMessage(float kp, float ki, float kd);
static void SendYawPidGainsMessage(float kp, float ki, float kd);
static int16_t Sensor_DegreesToCentidegrees(float degrees);
static int32_t Sensor_MetresToMillimetres(float metres);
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
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* The selected UART interrupt puts received bytes here for uartTask. */
  commUartRxQueueHandle = xQueueCreate(128U, sizeof(uint8_t));
  motorTestQueueHandle = xQueueCreate(1U, sizeof(MotorTestRequest_t));
  pidTuneQueueHandle = xQueueCreate(1U, sizeof(PidTuneRequest_t));
  yawPidTuneQueueHandle = xQueueCreate(1U, sizeof(PidTuneRequest_t));
  if ((commUartRxQueueHandle == NULL) || (motorTestQueueHandle == NULL) ||
      (pidTuneQueueHandle == NULL) || (yawPidTuneQueueHandle == NULL))
  {
    Error_Handler();
  }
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
  static const uint8_t yaw180Message[] = "YAW180 ON\r\n";
  static const uint8_t leftMessage[] = "LEFT ON\r\n";
  static const uint8_t rightMessage[] = "RIGHT ON\r\n";
  static const uint8_t strafeLeftMessage[] = "SLEFT ON\r\n";
  static const uint8_t strafeRightMessage[] = "SRIGHT ON\r\n";
  static uint8_t yawDirMessage[] = "YAWDIR+\r\n";
  static const uint8_t mstopMessage[] = "MSTOP\r\n";
  static const uint8_t yawPidBusyMessage[] = "YAWPID BUSY\r\n";
  static const uint8_t yawPidBadMessage[] = "YAWPID BAD\r\n";
  char command[48];
  size_t commandIndex = 0U;
  uint8_t receivedByte;
  CommParser_t binaryParser;
  ControlCommand_t receivedCommand;
  CommParseResult_t parseResult;
  PidTuneRequest_t pidTuneRequest;
  bool pidHasValues;
  bool yawPidHasValues;
  float turnDeg = APP_MOTION_TURN_DEFAULT_DEG;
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
          CommTest_UART_SendText(commandRangeError,
                                 sizeof(commandRangeError) - 1U);
        }
        else if (!CommInterface_SetCommand(&receivedCommand,
                                           pdMS_TO_TICKS(10U)))
        {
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

      continue;
    }

    if (receivedByte == '\r')
    {
      continue;
    }

    if (receivedByte == '\n')
    {
      command[commandIndex] = '\0';

      if (strcmp(command, "PING") == 0)
      {
        CommTest_UART_SendText(pongMessage, sizeof(pongMessage) - 1U);
      }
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
        osDelay(100U);
        ROV_EnterSystemBootloader();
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
          CommTest_UART_SendText(errorMessage, sizeof(errorMessage) - 1U);
        }
      }
      else if (ParseDepthPidCommand(command, &pidHasValues, &pidTuneRequest))
      {
        if (!pidHasValues)
        {
          SendDepthPidGainsMessage(liveDepthPidKp, liveDepthPidKi,
                                   liveDepthPidKd);
        }
        else if ((pidTuneRequest.kp < 0.0f) ||
                 (pidTuneRequest.ki < 0.0f) ||
                 (pidTuneRequest.kd < 0.0f) ||
                 (pidTuneRequest.kp > DEPTH_PID_GAIN_MAX) ||
                 (pidTuneRequest.ki > DEPTH_PID_GAIN_MAX) ||
                 (pidTuneRequest.kd > DEPTH_PID_GAIN_MAX))
        {
          CommTest_UART_SendText(pidBadMessage, sizeof(pidBadMessage) - 1U);
        }
        else if ((pidTuneQueueHandle == NULL) ||
                 (xQueueOverwrite(pidTuneQueueHandle,
                                  &pidTuneRequest) != pdPASS))
        {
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
      else if (strcmp(command, "RISE") == 0)
      {
        /* Open-loop: all four verticals push ROV up (opposite of dive). */
#if APP_MOTION_MODES_ENABLED
        motionMode = (uint8_t)MOTION_MODE_OFF;
        motionMissionLatched = 0U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 0U;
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
        motionMode = (uint8_t)MOTION_MODE_CRUISE_BACK;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 1U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 1U;
        CommTest_UART_SendText(cruiseBackMessage,
                               sizeof(cruiseBackMessage) - 1U);
      }
      else if ((strcmp(command, "YAWHOLD") == 0) ||
               (strcmp(command, "HEADING") == 0))
      {
        /* No surge: lock current mag yaw so home twist-tests show PID. */
        verticalForceMode = 0;
        motionMode = (uint8_t)MOTION_MODE_HEADING_HOLD;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 1U;
        CommTest_UART_SendText(yawHoldMessage, sizeof(yawHoldMessage) - 1U);
      }
      else if (strcmp(command, "YAW180") == 0)
      {
        verticalForceMode = 0;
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
        motionMode = (uint8_t)MOTION_MODE_STRAFE_RIGHT;
        motionMissionLatched = 1U;
        cruiseAwaitDepthSettle = 0U;
        yawTurnStartRequest = 0U;
        headingHoldStartRequest = 1U;
        CommTest_UART_SendText(strafeRightMessage,
                               sizeof(strafeRightMessage) - 1U);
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
          CommTest_UART_SendText(yawPidBadMessage,
                                 sizeof(yawPidBadMessage) - 1U);
        }
        else if ((yawPidTuneQueueHandle == NULL) ||
                 (xQueueOverwrite(yawPidTuneQueueHandle,
                                  &pidTuneRequest) != pdPASS))
        {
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
      else if (commandIndex > 0U)
      {
        CommTest_UART_SendText(errorMessage, sizeof(errorMessage) - 1U);
      }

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
    CommTest_UART_SendText((const uint8_t *)message, (uint16_t)written);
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
  uint32_t nowMs;
  uint32_t lastDepthSampleMs = 0U;
  uint32_t lastYawUpdateMs = 0U;
  uint32_t yawTurnStartMs = 0U;
  uint32_t cruiseDepthSettleStartMs = 0U;
  float depthUpdatePeriodS;
  float yawUpdatePeriodS;
  int16_t depthHeavePermille = 0;
  int16_t motionYawPermille = 0;
  PidTuneRequest_t pidTuneRequest;
  bool yawTurnComplete = false;
#if APP_SINGLE_MOTOR_TEST_ENABLED
  MotorTestRequest_t motorTestRequest;
  uint32_t motorTestEndMs = 0U;
#endif
  TickType_t lastWakeTime;
  bool linkOk;
  bool failsafeActive;
  bool commandSafe;
  bool controlFault;
  bool depthHoldActive;
  bool depthMissionLatched = false;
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
      (!YawController_Init(&yawController, &yawControllerConfig)))
  {
    Error_Handler();
  }

  liveDepthPidKp = depthControllerConfig.kp;
  liveDepthPidKi = depthControllerConfig.ki;
  liveDepthPidKd = depthControllerConfig.kd;
  liveYawPidKp = yawControllerConfig.kp;
  liveYawPidKi = yawControllerConfig.ki;
  liveYawPidKd = yawControllerConfig.kd;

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
#endif
      }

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
#endif
      }

      if (commandSafe &&
          (verticalForceMode == 0) &&
          ((activeCommand.control_flags & COMM_COMMAND_ARM_REQUEST) != 0U) &&
          ((activeCommand.control_flags &
            COMM_COMMAND_DEPTH_HOLD_ENABLE) != 0U))
      {
#if APP_DEPTH_HOLD_ENABLED
        if (CommInterface_GetTelemetry(&telemetry, pdMS_TO_TICKS(10U)) &&
            ((telemetry.status_flags & COMM_STATUS_DEPTH_VALID) != 0U) &&
            (telemetry.depth_sample_at_ms != 0U) &&
            ((nowMs - telemetry.depth_sample_at_ms) <=
             APP_DEPTH_HOLD_SENSOR_STALE_MS))
        {
          if (telemetry.depth_sample_at_ms != lastDepthSampleMs)
          {
            if (lastDepthSampleMs == 0U)
            {
              depthUpdatePeriodS = 0.02f;
            }
            else
            {
              depthUpdatePeriodS =
                  (float)(telemetry.depth_sample_at_ms - lastDepthSampleMs) /
                  1000.0f;
            }

            if (!DepthController_Update(
                    &depthController,
                    (float)activeCommand.depth_setpoint_mm / 1000.0f,
                    (float)telemetry.depth_mm / 1000.0f,
                    depthUpdatePeriodS,
                    &depthHeavePermille))
            {
              controlFault = true;
            }
            else
            {
              lastDepthSampleMs = telemetry.depth_sample_at_ms;
            }
          }

          if (!controlFault)
          {
            activeCommand.heave_permille = depthHeavePermille;
            depthHoldActive = true;
          }
        }
        else
        {
          /* Stale depth: keep last heave, do NOT kill the whole mission. */
          activeCommand.heave_permille = depthHeavePermille;
          depthHoldActive = (depthHeavePermille != 0) || depthMissionLatched;
        }
#else
        /* Depth hold compiled out — ignore quietly. */
#endif
      }
      else
      {
        DepthController_Disable(&depthController);
        lastDepthSampleMs = 0U;
        depthHeavePermille = 0;
        /* Until depth-hold is armed from the laptop, keep heave neutral too. */
        activeCommand.heave_permille = 0;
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

      if ((verticalForceMode == 0) &&
          (motionMode != (uint8_t)MOTION_MODE_OFF) &&
          ((activeCommand.control_flags & COMM_COMMAND_ARM_REQUEST) != 0U))
      {
        activeCommand.sway_permille = 0;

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
        else if ((motionMode == (uint8_t)MOTION_MODE_CRUISE) ||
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

              if (depthErrM <= APP_CRUISE_DEPTH_SETTLE_BAND_M)
              {
                if (cruiseDepthSettleStartMs == 0U)
                {
                  cruiseDepthSettleStartMs = nowMs;
                }
                if ((nowMs - cruiseDepthSettleStartMs) >=
                    APP_CRUISE_DEPTH_SETTLE_MS)
                {
                  cruiseReady = true;
                  cruiseAwaitDepthSettle = 0U;
                  cruiseDepthSettleStartMs = 0U;
                  /* Relatch heading now that we are at target depth. */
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
            activeCommand.surge_permille =
                cruiseReady ? (int16_t)APP_MOTION_SURGE_PERMILLE : 0;
          }
          else if (motionMode == (uint8_t)MOTION_MODE_CRUISE_BACK)
          {
            activeCommand.surge_permille =
                cruiseReady ? (int16_t)(-APP_MOTION_SURGE_PERMILLE) : 0;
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
              ((telemetry.status_flags & COMM_STATUS_YAW_VALID) != 0U))
          {
            float yawDeg = (float)telemetry.yaw_cdeg / 100.0f;
            bool holdComplete = false;

            if (headingHoldStartRequest != 0U)
            {
              (void)YawController_SetDirection(&yawController,
                                               liveYawDirection);
              if (YawController_StartHold(&yawController, yawDeg))
              {
                headingHoldStartRequest = 0U;
                lastYawUpdateMs = nowMs;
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
                   (motionMode == (uint8_t)MOTION_MODE_CRUISE_BACK)) &&
                  (motionYawPermille > (int16_t)APP_CRUISE_YAW_CMD_LIMIT_PERMILLE))
              {
                motionYawPermille =
                    (int16_t)APP_CRUISE_YAW_CMD_LIMIT_PERMILLE;
              }
              else if (((motionMode == (uint8_t)MOTION_MODE_CRUISE) ||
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
              ((telemetry.status_flags & COMM_STATUS_YAW_VALID) != 0U))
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
            }
            else
            {
              lastYawUpdateMs = nowMs;
              activeCommand.yaw_permille = motionYawPermille;
              if (yawTurnComplete)
              {
                motionMode = (uint8_t)MOTION_MODE_OFF;
                activeCommand.yaw_permille = 0;
                CommTest_UART_SendText((const uint8_t *)"YAW DONE\r\n", 10U);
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
      }
      else if (motionMode == (uint8_t)MOTION_MODE_OFF)
      {
        YawController_Cancel(&yawController);
        motionYawPermille = 0;
        lastYawUpdateMs = 0U;
        PublishYawDebug(0.0f, 0.0f, 0.0f, 0, 0U);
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

/* I2C1 (MPU6050 + HW-290) can hang after a reset or a glitch (slave holding
 * SDA low, DMA transfer never completing). Release the pins, clock the bus
 * free with up to nine SCL pulses, then re-initialise the peripheral. */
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

static void StartSensorTask(void *argument)
{
  uint32_t lastI2c1RecoverMs = 0U;
  uint8_t magFailCount = 0U;
  TelemetrySnapshot_t telemetry;
  DepthSensorSnapshot_t depthSnapshot;
  uint32_t nowMs;
  uint32_t lastImuStartMs = 0U;
  uint32_t lastImuDataMs = 0U;
  uint32_t lastMagReadMs = 0U;
  uint32_t lastMagDataMs = 0U;
  uint32_t lastImuRetryMs;
  uint32_t lastMagRetryMs;
  uint8_t imuAddress = MPU6050_ADDR;
  bool imuDetected = false;
  bool magDetected = false;
  bool imuInitialized = false;
  bool magInitialized = false;
  bool imuValid = false;
  bool magValid = false;
  float filteredYawDeg = 0.0f;
  HAL_StatusTypeDef magReadStatus;
  TickType_t lastWakeTime;
#if APP_KALMAN_ENABLED
  uint32_t lastYawFilterMs = 0U;
  float yawDtS;
  Kalman1D_t yawKalman;
#endif

  (void)argument;

  /* Let power and the shared telemetry snapshot settle before sensor reset. */
  osDelay(100U);
  nowMs = HAL_GetTick();
  lastImuRetryMs = nowMs - SENSOR_RETRY_PERIOD_MS;
  lastMagRetryMs = nowMs - SENSOR_RETRY_PERIOD_MS;
#if APP_KALMAN_ENABLED
  Kalman1D_Init(&yawKalman, APP_KALMAN_YAW_Q, APP_KALMAN_YAW_R);
#endif
  DepthSensorService_Init(&hi2c3);
  DepthSensorService_ResetRetry(nowMs);
  lastWakeTime = xTaskGetTickCount();

  for (;;)
  {
    nowMs = HAL_GetTick();

    /* Depth first: depth hold must never wait for the IMU / magnetometer. */
    DepthSensorService_Update(nowMs);

    /* IMU or magnetometer dead for too long -> free and restart I2C1. */
    if ((imuInitialized || magInitialized) &&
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
#if APP_KALMAN_ENABLED
      Kalman1D_Reset(&yawKalman);
#endif
      lastImuRetryMs = nowMs;
      lastMagRetryMs = nowMs;
      nowMs = HAL_GetTick();
    }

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

      if (magDetected)
      {
        telemetry.status_flags |= COMM_STATUS_MAGNETOMETER_DETECTED;
      }

      if (imuValid)
      {
        telemetry.roll_cdeg = Sensor_DegreesToCentidegrees(mpu6050.roll);
        telemetry.pitch_cdeg = Sensor_DegreesToCentidegrees(mpu6050.pitch);
        telemetry.status_flags |= COMM_STATUS_ATTITUDE_VALID;
      }
      else
      {
        telemetry.roll_cdeg = 0;
        telemetry.pitch_cdeg = 0;
      }

      if (imuValid && magValid)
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

      if ((!imuInitialized) || (!magInitialized) ||
          (!depthSnapshot.initialized) ||
          (imuInitialized &&
           ((nowMs - lastImuDataMs) > SENSOR_FAULT_TIMEOUT_MS)) ||
          (magInitialized &&
           ((nowMs - lastMagDataMs) > SENSOR_FAULT_TIMEOUT_MS)) ||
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

