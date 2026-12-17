/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : ROV hardware startup and RTOS hand-off
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "cmsis_os.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "app_mode.h"
#include "mpu6050.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
MPU6050_t mpu6050;
/* USER CODE END PV */

void SystemClock_Config(void);
void MX_FREERTOS_Init(void);

/* USER CODE BEGIN PFP */
void CommTest_UART_RxCpltCallback(void);
void CommTest_UART_TxCpltCallback(void);
void RawStream_UartTxCpltFromISR(void);
void CommTest_UART_ErrorCallback(void);
static void ROV_StopMotors(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
void ROV_ForceNeutralOutputs(void)
{
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 1500U);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1500U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1500U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 1500U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 1500U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 1500U);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 1500U);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 1500U);
}

static void ROV_StopMotors(void)
{
  GPIO_InitTypeDef gpio = {0};

  ROV_ForceNeutralOutputs();

  (void)HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
  (void)HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
  (void)HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
  (void)HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_2);
  (void)HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_3);
  (void)HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_4);
  (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_3);
  (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_4);

  HAL_GPIO_WritePin(GPIOA,
                    GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB,
                    GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_8 | GPIO_PIN_9,
                    GPIO_PIN_RESET);

  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_PULLDOWN;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7;
  HAL_GPIO_Init(GPIOA, &gpio);
  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_8 | GPIO_PIN_9;
  HAL_GPIO_Init(GPIOB, &gpio);
}

void ROV_EnterSystemBootloader(void)
{
  const uint32_t bootloaderBase = 0x1FFF0000UL;
  uint32_t bootMsp;
  uint32_t bootResetHandler;
  uint32_t index;

  ROV_StopMotors();
  (void)HAL_UART_DeInit(&huart1);

  IWDG->KR = 0xCCCC;
  IWDG->KR = 0x5555;
  IWDG->PR = 0x03;
  IWDG->RLR = 0xAA0;
  IWDG->KR = 0xAAAA;

  SysTick->CTRL = 0U;
  SysTick->LOAD = 0U;
  SysTick->VAL = 0U;
  RCC->APB2RSTR |= RCC_APB2RSTR_USART1RST;
  RCC->APB2RSTR &= ~RCC_APB2RSTR_USART1RST;

  RCC->CR |= RCC_CR_HSION;
  while ((RCC->CR & RCC_CR_HSIRDY) == 0U)
  {
  }
  RCC->CFGR &= ~RCC_CFGR_SW;
  while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != 0U)
  {
  }
  RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSEON);
  RCC->CFGR = 0U;

  __disable_irq();
  for (index = 0U; index < 8U; ++index)
  {
    NVIC->ICER[index] = 0xFFFFFFFFUL;
    NVIC->ICPR[index] = 0xFFFFFFFFUL;
  }

  for (volatile uint32_t delay = 0U; delay < 16000U; ++delay)
  {
  }

  bootMsp = *(volatile uint32_t *)bootloaderBase;
  bootResetHandler = *(volatile uint32_t *)(bootloaderBase + 4U);
  SCB->VTOR = bootloaderBase;
  __DSB();
  __ISB();
  __set_MSP(bootMsp);
  ((void (*)(void))bootResetHandler)();

  while (1)
  {
  }
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_I2C3_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();

#if (!APP_MOTOR_OUTPUTS_ENABLED) && (!APP_MOTOR_NEUTRAL_TEST)
  ROV_StopMotors();
#endif

  osKernelInitialize();
  MX_FREERTOS_Init();
  osKernelStart();

  Error_Handler();
  return 0;
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                               RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* The comm link UART: USART1 normally, USART6 in the JETSON_USART6=1 build. */
#if APP_COMM_USE_HC06
#define COMM_UART_INSTANCE USART1
#else
#define COMM_UART_INSTANCE USART6
#endif

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  MPU6050_DMA_CompleteCallback(&mpu6050, hi2c);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == COMM_UART_INSTANCE)
  {
    CommTest_UART_RxCpltCallback();
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == COMM_UART_INSTANCE)
  {
    CommTest_UART_TxCpltCallback();
  }
#if APP_JETSON_LOG_USART6
  else if (huart->Instance == USART6)
  {
    RawStream_UartTxCpltFromISR();
  }
#endif
}

/* Noise / parity / overrun on the comm UART: the HAL stops interrupt RX after
 * an overrun and nothing restarted it, so one glitch could leave the STM32
 * deaf until reboot. Re-arm reception here. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == COMM_UART_INSTANCE)
  {
    CommTest_UART_ErrorCallback();
  }
}
/* USER CODE END 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM5)
  {
    HAL_IncTick();
  }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif
