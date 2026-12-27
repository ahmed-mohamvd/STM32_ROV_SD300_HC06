/* Bench-only ST-Link RTT link, see rtt_link.h. Compiled to nothing unless
 * APP_RTT_LINK=1. */
#define RTT_LINK_IMPL
#include "rtt_link.h"

#if APP_RTT_LINK
#include "timers.h"
#include <string.h>

#define RTT_UP_SIZE      8192U
#define RTT_DOWN_SIZE    512U
#define RTT_POLL_MS      5U
/* Mirror whichever UART carries the link (was USART1 only: silent on --u6). */
#if APP_COMM_USE_HC06
#define RTT_MIRROR_UART  USART1
#else
#define RTT_MIRROR_UART  USART6
#endif

/* Layout must match SEGGER_RTT_CB (OpenOCD searches RAM for acID). */
typedef struct
{
  const char *sName;
  char *pBuffer;
  unsigned SizeOfBuffer;
  volatile unsigned WrOff;
  volatile unsigned RdOff;
  unsigned Flags;
} RttBuffer_t;

typedef struct
{
  char acID[16];
  int MaxNumUpBuffers;
  int MaxNumDownBuffers;
  RttBuffer_t aUp[1];
  RttBuffer_t aDown[1];
} RttControlBlock_t;

/* Not static + used: keeps the linker from dropping it. */
volatile RttControlBlock_t _SEGGER_RTT;
static char rttUpBuffer[RTT_UP_SIZE];
static char rttDownBuffer[RTT_DOWN_SIZE];
volatile uint32_t rttUpDrops;

static QueueHandle_t rttRxQueue;
static StaticTimer_t rttTimerBuffer;

static void RttLink_WriteUp(const uint8_t *data, uint16_t size)
{
  volatile RttBuffer_t *up = &_SEGGER_RTT.aUp[0];
  uint32_t primask;
  unsigned wr;
  unsigned rd;
  unsigned freeBytes;
  unsigned first;

  if ((data == NULL) || (size == 0U))
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  wr = up->WrOff;
  rd = up->RdOff;
  freeBytes = (rd > wr) ? (rd - wr - 1U) : (RTT_UP_SIZE - wr + rd - 1U);
  if (size > freeBytes)
  {
    /* Host not reading fast enough: drop the whole message, never block. */
    rttUpDrops++;
  }
  else
  {
    first = RTT_UP_SIZE - wr;
    if (first > size)
    {
      first = size;
    }
    memcpy(&rttUpBuffer[wr], data, first);
    if (size > first)
    {
      memcpy(&rttUpBuffer[0], &data[first], size - first);
    }
    __DMB();
    up->WrOff = (wr + size) % RTT_UP_SIZE;
  }
  __set_PRIMASK(primask);
}

static void RttLink_Poll(TimerHandle_t timer)
{
  volatile RttBuffer_t *down = &_SEGGER_RTT.aDown[0];
  unsigned rd = down->RdOff;
  uint8_t byte;

  (void)timer;
  while (rd != down->WrOff)
  {
    byte = (uint8_t)rttDownBuffer[rd];
    if (xQueueSend(rttRxQueue, &byte, 0U) != pdPASS)
    {
      break;   /* parser queue full: leave the rest for the next poll */
    }
    rd = (rd + 1U) % RTT_DOWN_SIZE;
    __DMB();
    down->RdOff = rd;
  }
}

void RttLink_Init(QueueHandle_t rxQueue)
{
  static const char id[] = "SEGGER RTT";
  TimerHandle_t timer;

  rttRxQueue = rxQueue;
  _SEGGER_RTT.MaxNumUpBuffers = 1;
  _SEGGER_RTT.MaxNumDownBuffers = 1;
  _SEGGER_RTT.aUp[0].sName = "Terminal";
  _SEGGER_RTT.aUp[0].pBuffer = rttUpBuffer;
  _SEGGER_RTT.aUp[0].SizeOfBuffer = RTT_UP_SIZE;
  _SEGGER_RTT.aUp[0].WrOff = 0U;
  _SEGGER_RTT.aUp[0].RdOff = 0U;
  _SEGGER_RTT.aUp[0].Flags = 0U;          /* no-block, skip */
  _SEGGER_RTT.aDown[0].sName = "Terminal";
  _SEGGER_RTT.aDown[0].pBuffer = rttDownBuffer;
  _SEGGER_RTT.aDown[0].SizeOfBuffer = RTT_DOWN_SIZE;
  _SEGGER_RTT.aDown[0].WrOff = 0U;
  _SEGGER_RTT.aDown[0].RdOff = 0U;
  _SEGGER_RTT.aDown[0].Flags = 0U;
  __DMB();
  /* ID last, so the host never finds a half-initialised block. */
  for (unsigned i = 0U; i < sizeof(id); i++)
  {
    _SEGGER_RTT.acID[i] = id[i];
  }

  timer = xTimerCreateStatic("rtt", pdMS_TO_TICKS(RTT_POLL_MS), pdTRUE, NULL,
                             RttLink_Poll, &rttTimerBuffer);
  if (timer != NULL)
  {
    (void)xTimerStart(timer, 0U);
  }
}

HAL_StatusTypeDef RttLink_UART_Transmit(UART_HandleTypeDef *huart,
                                        const uint8_t *data, uint16_t size,
                                        uint32_t timeout)
{
  HAL_StatusTypeDef status = HAL_UART_Transmit(huart, data, size, timeout);

  if ((status == HAL_OK) && (huart->Instance == RTT_MIRROR_UART))
  {
    RttLink_WriteUp(data, size);
  }
  return status;
}

HAL_StatusTypeDef RttLink_UART_Transmit_IT(UART_HandleTypeDef *huart,
                                           const uint8_t *data, uint16_t size)
{
  HAL_StatusTypeDef status = HAL_UART_Transmit_IT(huart, data, size);

  if ((status == HAL_OK) && (huart->Instance == RTT_MIRROR_UART))
  {
    RttLink_WriteUp(data, size);
  }
  return status;
}

#endif /* APP_RTT_LINK */
