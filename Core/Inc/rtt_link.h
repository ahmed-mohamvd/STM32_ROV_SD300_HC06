#ifndef RTT_LINK_H
#define RTT_LINK_H

/*
 * Bench-only ST-Link (SWD) link using a SEGGER-RTT-compatible control block.
 * Enabled only by `make -f Makefile.linux RTT=1` (APP_RTT_LINK=1).
 *
 * Everything the firmware sends on USART1 is also copied into RTT up-channel 0,
 * and bytes written by the host into RTT down-channel 0 are fed into the same
 * queue the USART1 RX interrupt fills. The UART itself keeps working exactly as
 * before; control logic is untouched. Host side: OpenOCD `rtt server` on a TCP
 * port, used by Jetson/bench/rov_bridge.py --port rtt.
 *
 * Include this header AFTER all HAL headers in a .c file: it redirects
 * HAL_UART_Transmit / HAL_UART_Transmit_IT calls in that file.
 */
#include "app_mode.h"

#if APP_RTT_LINK
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "queue.h"

void RttLink_Init(QueueHandle_t rxQueue);
HAL_StatusTypeDef RttLink_UART_Transmit(UART_HandleTypeDef *huart,
                                        const uint8_t *data, uint16_t size,
                                        uint32_t timeout);
HAL_StatusTypeDef RttLink_UART_Transmit_IT(UART_HandleTypeDef *huart,
                                           const uint8_t *data, uint16_t size);

#ifndef RTT_LINK_IMPL
#define HAL_UART_Transmit(h, d, n, t)  RttLink_UART_Transmit((h), (d), (n), (t))
#define HAL_UART_Transmit_IT(h, d, n)  RttLink_UART_Transmit_IT((h), (d), (n))
#endif
#endif /* APP_RTT_LINK */

#endif /* RTT_LINK_H */
