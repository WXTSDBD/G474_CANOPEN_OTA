/**
 * @file app_uart_trigger.h
 * @brief UART RX (IT) ring buffer + line-based OTA command trigger.
 *
 * Call app_uart_trigger_init() after MX_USARTx_UART_Init(), then app_uart_trigger_rx_it_start().
 * From the main loop or an RTOS task, call app_uart_trigger_poll(request_ota) to parse lines
 * and invoke the callback (e.g. app_request_bootloader_ota). ISR only pushes bytes to the ring.
 */
#ifndef APP_UART_TRIGGER_H
#define APP_UART_TRIGGER_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

void app_uart_trigger_init(UART_HandleTypeDef *huart);
void app_uart_trigger_rx_it_start(void);
void app_uart_trigger_poll(void (*request_ota)(void));

#ifdef __cplusplus
}
#endif

#endif /* APP_UART_TRIGGER_H */
