/**
 * @file app_service.h
 * @brief Application orchestration: vector table, meta/sysinit hooks, bring-up, main-loop poll.
 *
 * Typical call order (after Cube HAL_Init / clock / MX_*):
 *   app_service_early_init()        — after HAL_Init (VTOR + IRQ)
 *   app_service_sysinit_hook()      — after SystemClock_Config (meta defaults on flash)
 *   ... MX_GPIO_Init, MX_USART3_UART_Init, ...
 *   app_service_init(&huart3)       — log, UART OTA trigger, LED, banners, timebase, meta, RX IT
 *   while (1) { app_service_poll(); }
 */
#ifndef APP_SERVICE_H
#define APP_SERVICE_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

void app_service_early_init(void);
void app_service_sysinit_hook(void);
void app_service_init(UART_HandleTypeDef *huart);
void app_service_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_SERVICE_H */
