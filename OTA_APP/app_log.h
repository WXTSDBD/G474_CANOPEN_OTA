#ifndef APP_LOG_H
#define APP_LOG_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

void app_log_init(UART_HandleTypeDef *huart);
void app_log_printf(const char *format, ...);

#ifdef __cplusplus
}
#endif

#endif /* APP_LOG_H */
