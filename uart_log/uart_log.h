#ifndef UART_LOG_H
#define UART_LOG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdarg.h>
#include <stdint.h>

#include "stm32g4xx_hal.h"

/* 兼容原 app_log 的配置项：若 app_config 定义了 APP_LOG_* 则复用 */
#ifdef APP_LOG_BUFFER_SIZE
#ifndef UART_LOG_BUFFER_SIZE
#define UART_LOG_BUFFER_SIZE APP_LOG_BUFFER_SIZE
#endif
#endif

#ifdef APP_LOG_UART_TRANSMIT_TIMEOUT_MS
#ifndef UART_LOG_DEFAULT_TIMEOUT_MS
#define UART_LOG_DEFAULT_TIMEOUT_MS APP_LOG_UART_TRANSMIT_TIMEOUT_MS
#endif
#endif

#ifndef UART_LOG_BUFFER_SIZE
#define UART_LOG_BUFFER_SIZE 128u
#endif

#ifndef UART_LOG_DEFAULT_TIMEOUT_MS
#define UART_LOG_DEFAULT_TIMEOUT_MS 1000u
#endif

void uart_log_init(UART_HandleTypeDef *huart);
UART_HandleTypeDef *uart_log_get_uart(void);

void uart_log_printf(const char *fmt, ...);
void uart_log_vprintf(const char *fmt, va_list ap);

#define LOGI(...) uart_log_printf(__VA_ARGS__)

/* 兼容旧接口（便于逐步迁移/避免漏改编译失败） */
#define app_log_init(huart) uart_log_init((huart))
#define app_log_printf(...) LOGI(__VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* UART_LOG_H */

