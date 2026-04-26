#include "uart_log.h"

#include "uart_out.h"

#include <stdio.h>

static UART_HandleTypeDef *s_uart;

void uart_log_init(UART_HandleTypeDef *huart)
{
    s_uart = huart;
    uart_out_init(huart);
}

UART_HandleTypeDef *uart_log_get_uart(void)
{
    return s_uart;
}

static void uart_log_write_blocking(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len)
{
    if (huart == NULL || data == NULL || len == 0u) {
        return;
    }

    (void)huart;
    uart_out_log_write(data, len, (uint32_t)UART_LOG_DEFAULT_TIMEOUT_MS);
}

void uart_log_vprintf(const char *fmt, va_list ap)
{
    UART_HandleTypeDef *huart = uart_log_get_uart();
    if (huart == NULL || fmt == NULL) {
        return;
    }

    char buf[UART_LOG_BUFFER_SIZE];
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    if (n <= 0) {
        return;
    }

    uint16_t send_len = (n >= (int)sizeof(buf)) ? (uint16_t)(sizeof(buf) - 1u) : (uint16_t)n;
    uart_log_write_blocking(huart, (const uint8_t *)buf, send_len);
}

void uart_log_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    uart_log_vprintf(fmt, ap);
    va_end(ap);
}

