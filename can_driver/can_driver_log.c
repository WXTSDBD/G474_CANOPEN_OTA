/*
 * 统一调试串口输出：init + printf；CAN RX 轨迹在任务里调用 can_driver_log_rx。
 */
#include "can_driver_log.h"

#include "uart_out.h"

#include <stdarg.h>
#include <stdio.h>

#ifndef CAN_DRIVER_LOG_LINE_MAX
#define CAN_DRIVER_LOG_LINE_MAX  120U
#endif

static UART_HandleTypeDef *s_log_uart;

void can_driver_log_init(UART_HandleTypeDef *huart)
{
    s_log_uart = huart;
}

void can_driver_log_printf(const char *format, ...)
{
#if !CAN_DRIVER_LOG_ENABLE
    (void)format;
    return;
#else
    if ((s_log_uart == NULL) || (format == NULL)) {
        return;
    }

    char buffer[CAN_DRIVER_LOG_PRINTF_BUFFER];
    va_list args;
    va_start(args, format);
    int len = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    if (len <= 0) {
        return;
    }

    uint32_t n = ((size_t)len >= sizeof(buffer)) ? (uint32_t)(sizeof(buffer) - 1U) : (uint32_t)len;
    (void)s_log_uart;
    uart_out_log_write((const uint8_t *)buffer, (uint16_t)n, CAN_DRIVER_LOG_UART_TIMEOUT_MS);
#endif
}

#if CAN_DRIVER_LOG_RX

void can_driver_log_rx(can_port_t port, const can_frame_t *frame)
{
    if (frame == NULL) {
        return;
    }

    char line[CAN_DRIVER_LOG_LINE_MAX];
    char *p = line;
    char *const end = line + sizeof(line);
    int w = snprintf(p, (size_t)(end - p), "CAN RX P%u ID=%03lX DLC=%u fd=%u",
                     (unsigned)port, (unsigned long)frame->id, (unsigned)frame->dlc,
                     (unsigned)frame->fd_format);
    if (w < 0) {
        return;
    }
    p += w;
    if (p >= end) {
        p = end - 1U;
    }

    for (uint8_t i = 0; (i < frame->dlc) && (i < 21U) && (p < end - 4); i++) {
        w = snprintf(p, (size_t)(end - p), " %02X", frame->data[i]);
        if (w < 0) {
            break;
        }
        p += w;
    }

    if (p < end - 2) {
        *p++ = '\r';
        *p++ = '\n';
        *p = '\0';
    } else {
        line[sizeof(line) - 3U] = '\r';
        line[sizeof(line) - 2U] = '\n';
        line[sizeof(line) - 1U] = '\0';
    }

    can_driver_log_printf("%s", line);
}

#endif
