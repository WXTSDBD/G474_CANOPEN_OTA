#include "app_log.h"
#include "app_config.h"

#include <stdarg.h>
#include <stdio.h>

static UART_HandleTypeDef *s_app_log_uart;  // 日志 UART，app_log_init 设置；NULL 表示未绑定

/**
 * 绑定日志输出所用的 UART。换板或换调试口时只需在调用处传入对应 huart。
 */
void app_log_init(UART_HandleTypeDef *huart)
{
    s_app_log_uart = huart;  // 保存句柄供阻塞发送使用
}

/**
 * 格式化日志并通过 HAL_UART_Transmit 阻塞发出（与原先 dma_print 行为一致）。
 * 注意：多任务同时调用时需自洽（例如互斥），本模块不做锁。
 */
void app_log_printf(const char *format, ...)
{
    if (s_app_log_uart == NULL || format == NULL) {
        return;
    }

    char buffer[APP_LOG_BUFFER_SIZE];  // 格式化临时缓冲，尺寸见 app_config
    va_list args;                       // 可变参数遍历状态
    va_start(args, format);
    int len = vsnprintf(buffer, sizeof(buffer), format, args);  // 实际写入长度，截断时可能大于 buffer-1
    va_end(args);

    if (len <= 0) {
        return;
    }
    /* vsnprintf 在截断时返回“本应写入的长度”，发送字节数不能超过 buffer 内有效内容 */
    uint32_t n = ((size_t)len >= sizeof(buffer)) ? (uint32_t)(sizeof(buffer) - 1U) : (uint32_t)len;  // 实际发往 UART 的字节数
    (void)HAL_UART_Transmit(s_app_log_uart, (uint8_t *)buffer, n, APP_LOG_UART_TRANSMIT_TIMEOUT_MS);
}
