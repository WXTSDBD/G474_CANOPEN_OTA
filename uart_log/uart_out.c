#include "uart_out.h"

#include "cmsis_os.h"

static UART_HandleTypeDef *s_uart;
static volatile uart_out_mode_t s_mode = UART_OUT_MODE_NORMAL;

/* Single global TX mutex for UART3 output. */
osMutexDef(uart_out_tx_mutex);
static osMutexId s_uart_out_tx_mutex;

static void tx_lock(void)
{
    if (osKernelRunning() == 0) {
        return;
    }
    if (s_uart_out_tx_mutex == NULL) {
        s_uart_out_tx_mutex = osMutexCreate(osMutex(uart_out_tx_mutex));
    }
    if (s_uart_out_tx_mutex != NULL) {
        (void)osMutexWait(s_uart_out_tx_mutex, 50U);
    }
}

static void tx_unlock(void)
{
    if (s_uart_out_tx_mutex != NULL) {
        (void)osMutexRelease(s_uart_out_tx_mutex);
    }
}

void uart_out_init(UART_HandleTypeDef *huart)
{
    s_uart = huart;
}

void uart_out_set_mode(uart_out_mode_t mode)
{
    s_mode = mode;
}

uart_out_mode_t uart_out_get_mode(void)
{
    return (uart_out_mode_t)s_mode;
}

static void write_blocking(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if (s_uart == NULL || data == NULL || len == 0U) {
        return;
    }
    tx_lock();
    (void)HAL_UART_Transmit(s_uart, (uint8_t *)data, len, timeout_ms);
    tx_unlock();
}

void uart_out_log_write(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if (uart_out_get_mode() == UART_OUT_MODE_OTA_ACTIVE) {
        return;
    }
    write_blocking(data, len, timeout_ms);
}

void uart_out_proto_write(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    write_blocking(data, len, timeout_ms);
}

