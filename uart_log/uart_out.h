#ifndef UART_OUT_H
#define UART_OUT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "stm32g4xx_hal.h"

typedef enum {
    UART_OUT_MODE_NORMAL = 0,
    UART_OUT_MODE_OTA_ACTIVE = 1,
} uart_out_mode_t;

void uart_out_init(UART_HandleTypeDef *huart);
void uart_out_set_mode(uart_out_mode_t mode);
uart_out_mode_t uart_out_get_mode(void);

/* LOG channel: best-effort text. Dropped automatically during OTA_ACTIVE. */
void uart_out_log_write(const uint8_t *data, uint16_t len, uint32_t timeout_ms);

/* PROTO channel: strict protocol bytes (ACK/NACK etc). Always allowed. */
void uart_out_proto_write(const uint8_t *data, uint16_t len, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* UART_OUT_H */

