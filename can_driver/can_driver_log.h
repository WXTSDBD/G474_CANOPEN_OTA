#ifndef CAN_DRIVER_LOG_H
#define CAN_DRIVER_LOG_H

#include "can_types.h"
#include "stm32g4xx_hal.h"

#ifndef CAN_DRIVER_LOG_RX
#define CAN_DRIVER_LOG_RX  1
#endif

#ifndef CAN_DRIVER_LOG_PRINTF_BUFFER
#define CAN_DRIVER_LOG_PRINTF_BUFFER  128U
#endif

#ifndef CAN_DRIVER_LOG_UART_TIMEOUT_MS
#define CAN_DRIVER_LOG_UART_TIMEOUT_MS  100U
#endif

void can_driver_log_init(UART_HandleTypeDef *huart);

/** 任务上下文调用；阻塞 HAL_UART_Transmit，多任务并发需自管互斥 */
void can_driver_log_printf(const char *format, ...);

#if CAN_DRIVER_LOG_RX
void can_driver_log_rx(can_port_t port, const can_frame_t *frame);
#else
static inline void can_driver_log_rx(can_port_t port, const can_frame_t *frame)
{
    (void)port;
    (void)frame;
}
#endif

#endif
