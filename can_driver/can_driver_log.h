#ifndef CAN_DRIVER_LOG_H
#define CAN_DRIVER_LOG_H

#include "can_types.h"
#include "stm32g4xx_hal.h"

#ifndef CAN_DRIVER_LOG_ENABLE
/** 默认关：减少串口噪声；调试 FDCAN 主从 / CANopen 时改为 1 或编译加 -DCAN_DRIVER_LOG_ENABLE=1 */
#define CAN_DRIVER_LOG_ENABLE  0
#endif

#ifndef CAN_DRIVER_LOG_RX
/** 默认关：逐帧 UART 易拖慢 RX 与 CO_process；排查总线时再改为 1 */
#define CAN_DRIVER_LOG_RX  0
#endif

#ifndef CAN_DRIVER_LOG_PRINTF_BUFFER
/** snap/abort 行长；过小易截断（曾见 SDO_* 与 [fdcan] 粘在一行） */
#define CAN_DRIVER_LOG_PRINTF_BUFFER  256U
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
