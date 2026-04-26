/*
 * CAN 驱动调试用：与 can_driver 解耦，量产可关 CAN_DRIVER_RX_DEBUG 或移出本文件编译。
 */
#ifndef CAN_DRIVER_DEBUG_H
#define CAN_DRIVER_DEBUG_H

#include "can_types.h"

#ifndef CAN_DRIVER_RX_DEBUG
#define CAN_DRIVER_RX_DEBUG  1
#endif

#if CAN_DRIVER_RX_DEBUG

extern volatile can_frame_t can_driver_debug_last_rx[CAN_PORT_COUNT];
extern volatile uint32_t can_driver_debug_rx_count[CAN_PORT_COUNT];

void can_driver_copy_last_rx(can_port_t port, can_frame_t *out);

/** ISR 内由 can_driver_irq_handler 调用，勿在业务中直接调用 */
void can_driver_debug_rx_hook(uint8_t instance, const can_frame_t *frame);

#endif

#endif
