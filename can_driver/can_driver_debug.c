/*
 * CAN RX 调试快照：随 CAN_DRIVER_RX_DEBUG 编译；关宏时本文件可不参与链接以瘦身。
 */
#include "can_driver_debug.h"
#include <string.h>

#if CAN_DRIVER_RX_DEBUG

volatile can_frame_t can_driver_debug_last_rx[CAN_PORT_COUNT];
volatile uint32_t    can_driver_debug_rx_count[CAN_PORT_COUNT];

void can_driver_debug_rx_hook(uint8_t instance, const can_frame_t *frame)
{
    if (frame == NULL || instance >= CAN_PORT_COUNT) {
        return;
    }
    memcpy((void *)&can_driver_debug_last_rx[instance], frame, sizeof(can_frame_t));
    can_driver_debug_rx_count[instance]++;
}

void can_driver_copy_last_rx(can_port_t port, can_frame_t *out)
{
    if (out == NULL || (unsigned)port >= CAN_PORT_COUNT) {
        return;
    }
    memcpy(out, (const void *)&can_driver_debug_last_rx[port], sizeof(*out));
}

#else
/* CAN_DRIVER_RX_DEBUG=0：本文件不生成符号；可从 Keil 工程移除本文件以减小镜像。 */
#endif
