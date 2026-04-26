/*
 * 应用层 RX 入口：实现在 COMMUNICATION_FDCAN.c；由 FDCAN1_Recieve_Thread 在出队后调用（任务上下文）。
 */
#ifndef CAN_APP_RX_H
#define CAN_APP_RX_H

#include "can_driver.h"
#include "can_types.h"

void can_app_on_rx(can_driver_t *drv, const can_frame_t *frame);

#endif
