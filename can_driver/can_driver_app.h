#ifndef CAN_DRIVER_APP_H
#define CAN_DRIVER_APP_H

#include <stdint.h>

#include "can_types.h"

#include "FreeRTOS.h"
#include "queue.h"

/**
 * 创建 TX/RX 队列并 can_driver_set_tx_queue / can_driver_set_rx_queue。
 * 由 FDCAN 线程在 board_can_ports_init 前调用；须在首次经队列收发的 CAN 前完成。
 * TX 由 FDCAN1_Send_Thread 消费；RX 由 FDCAN1_Recieve_Thread 消费。
 */
void can_driver_app_init(void);

/** 供发送线程等待队列就绪 */
QueueHandle_t can_driver_app_tx_queue(void);

/** 供 RX 线程出队；与 TX 队列独立 */
QueueHandle_t can_driver_app_rx_queue(void);

/** FDCAN2 简易 NMT 主站周期发送 */
void can_driver_app_co_master_tick(void);

#endif
