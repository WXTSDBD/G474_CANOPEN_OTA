/*
 * ???????????? STM32 HAL FDCAN??????? fdcan.h????
 * ?????????????????????????????? can_driver_t ?? can_frame_t??
 */
#ifndef CAN_DRIVER_H
#define CAN_DRIVER_H

#include "can_types.h"
#include "fdcan.h"

#ifndef CAN_DRIVER_RX_DEBUG
#define CAN_DRIVER_RX_DEBUG  1
#endif

typedef struct can_driver can_driver_t;

typedef void (*can_driver_rx_callback_t)(can_driver_t *drv, const can_frame_t *frame);

/** TX ????????RTOS ?? can_driver_send ?????? can_driver_app ??????? can_driver_send_to_hw?? */
typedef struct {
    can_port_t port;
    can_frame_t frame;
} can_driver_tx_mail_t;

/** RX ???????????? can_driver_irq_handler ?? can_driver_app RX ?????? */
typedef struct {
    can_port_t port;
    can_frame_t frame;
} can_driver_rx_mail_t;

int can_driver_init(can_driver_t **out_drv, FDCAN_HandleTypeDef *hfdcan, uint8_t instance);

int can_driver_send(can_driver_t *drv, const can_frame_t *frame);

/** ???? HAL TX FIFO???? can_driver_app TX ????????????????? */
int can_driver_send_to_hw(can_driver_t *drv, const can_frame_t *frame);

/** ?? FreeRTOS ??????NULL ????????? can_driver_send_to_hw */
void can_driver_set_tx_queue(void *queue_handle);

void can_driver_set_rx_queue(void *queue_handle);

void can_driver_register_rx_callback(can_driver_t *drv, can_driver_rx_callback_t cb);

void can_driver_irq_handler(can_driver_t *drv);

can_driver_t *can_driver_from_handle(FDCAN_HandleTypeDef *hfdcan);

can_driver_t *can_driver_from_port(can_port_t port);

can_port_t can_driver_get_port(const can_driver_t *drv);

/**
 * 任务上下文调用（如 FDCAN1_Send_Thread）：汇总打印 ISR RX 队列满、TX 队列投递失败计数变化。
 * ISR 内仅累加计数，不打印。
 */
void can_driver_diag_service(void);

/**
 * 周期性单行快照（任务上下文）：RX 队列深度、ISR 丢包、TX 队列失败、CO_CANsend、SDO busy。
 * 便于 OTA 卡住后对照串口时间线，无需依赖「计数变化才打印」。
 */
void can_driver_diag_log_periodic_summary(void);

/** 当前挂起的 RX 邮箱帧数量（RTOS 队列）；用于判断是否积压 */
unsigned can_driver_rx_mail_waiting(void);

/**
 * ISR 投递侧是否已向 can_driver_set_rx_queue 挂上非 NULL RX 队列。
 * 若为 0 而仍有心跳/TX：典型为 xQueueCreate 失败或尚未 init，收到的 CAN 帧不会进 CANopen。
 */
uint8_t can_driver_rx_queue_registered(void);

/** 打印一路 FDCAN 的 TEC/REC/BusOff 等（任务上下文） */
void can_driver_log_fdcan_health(can_driver_t *drv);

#include "can_driver_debug.h"

#endif
