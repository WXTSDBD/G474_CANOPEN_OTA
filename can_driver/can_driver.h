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

#include "can_driver_debug.h"

#endif
