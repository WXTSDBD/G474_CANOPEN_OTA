/*
 * ???/??????? ID ?????????order_bus?????????? can_port_t + can_service??
 * CAN ?????????? board_can_ports_init() ?????? board_can.c????
 * RX ???????can_hal_callback.c?????????can_app_on_rx??
 */
#include "COMMUNICATION_FDCAN.h"
#include "can_app_rx.h"
#include "can_service.h"
#include "canopen_stage1.h"
#include "canopen_rx_bridge.h"
#include <string.h>

the_new_order order_bus[CAN_PORT_COUNT];

static void ProcessReceivedMessage(can_port_t port, const can_frame_t *frame);

void can_app_on_rx(can_driver_t *drv, const can_frame_t *frame)
{
    can_port_t port = can_driver_get_port(drv);

    if ((port == CAN_PORT_1) && (canopen_stage1_ready() != 0U)) {
        CO_t *co = canopen_stage1_co();
        if ((co != NULL) && (co->CANmodule != NULL)) {
            CO_CANmodule_notify_rx(co->CANmodule, frame);
        }
        return;
    }

    if (port == CAN_PORT_2) {
        can_service_on_port2_sdo_response(frame);
        can_service_on_port2_heartbeat(frame);
    }

    ProcessReceivedMessage(port, frame);
}

static void ProcessReceivedMessage(can_port_t port, const can_frame_t *frame)
{
    if (frame->dlc == 0U) {
        return;
    }

    uint32_t id = frame->id;

    if (id >= CAN1_M1_ID && id <= CAN2_M7_ID) {
        uint8_t index = (uint8_t)(id - CAN1_M1_ID);

        uint16_t raw_value = (uint16_t)((uint16_t)(frame->data[2U * index] << 8) | frame->data[2U * index + 1U]);
        uint8_t new_state = (uint8_t)((raw_value >> 15) & 0x01U);

        order_bus[port].state = new_state;
        if (new_state == 0U) {
            order_bus[port].given_current = raw_value & 0x7FFFU;
        } else {
            order_bus[port].speed = raw_value & 0x7FFFU;
        }
    }
}

void FDCAN_SendMotorData(can_port_t port, uint32_t id,
                         int16_t ecd, int16_t speed_rpm,
                         int16_t given_current, int16_t temperate)
{
    can_frame_t f;
    f.id = id;
    f.dlc = 8U;
    f.data[0] = (uint8_t)((ecd >> 8) & 0xFF);
    f.data[1] = (uint8_t)(ecd & 0xFF);
    f.data[2] = (uint8_t)((speed_rpm >> 8) & 0xFF);
    f.data[3] = (uint8_t)(speed_rpm & 0xFF);
    f.data[4] = (uint8_t)((given_current >> 8) & 0xFF);
    f.data[5] = (uint8_t)(given_current & 0xFF);
    f.data[6] = (uint8_t)((temperate >> 8) & 0xFF);
    f.data[7] = (uint8_t)(temperate & 0xFF);

    (void)can_service_send(port, &f);
}
