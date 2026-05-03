/*
 * ???/??????? ID ?????????order_bus?????????? can_port_t + can_service??
 * CAN ?????????? board_can_ports_init() ?????? board_can.c????
 * RX ???????can_hal_callback.c?????????can_app_on_rx??
 */
#include "COMMUNICATION_FDCAN.h"
#include "can_app_rx.h"
#include "can_config.h"
#include "can_driver_app.h"
#include "can_service.h"
#include "od_ext_registry.h"
#include "canopen_stage1.h"
#include "canopen_rx_bridge.h"
#include <string.h>

the_new_order order_bus[CAN_PORT_COUNT];

static void ProcessReceivedMessage(can_port_t port, const can_frame_t *frame);

#if (OTA_FD_PROTOCOL_ENABLE != 0) && (OTA_FD_ACK_ENABLE != 0)
static const uint8_t kOtaFdAckMagic = 0xAFU;
static const uint8_t kOtaFdAckCmdDl = 0x01U;
#define OTA_FD_ACK_ST_MALFORMED 0x0BU

static uint8_t ota_fd_map_feed_ret_to_status(int feed_ret)
{
    switch (feed_ret) {
        case 0:
            return 0U;
        case -1:
            return 0x01U;
        case -2:
            return 0x02U;
        case -3:
            return 0x03U;
        case -4:
            return 0x04U;
        case -5:
            return 0x05U;
        case -6:
            return 0x06U;
        case -7:
            return 0x07U;
        case -8:
            return 0x08U;
        case -9:
            return 0x09U;
        case -10:
            return 0x0AU;
        case -12:
            /* od_ext_registry: chunk_gate CRC misses exhausted (0xE036), payloads locked until abort */
            return 0x0DU;
        default:
            return 0xFEU;
    }
}

static void ota_fd_send_ack(can_port_t port, uint32_t file_off, uint32_t paylen, uint32_t ack_st)
{
    can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.fd_format = 0U;
    f.id = (uint32_t)OTA_FD_ACK_STD_ID;
    f.dlc = 8U;
    f.data[0] = kOtaFdAckMagic;
    f.data[1] = kOtaFdAckCmdDl;
    f.data[2] = (uint8_t)(ack_st & 0xFFU);
    if (paylen > 60U) {
        paylen = 60U;
    }
    f.data[3] = (uint8_t)paylen;
    f.data[4] = (uint8_t)(file_off & 0xFFU);
    f.data[5] = (uint8_t)((file_off >> 8U) & 0xFFU);
    f.data[6] = (uint8_t)((file_off >> 16U) & 0xFFU);
    f.data[7] = (uint8_t)((file_off >> 24U) & 0xFFU);
    (void)can_service_send(port, &f);
}
#endif

void can_app_on_rx(can_driver_t *drv, const can_frame_t *frame)
{
    can_port_t port = can_driver_get_port(drv);

    /* PORT_1 + CAN FD 长帧暂不交给 CANopen（栈侧按 DLC≤8）；留给后续私有 OTA 等在 ProcessReceivedMessage 扩展。 */
    if ((port == CAN_PORT_1) && (frame != NULL) && (frame->fd_format != 0U) && (frame->dlc > 8U)) {
        ProcessReceivedMessage(port, frame);
        return;
    }

    if ((port == CAN_PORT_1) && (canopen_stage1_ready() != 0U)) {
        CO_t *co = canopen_stage1_co();
        if ((co != NULL) && (co->CANmodule != NULL)) {
            can_driver_app_trace_rx_port1(frame->id);
            CO_CANmodule_notify_rx(co->CANmodule, frame);
            can_driver_app_kick_co_process();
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

#if (OTA_FD_PROTOCOL_ENABLE != 0)
    if ((port == (can_port_t)OTA_FD_CAN_PORT) && (frame->id == OTA_FD_RX_STD_ID) && (frame->fd_format != 0U)
        && (frame->dlc > 8U)) {
        if (frame->dlc < 5U) {
#if (OTA_FD_ACK_ENABLE != 0)
            uint32_t fo_bad = 0U;
            if (frame->dlc >= 4U) {
                fo_bad = (uint32_t)frame->data[0] | ((uint32_t)frame->data[1] << 8U)
                         | ((uint32_t)frame->data[2] << 16U) | ((uint32_t)frame->data[3] << 24U);
            }
            ota_fd_send_ack(port, fo_bad, 0U, OTA_FD_ACK_ST_MALFORMED);
#endif
            return;
        }
        uint32_t paylen = (uint32_t)frame->dlc - 4U;
        if (paylen > 60U) {
#if (OTA_FD_ACK_ENABLE != 0)
            uint32_t fo_bad = (uint32_t)frame->data[0] | ((uint32_t)frame->data[1] << 8U)
                              | ((uint32_t)frame->data[2] << 16U) | ((uint32_t)frame->data[3] << 24U);
            ota_fd_send_ack(port, fo_bad, 0U, OTA_FD_ACK_ST_MALFORMED);
#endif
            return;
        }
        uint32_t file_off = (uint32_t)frame->data[0] | ((uint32_t)frame->data[1] << 8U)
                            | ((uint32_t)frame->data[2] << 16U) | ((uint32_t)frame->data[3] << 24U);
#if (OTA_FD_ACK_ENABLE != 0)
        uint32_t ack_paylen = paylen;
#endif
        int feed_ret = od_ext_registry_ota_fd_feed(
            file_off, &frame->data[4], (uint32_t)paylen,
#if (OTA_FD_ACK_ENABLE != 0)
            &ack_paylen
#else
            NULL
#endif
        );
#if (OTA_FD_ACK_ENABLE != 0)
        ota_fd_send_ack(port, file_off, ack_paylen, (uint32_t)ota_fd_map_feed_ret_to_status(feed_ret));
#else
        (void)feed_ret;
#endif
        return;
    }
#endif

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
    (void)memset(&f, 0, sizeof(f));
    f.fd_format = 0U;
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
