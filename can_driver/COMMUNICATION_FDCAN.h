/*
 * 业务层（本工程：电机 CAN 协议）：仅依赖 can_types / can_service。
 * 外设初始化：board_can_ports_init()（board_can.h）；结果见 board_can_config_result[]。
 */
#ifndef COMMUNICATION_FDCAN_H
#define COMMUNICATION_FDCAN_H

#include <stdint.h>
#include "can_types.h"
#include "can_service.h"

typedef enum {
    CAN_ALL_ID   = 0x200,
    CAN1_M1_ID   = 0x201,
    CAN1_M2_ID   = 0x202,
    CAN1_M3_ID   = 0x203,
    CAN1_M4_ID   = 0x204,
    CAN2_M5_ID   = 0x205,
    CAN2_M6_ID   = 0x206,
    CAN2_M7_ID   = 0x207,
    CAN2_ALL_ID  = 0x1FF,
} CAN_MOTOR;

typedef struct {
    uint8_t  state;
    uint16_t speed;
    uint16_t given_current;
} the_new_order;

extern the_new_order order_bus[CAN_PORT_COUNT];

void FDCAN_SendMotorData(can_port_t port, uint32_t id,
                         int16_t ecd, int16_t speed_rpm,
                         int16_t given_current, int16_t temperate);

#endif
