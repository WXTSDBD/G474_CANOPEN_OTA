/*
 * 公共类型层（无 HAL 依赖，可任意模块包含）：
 *   - can_frame_t：经典 CAN 一帧
 *   - can_port_t / CAN_PORT_COUNT：逻辑端口，与具体 FDCAN 外设由板级或 driver 绑定
 *
 * 分层：types -> can_driver(HAL) -> can_service -> 业务(COMMUNICATION 等)
 */
#ifndef CAN_TYPES_H
#define CAN_TYPES_H

#include <stdint.h>

#define CAN_PORT_COUNT  3U

typedef struct {
    uint32_t id;
    uint8_t  data[8];
    uint8_t  dlc;
} can_frame_t;

typedef enum {
    CAN_PORT_1 = 0,
    CAN_PORT_2 = 1,
    CAN_PORT_3 = 2,
} can_port_t;

#endif
