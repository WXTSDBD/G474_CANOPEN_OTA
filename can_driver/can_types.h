/*
 * 公共类型层（无 HAL 依赖，可任意模块包含）：
 *   - can_frame_t：单板逻辑一帧（经典≤8 B 或 CAN FD 至多 64 B，见 CAN_FRAME_MAX_DLC）
 *   - can_port_t / CAN_PORT_COUNT：逻辑端口，与具体 FDCAN 外设由板级或 driver 绑定
 *
 * 分层：types -> can_driver(HAL) -> can_service -> 业务(COMMUNICATION 等)
 */
#ifndef CAN_TYPES_H
#define CAN_TYPES_H

#include <stdint.h>

#define CAN_PORT_COUNT  3U

/** 逻辑帧最大 DLC（字节），与 CAN FD 最大一致；经典 CAN 仅使用 DLC≤8 */
#define CAN_FRAME_MAX_DLC  64U

typedef struct {
    uint32_t id;
    /** 载荷；经典帧仅使用前 dlc≤8 */
    uint8_t data[CAN_FRAME_MAX_DLC];
    /** 有效数据字节数（0..CAN_FRAME_MAX_DLC）；与 RxHeader DLC 对齐 */
    uint8_t dlc;
    /** 非 0：CAN FD（数据相位）；收到经典帧后为 0 */
    uint8_t fd_format;
} can_frame_t;

typedef enum {
    CAN_PORT_1 = 0,
    CAN_PORT_2 = 1,
    CAN_PORT_3 = 2,
} can_port_t;

#endif
