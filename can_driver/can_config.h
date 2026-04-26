/*
 * 板级 CAN 配置说明（无 HAL 符号）：
 * - 逻辑路数由 can_types.h 中 CAN_PORT_COUNT / can_port_t 定义。
 * - 与 CubeMX 的对应关系在 board_can.c 的句柄表中维护：下标 0=FDCAN1, 1=FDCAN2, 2=FDCAN3。
 * - 改 ioc 后若增删外设，请同步：CAN_PORT_COUNT、句柄表、MX_FDCANx_Init 调用顺序。
 */
#ifndef CAN_CONFIG_H
#define CAN_CONFIG_H

#include "can_types.h"

#endif
