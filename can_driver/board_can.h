/*
 * 板级：Cube 句柄与 can_driver 实例绑定，一路一行表 + 循环初始化。
 */
#ifndef BOARD_CAN_H
#define BOARD_CAN_H

#include "can_config.h"

void board_can_ports_init(void);

extern int board_can_config_result[CAN_PORT_COUNT];

#endif
