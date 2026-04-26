/*
 * board_can：句柄表顺序须与 can_port_t 下标一致（0=第一路 FDCAN 实例）。
 * 换板或删减路数时：改表、改 CAN_PORT_COUNT、改 MX 初始化。
 */
#include "board_can.h"
#include "can_driver.h"
#include "fdcan.h"

int board_can_config_result[CAN_PORT_COUNT];

static uint8_t s_board_ports_inited;

static FDCAN_HandleTypeDef *const s_hfdcan_table[CAN_PORT_COUNT] = {
    &hfdcan1,
    &hfdcan2,
    &hfdcan3,
};

void board_can_ports_init(void)
{
    if (s_board_ports_inited != 0U) {
        return;
    }
    s_board_ports_inited = 1U;

    for (unsigned i = 0; i < CAN_PORT_COUNT; i++) {
        can_driver_t *drv = NULL;
        int rc = can_driver_init(&drv, s_hfdcan_table[i], (uint8_t)i);
        board_can_config_result[i] = rc;
        (void)drv;
    }
}
