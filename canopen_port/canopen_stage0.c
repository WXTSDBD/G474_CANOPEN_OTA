/*
 * 阶段 0 演示：单 TX 槽，周期 CO_CANsend，经 can_service 到 FDCAN。
 */
#include "canopen_stage0.h"
#include "301/CO_driver.h"
#include "can_types.h"
#include "co_hw_handle.h"

#ifndef CANOPEN_STAGE0_TEST_COBID
#define CANOPEN_STAGE0_TEST_COBID 0x7F0U   // 测试用 11 位 ID，避免与现场设备冲突可改工程宏
#endif

#ifndef CANOPEN_STAGE0_PORT
#define CANOPEN_STAGE0_PORT CAN_PORT_1   // 与 board_can 句柄表下标一致
#endif

static co_hw_handle_t s_co_hw;
static CO_CANmodule_t s_can_module;
static CO_CANrx_t s_rx[1];
static CO_CANtx_t s_tx[1];

/* 初始化最小 CO 模块与 8 字节 TX 槽 */
void canopen_stage0_init(void)
{
    CO_ReturnError_t err;

    s_co_hw.port = CANOPEN_STAGE0_PORT;

    err = CO_CANmodule_init(&s_can_module, &s_co_hw, s_rx, 1U, s_tx, 1U, 125U);
    (void)err;

    CO_CANsetNormalMode(&s_can_module);

    (void)CO_CANtxBufferInit(&s_can_module, 0U, CANOPEN_STAGE0_TEST_COBID, false, 8U, false);
}

/* 发一帧测试数据：首字节递增，便于示波器/PC 工具确认链路 */
void canopen_stage0_tick_send(void)
{
    static uint8_t ctr;   // 递增载荷字节

    s_tx[0].data[0] = ctr++;
    (void)CO_CANsend(&s_can_module, &s_tx[0]);
}
