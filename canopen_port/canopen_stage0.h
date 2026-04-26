/*
 * 阶段 0：最小 CO 模块 + 周期 CO_CANsend（无 OD、无完整协议栈）。
 */
#ifndef CANOPEN_STAGE0_H
#define CANOPEN_STAGE0_H

void canopen_stage0_init(void);
void canopen_stage0_tick_send(void);

#endif
