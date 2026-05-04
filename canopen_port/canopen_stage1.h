#ifndef CANOPEN_STAGE1_H
#define CANOPEN_STAGE1_H

#include "CANopen.h"
#include <stdint.h>

void canopen_stage1_init(void);
void canopen_stage1_process(uint32_t timeDifference_us);
CO_t *canopen_stage1_co(void);
uint8_t canopen_stage1_ready(void);
void canopen_stage1_tick_test_send(void);

/** Refresh OD 0x200B (comm status snapshot for SDO readback). Call rate: once per canopen_stage1_process. */
void canopen_stage1_refresh_comm_status_od(void);

#endif
