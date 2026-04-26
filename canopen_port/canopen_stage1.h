#ifndef CANOPEN_STAGE1_H
#define CANOPEN_STAGE1_H

#include "CANopen.h"
#include <stdint.h>

void canopen_stage1_init(void);
void canopen_stage1_process(uint32_t timeDifference_us);
CO_t *canopen_stage1_co(void);
uint8_t canopen_stage1_ready(void);
void canopen_stage1_tick_test_send(void);

#endif
