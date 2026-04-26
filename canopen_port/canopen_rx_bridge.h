#ifndef CANOPEN_RX_BRIDGE_H
#define CANOPEN_RX_BRIDGE_H

#include "301/CO_driver.h"
#include "can_types.h"

void CO_CANmodule_notify_rx(CO_CANmodule_t *CANmodule, const can_frame_t *frame);

#endif
