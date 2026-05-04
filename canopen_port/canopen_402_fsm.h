/**
 * @file canopen_402_fsm.h
 * @brief CiA 402 drive profile — minimal slave state machine (6040/6041/6060/6061/603F).
 *
 * Runs on OD RAM (`OD_for_402_20260504_RAM`); keep logic free of blocking calls.
 * Call order: after `CO_process_RPDO()` so RPDO-updated `6040` is visible, before `CO_process_TPDO()`.
 * @param timeDifference_us same as `CO_process` / RPDO tick (e.g. `appl_us` from stage1), for profile motion.
 */
#ifndef CANOPEN_402_FSM_H
#define CANOPEN_402_FSM_H

#include <stdint.h>

void canopen_402_fsm_init(void);

/**
 * After NMT reset communication / reset node (CO_process returns CO_RESET_*), resync CiA402 OD RAM and FSM to
 * cold-start defaults. Does not touch PDO mapping. Skipped when OTA session is active (caller may gate).
 */
void canopen_402_fsm_apply_communication_reset(void);

void canopen_402_fsm_process(uint32_t timeDifference_us);

/** Optional: drive external fault (e.g. motor / encoder); sets 603F and Fault state. */
void canopen_402_fsm_set_fault(uint16_t error_code);

#endif /* CANOPEN_402_FSM_H */
