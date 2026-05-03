/**
 * @file ota_stage_erase.h
 * @brief Non-blocking sector erase for an external OTA staging slot (shared by UART + CAN).
 *
 * One sector (4KB) per ota_stage_erase_poll() call to keep the system responsive.
 */
#ifndef OTA_STAGE_ERASE_H
#define OTA_STAGE_ERASE_H

#include <stdint.h>

#include "ota_stage_service.h"

void ota_stage_erase_begin(const ota_stage_plan_t *plan);

/**
 * Optional: between sectors, call osDelay(ms) after each successful erase (CAN OTA pacing).
 * UART paged OTA leaves default 0. Cleared in ota_stage_erase_begin().
 */
void ota_stage_erase_set_inter_sector_delay_ms(uint16_t ms);

/**
 * Erase the next sector if the erase phase is not finished.
 * @return 0 = more sectors pending; 1 = all sectors erased (or idle/nothing to do); -1 = W25/SPI error
 */
int ota_stage_erase_poll(void);

uint32_t ota_stage_erase_erased_count(void);
uint32_t ota_stage_erase_sector_total(void);

#endif /* OTA_STAGE_ERASE_H */
