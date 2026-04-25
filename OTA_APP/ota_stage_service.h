/**
 * @file ota_stage_service.h
 * @brief Protocol-agnostic staging of a full .ota into external SPI NOR.
 *
 * This layer is intended to be reused by UART paged OTA and future CAN OTA.
 * It owns: slot selection (round-robin cursor), external flash writes, and the
 * final "set PENDING + reset" handoff to the bootloader install phase.
 */
#ifndef OTA_STAGE_SERVICE_H
#define OTA_STAGE_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t slot;        /**< External SPI slot chosen for this staging session (0..2). */
    uint32_t total_len;  /**< Full .ota length staged to external SPI (bytes). */
    uint32_t sectors;    /**< Number of 4KB sectors to erase for total_len (for caller's erase loop). */
} ota_stage_plan_t;

/**
 * Pick external SPI slot based on meta cursor and compute erase plan.
 * @return true on success (out filled).
 */
bool ota_stage_service_begin(uint32_t ota_total_len, ota_stage_plan_t *out);

/**
 * Write data to the staged slot at given offset.
 * Assumes the target region has already been erased.
 */
bool ota_stage_service_write(const ota_stage_plan_t *plan, uint32_t off, const uint8_t *data, uint32_t len);

/**
 * Commit meta fields for bootloader install (PENDING + slot/len + cursor++) and reset.
 * Never returns on success.
 */
void ota_stage_service_finish_and_reset(const ota_stage_plan_t *plan);

#endif /* OTA_STAGE_SERVICE_H */

