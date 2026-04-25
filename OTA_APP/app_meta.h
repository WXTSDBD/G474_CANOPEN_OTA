/**
 * @file app_meta.h
 * @brief Boot metadata layout and flash helpers (must match bootloader boot_meta / boot_layout).
 */
#ifndef APP_META_H
#define APP_META_H

#include <stddef.h>
#include <stdint.h>

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t version;
    uint8_t active_slot;
    uint8_t pending_slot;
    uint8_t boot_attempts;
    uint8_t health_ok;
    uint32_t upgrade_state;
    uint8_t ota_target_slot;
    uint32_t ext_staged_len;          /**< Full .ota length on external SPI; 0 if none. */
    uint8_t ext_staged_slot;          /**< External SPI slot for pending install. */
    uint8_t ext_ota_staging_cursor;   /**< Next external SPI slot for paged UART (round-robin). */
    uint8_t ext_ota_pad[3];
    uint32_t ext_slot_image_len[3];   /**< Last successful paged .ota length per external SPI slot. */
    uint8_t reserved[214];
    uint32_t update_flag;
} app_boot_meta_t;

typedef char app_meta_size_chk[(sizeof(app_boot_meta_t) == 256U) ? 1 : -1];
typedef char app_meta_off_chk[(offsetof(app_boot_meta_t, update_flag) == 0xFCU) ? 1 : -1];

void app_request_bootloader_ota(void);
void app_meta_promote_pending_if_running(void);
void app_meta_commit_defaults_if_invalid(void);
void app_meta_mark_healthy_goal4(void);

/* Read current ext_ota_staging_cursor (0..2), defaulting to 0 on invalid meta. */
uint8_t app_meta_ext_pick_staging_slot(void);

/* After APP stages a full .ota into external flash, set bootloader pending-install fields and reset. */
void app_meta_set_ext_pending_and_reset(uint8_t ext_slot, uint32_t ota_total_len);

#endif /* APP_META_H */
