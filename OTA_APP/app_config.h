/**
 * @file app_config.h
 * @brief Port / product knobs for OTA_APP modules (flash layout, buffers, log timing).
 *
 * Adjust here when retargeting UART, link script, or bootloader shared layout.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* --- Must match G4_OTA_BOOTLOADER bootloader_ota/boot_layout.h / boot_meta.h --- */
#define APP_SLOT_FLASH_BASE         0x08010000U /* Slot A link base (G4_OTA_APP.sct) */
#define APP_METADATA_PAGE_START     0x0800FC00U
#define APP_META_MAGIC              0xB007A51EU
#define APP_META_VERSION            3U
/** Same as bootloader boot_config.h BOOT_UPDATE_FLAG */
#define APP_BOOT_UPDATE_FLAG        (0xAA55AAAAU)
#define APP_META_SLOT_A             (0U)
#define APP_META_SLOT_B             (1U)
#define APP_META_SLOT_NONE          (0xFFU)
/** Match bootloader BOOT_OTA_TARGET_USE_INACTIVE */
#define APP_OTA_TARGET_USE_INACTIVE (0xFFU)

/** 元数据页整页擦写失败时的最大尝试次数（含首次） */
#define APP_META_FLASH_PAGE_MAX_ATTEMPTS 3U

/** UART OTA command line parser (app_uart_trigger.c) */
#define APP_OTA_LINE_MAX            48U
/* Must hold at least one paged OTA burst (512B page + 4B CRC + jitter). */
#define APP_UART_RING_SIZE          2048U

/** app_log_printf() formatting buffer and HAL_UART_Transmit timeout */
#define APP_LOG_BUFFER_SIZE         128U
#define APP_LOG_UART_TRANSMIT_TIMEOUT_MS 1000U

#endif /* APP_CONFIG_H */
