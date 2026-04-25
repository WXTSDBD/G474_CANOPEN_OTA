/*
 * ext_ota_layout.h — 外部 SPI NOR（W25Q）上 OTA 槽与持久化区地址布局。
 * 下一包分页 UART 写入目标槽由 boot_meta_t.ext_ota_staging_cursor 轮转决定，线路上 paged 头的 slot 字节忽略。
 */
#ifndef EXT_OTA_LAYOUT_H
#define EXT_OTA_LAYOUT_H

#include <stdint.h>

#define EXT_OTA_SLOT_COUNT   (3U)

#define EXT_OTA_SLOT0_BASE   (0x00000000U)
#define EXT_OTA_SLOT1_BASE   (0x00100000U)
#define EXT_OTA_SLOT2_BASE   (0x00200000U)

#define EXT_OTA_SLOT_SIZE    (0x00100000U)

/* 不参与 round-robin 的 KV 区（boot_service persist 等） */
#define EXT_OTA_PERSIST_BASE (0x00300000U)
#define EXT_OTA_PERSIST_SIZE (0x00100000U)

/* 遗留：固定目标槽；分页 OTA 以 meta.ext_ota_staging_cursor 为准 */
#ifndef EXT_OTA_PAGED_DEST_SLOT
#define EXT_OTA_PAGED_DEST_SLOT (0U)
#endif

static inline uint32_t ext_ota_slot_base(uint8_t slot_idx)
{
    switch (slot_idx) {
    case 0U:
        return EXT_OTA_SLOT0_BASE;
    case 1U:
        return EXT_OTA_SLOT1_BASE;
    case 2U:
        return EXT_OTA_SLOT2_BASE;
    default:
        return 0xFFFFFFFFU;
    }
}

#endif /* EXT_OTA_LAYOUT_H */
