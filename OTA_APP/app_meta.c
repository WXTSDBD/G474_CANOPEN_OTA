#include "app_meta.h"
#include "app_config.h"
#include "uart_log.h"

#include <string.h>

#include "stm32g4xx_hal.h"
#include "stm32g4xx_hal_flash.h"
#include "stm32g4xx_hal_flash_ex.h"
#include "stm32g4xx_hal_cortex.h"
#include "stm32g4xx.h"

/**
 * 将 meta 填成与 bootloader 约定一致的默认值（未升级、未 pending、update_flag 为全 1 等）。
 */
static void app_meta_fill_defaults(app_boot_meta_t *m)
{
    memset(m, 0, sizeof(*m));
    m->magic = APP_META_MAGIC;
    m->version = APP_META_VERSION;
    m->active_slot = 0U;
    m->pending_slot = 0xFFU;
    m->boot_attempts = 0U;
    m->health_ok = 0U;
    m->upgrade_state = 0U;
    m->ota_target_slot = APP_OTA_TARGET_USE_INACTIVE;
    m->ext_staged_len = 0U;
    m->ext_staged_slot = 0U;
    m->ext_ota_staging_cursor = 0U;
    m->ext_ota_pad[0] = 0U;
    m->ext_ota_pad[1] = 0U;
    m->ext_ota_pad[2] = 0U;
    m->ext_slot_image_len[0] = 0U;
    m->ext_slot_image_len[1] = 0U;
    m->ext_slot_image_len[2] = 0U;
    memset(m->reserved, 0, sizeof(m->reserved));
    m->update_flag = 0xFFFFFFFFU;
}

/**
 * 单次尝试：擦除元数据页并按 doubleword 写入完整 meta（规则与 bootloader 中 boot_meta.c 一致）。
 * 任一步失败会 Lock 并返回 -1；成功则 Lock 并返回 0。
 */
static int app_meta_flash_program_page_once(const app_boot_meta_t *meta)
{
    FLASH_EraseInitTypeDef erase_init = {0};  // HAL 擦除参数
    uint32_t page_error = 0xFFFFFFFFU;        // 擦除出错时 HAL 写入出错页信息
    uint32_t page_index = (APP_METADATA_PAGE_START - FLASH_BASE) / FLASH_PAGE_SIZE;  // 元数据所在 flash 页号

    HAL_FLASH_Unlock();
    erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_init.Banks = FLASH_BANK_1;
    erase_init.Page = page_index;
    erase_init.NbPages = 1U;
    if (HAL_FLASHEx_Erase(&erase_init, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return -1;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_BSY | FLASH_FLAG_PROGERR | FLASH_SR_WRPERR | FLASH_FLAG_EOP);

    for (uint32_t off = 0U; off < sizeof(app_boot_meta_t); off += 8U) {
        uint64_t w = 0U;  // 每次编程一个 doubleword（64bit）
        uint8_t copy_len = (uint8_t)((off + 8U > sizeof(app_boot_meta_t)) ? (sizeof(app_boot_meta_t) - off) : 8U);  // 最后一组可能不足 8 字节
        memcpy(&w, (const uint8_t *)meta + off, copy_len);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, APP_METADATA_PAGE_START + off, w) != HAL_OK) {
            HAL_FLASH_Lock();
            return -1;
        }
        (void)FLASH_WaitForLastOperation(500U);
    }
    HAL_FLASH_Lock();
    return 0;
}

/**
 * 整页擦写，带有限次重试（次数见 app_config.h）。擦除或编程中途失败会整页重试。
 * @return 0 成功，非 0 失败
 */
static int app_meta_flash_program_page(const app_boot_meta_t *meta)
{
    for (uint32_t attempt = 0U; attempt < APP_META_FLASH_PAGE_MAX_ATTEMPTS; attempt++) {
        if (attempt > 0U) {
            HAL_Delay(2U);  // 重试前短暂间隔，利于电源/总线恢复
        }
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_BSY | FLASH_FLAG_PROGERR | FLASH_SR_WRPERR | FLASH_FLAG_EOP);
        if (app_meta_flash_program_page_once(meta) == 0) {
            return 0;
        }
    }
    return -1;
}

/**
 * 槽位编号对应的 APP 区起始地址（与 bootloader 分区布局一致）。
 */
static uint32_t app_meta_slot_flash_base(uint8_t slot_id)
{
    if (slot_id == APP_META_SLOT_A) {
        return APP_SLOT_FLASH_BASE;
    }
    if (slot_id == APP_META_SLOT_B) {
        return 0x08020000U;  // BOOT_SLOT_B_START，与 bootloader 一致
    }
    return 0U;
}

uint8_t app_meta_ext_pick_staging_slot(void)
{
    app_boot_meta_t meta;
    memcpy(&meta, (const void *)APP_METADATA_PAGE_START, sizeof(meta));
    if (meta.magic != APP_META_MAGIC || meta.version != APP_META_VERSION) {
        app_meta_fill_defaults(&meta);
    }
    if (meta.ext_ota_staging_cursor >= 3U) {
        return 0U;
    }
    return meta.ext_ota_staging_cursor;
}

/**
 * 置位 update_flag 并复位进入 bootloader UART OTA；主机在复位后发送 .ota 或裸 bin。
 */
void app_request_bootloader_ota(void)
{
    app_boot_meta_t meta;  // 从 flash 读出再改写的副本
    memcpy(&meta, (const void *)APP_METADATA_PAGE_START, sizeof(meta));
    if (meta.magic != APP_META_MAGIC || meta.version != APP_META_VERSION) {
        app_meta_fill_defaults(&meta);
    }
    /* 0xFF：由 .ota 头选择槽；裸 bin 走 bootloader 非活跃槽规则 */
    meta.ota_target_slot = APP_OTA_TARGET_USE_INACTIVE;
    meta.update_flag = APP_BOOT_UPDATE_FLAG;
    if (app_meta_flash_program_page(&meta) != 0) {
        LOGI("[ota] set update_flag FAILED\r\n");
        return;
    }
    LOGI("[ota] update_flag set, ota_target=inactive (use .ota header), resetting...\r\n");
    HAL_NVIC_SystemReset();
    while (1) {
    }
}

/**
 * 若当前运行的是“待试用”镜像（pending 与当前物理槽一致），则把 pending 提交为 active，便于下次 OTA 打另一槽。
 */
void app_meta_promote_pending_if_running(void)
{
    app_boot_meta_t meta;
    memcpy(&meta, (const void *)APP_METADATA_PAGE_START, sizeof(meta));
    if (meta.magic != APP_META_MAGIC || meta.version != APP_META_VERSION) {
        return;
    }
    if (meta.pending_slot != APP_META_SLOT_A && meta.pending_slot != APP_META_SLOT_B) {
        return;
    }
    if (app_meta_slot_flash_base(meta.pending_slot) != APP_SLOT_FLASH_BASE) {
        return;
    }
    meta.active_slot = meta.pending_slot;
    meta.pending_slot = APP_META_SLOT_NONE;
    if (app_meta_flash_program_page(&meta) == 0) {
        LOGI("[ab] pending -> active committed (running slot == pending)\r\n");
    } else {
        LOGI("[ab] pending -> active commit FAILED\r\n");
    }
}

/**
 * 上电早期：若元数据页无合法 magic/version，则擦页并写入默认 meta，保证 bootloader 侧可见有效结构。
 */
void app_meta_commit_defaults_if_invalid(void)
{
    const uint32_t *w = (const uint32_t *)APP_METADATA_PAGE_START;  // 直接读前两个 word 判断有效性
    if (w[0] == APP_META_MAGIC && w[1] == APP_META_VERSION) {
        return;
    }

    app_boot_meta_t meta;
    app_meta_fill_defaults(&meta);
    (void)app_meta_flash_program_page(&meta);
}

/**
 * Goal4：本 boot 已健康进 APP，写回 boot_attempts=0、health_ok=1，需在 UART/时钟就绪后调用以便打印日志。
 */
void app_meta_mark_healthy_goal4(void)
{
    app_boot_meta_t meta;
    memcpy(&meta, (const void *)APP_METADATA_PAGE_START, sizeof(meta));
    if (meta.magic != APP_META_MAGIC || meta.version != APP_META_VERSION) {
        app_meta_fill_defaults(&meta);
    }
    if (meta.health_ok == 1U && meta.boot_attempts == 0U && meta.magic == APP_META_MAGIC
        && meta.version == APP_META_VERSION) {
        LOGI("[goal4] meta already healthy (attempts=0 health=1), skip flash write\r\n");
        return;
    }
    meta.boot_attempts = 0U;
    meta.health_ok = 1U;
    if (app_meta_flash_program_page(&meta) == 0) {
        LOGI("[goal4] APP marked healthy: boot_attempts=0 health_ok=1 meta commit ok\r\n");
    } else {
        LOGI("[goal4] APP mark healthy: meta program FAILED\r\n");
    }
}

void app_meta_set_ext_pending_and_reset(uint8_t ext_slot, uint32_t ota_total_len)
{
    /* Must match bootloader boot_meta.h */
    const uint32_t BOOT_EXT_UPGRADE_PENDING = 0xE51A0001UL;

    app_boot_meta_t meta;
    memcpy(&meta, (const void *)APP_METADATA_PAGE_START, sizeof(meta));
    if (meta.magic != APP_META_MAGIC || meta.version != APP_META_VERSION) {
        app_meta_fill_defaults(&meta);
    }

    meta.upgrade_state = BOOT_EXT_UPGRADE_PENDING;
    meta.ext_staged_len = ota_total_len;
    meta.ext_staged_slot = ext_slot;
    if (ext_slot < 3U) {
        meta.ext_slot_image_len[ext_slot] = ota_total_len;
    }
    meta.ext_ota_staging_cursor = (uint8_t)(((uint32_t)ext_slot + 1U) % 3U);

    LOGI("[app_ota] meta: set PENDING ext_slot=%u len=%lu -> commit\r\n", (unsigned)ext_slot,
         (unsigned long)ota_total_len);

    if (app_meta_flash_program_page(&meta) != 0) {
        LOGI("[app_ota] meta: PENDING commit FAILED (stay in APP)\r\n");
        return;
    }

    LOGI("[app_ota] meta: PENDING commit OK -> reset to bootloader install\r\n");
    HAL_NVIC_SystemReset();
    while (1) {
    }
}
