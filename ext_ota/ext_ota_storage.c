/*
 * ext_ota_storage.c — 基于 W25Q 的槽擦写读与绝对地址辅助、slot0 自测扫扇区。
 */
#include "ext_ota_storage.h"
#include "ext_ota_layout.h"
#include "ota_flash_trace.h"
#include "spi_flash_bus.h"
#include "uart_log.h"
#include "w25qxx.h"

#include <string.h>

#define W25_SECTOR_SIZE  (4096U)
#define WRITE_CHUNK      (256U)

/* 检查 slot 内 [offset, offset+len) 是否落在该槽容量内。 */
static bool addr_range_ok(uint8_t slot_idx, uint32_t offset, uint32_t len)
{
    if (!ExtOtaStorage_SlotValid(slot_idx)) {
        return false;
    }
    if (offset > EXT_OTA_SLOT_SIZE || len > EXT_OTA_SLOT_SIZE - offset) {
        return false;
    }
    return true;
}

/* 外部 SPI 槽位索引是否在编译期配置的槽数量内。 */
bool ExtOtaStorage_SlotValid(uint8_t slot_idx)
{
    return (slot_idx < EXT_OTA_SLOT_COUNT);
}

/* 擦除某个 OTA 槽对应的整段外部 Flash（按扇区循环擦除）。 */
bool ExtOtaStorage_EraseSlot(W25QXX_Handle *hf, uint8_t slot_idx)
{
    if (hf == NULL || !ExtOtaStorage_SlotValid(slot_idx)) {
        return false;
    }
    uint32_t base = ext_ota_slot_base(slot_idx); // 该槽在 W25Q 上的绝对起始地址
    if (base == 0xFFFFFFFFU) {
        return false;
    }
    spi_flash_bus_lock();
    uint32_t n_sectors = EXT_OTA_SLOT_SIZE / W25_SECTOR_SIZE; // 槽占用的扇区数
    uint32_t sec_first = base / W25_SECTOR_SIZE; // 槽内第一扇区全局扇区号
    for (uint32_t i = 0U; i < n_sectors; i++) {
        if (W25QXX_Erase_Sector(hf, sec_first + i) != W25QXX_OK) {
            spi_flash_bus_unlock();
            return false;
        }
    }
    spi_flash_bus_unlock();
    return true;
}

/* 向槽内相对偏移写入数据（内部按 256B 块调用 W25QXX_Write）。 */
bool ExtOtaStorage_Write(W25QXX_Handle *hf, uint8_t slot_idx, uint32_t offset, const uint8_t *data,
                         uint32_t len)
{
    if (hf == NULL || data == NULL || len == 0U) {
        return false;
    }
    if (!addr_range_ok(slot_idx, offset, len)) {
        return false;
    }
    uint32_t base = ext_ota_slot_base(slot_idx);
    uint32_t addr = base + offset;

    spi_flash_bus_lock();
    uint32_t left = len; // 剩余待写字节数
    uint32_t pos = 0U; // 已相对当前 buffer 推进的字节数
    uint8_t chunk[WRITE_CHUNK];

    while (left > 0U) {
        uint16_t n = (left > WRITE_CHUNK) ? (uint16_t)WRITE_CHUNK : (uint16_t)left;
        memcpy(chunk, data + pos, n);
        if (W25QXX_Write(hf, chunk, addr + pos, n) != W25QXX_OK) {
            spi_flash_bus_unlock();
            return false;
        }
        pos += n;
        left -= n;
    }
    spi_flash_bus_unlock();
    return true;
}

bool ExtOtaStorage_WriteErased(W25QXX_Handle *hf, uint8_t slot_idx, uint32_t offset, const uint8_t *data,
                               uint32_t len)
{
    if (hf == NULL || data == NULL || len == 0U) {
        return false;
    }
    if (!addr_range_ok(slot_idx, offset, len)) {
        return false;
    }
    uint32_t base = ext_ota_slot_base(slot_idx);
    uint32_t addr = base + offset;

#if OTA_FLASH_SPI_TRACE
    uint32_t t0 = HAL_GetTick();
    LOGI("[ota_flash] we lk+ slot=%u off=%lu addr=0x%08lX len=%lu t=%lu\r\n", (unsigned)slot_idx,
         (unsigned long)offset, (unsigned long)addr, (unsigned long)len, (unsigned long)t0);
#endif
    spi_flash_bus_lock();
#if OTA_FLASH_SPI_TRACE
    LOGI("[ota_flash] we pre Write_Erased t=%lu\r\n", (unsigned long)HAL_GetTick());
#endif
    /* Fast write assumes target is erased (0xFF). */
    uint8_t werr = W25QXX_Write_Erased(hf, (uint8_t *)(const void *)data, addr, (uint16_t)len);
#if OTA_FLASH_SPI_TRACE
    LOGI("[ota_flash] we post Write_Erased t=%lu dt=%lu\r\n", (unsigned long)HAL_GetTick(),
         (unsigned long)(HAL_GetTick() - t0));
#endif
    spi_flash_bus_unlock();
#if OTA_FLASH_SPI_TRACE
    LOGI("[ota_flash] we ulk slot=%u off=%lu t=%lu\r\n", (unsigned)slot_idx, (unsigned long)offset,
         (unsigned long)HAL_GetTick());
#endif
    return (werr == W25QXX_OK);
}

/* 从槽内相对偏移读出数据（单次 Read 最多 65535B，长读循环拆分）。 */
bool ExtOtaStorage_Read(W25QXX_Handle *hf, uint8_t slot_idx, uint32_t offset, uint8_t *data, uint32_t len)
{
    if (hf == NULL || data == NULL || len == 0U) {
        return false;
    }
    if (!addr_range_ok(slot_idx, offset, len)) {
        return false;
    }
    uint32_t base = ext_ota_slot_base(slot_idx);
    uint32_t addr = base + offset;

    spi_flash_bus_lock();
    uint32_t left = len;
    uint32_t pos = 0U;
    while (left > 0U) {
        uint16_t n = (left > 65535U) ? 65535U : (uint16_t)left;
        W25QXX_Read(hf, data + pos, addr + pos, n);
        pos += n;
        left -= n;
    }
    spi_flash_bus_unlock();
    return true;
}

/* 按绝对地址擦除一个 4KB 扇区（用于持久化 KV 等非槽对齐区域）。 */
bool ExtOtaStorage_EraseAbsSector(W25QXX_Handle *hf, uint32_t abs_addr)
{
    if (hf == NULL) {
        return false;
    }
    uint32_t sec = abs_addr / W25_SECTOR_SIZE;

    spi_flash_bus_lock();
    uint8_t er = W25QXX_Erase_Sector(hf, sec);
    spi_flash_bus_unlock();
    return (er == W25QXX_OK);
}

/* 按绝对地址写入（不经过槽索引，用于 persist 扇区等）。 */
bool ExtOtaStorage_WriteAbs(W25QXX_Handle *hf, uint32_t abs_addr, const uint8_t *data, uint32_t len)
{
    if (hf == NULL || data == NULL || len == 0U) {
        return false;
    }
    spi_flash_bus_lock();
    uint32_t left = len;
    uint32_t pos = 0U;
    uint8_t chunk[WRITE_CHUNK];
    while (left > 0U) {
        uint16_t n = (left > WRITE_CHUNK) ? (uint16_t)WRITE_CHUNK : (uint16_t)left;
        memcpy(chunk, data + pos, n);
        if (W25QXX_Write(hf, chunk, abs_addr + pos, n) != W25QXX_OK) {
            spi_flash_bus_unlock();
            return false;
        }
        pos += n;
        left -= n;
    }
    spi_flash_bus_unlock();
    return true;
}

/* 按绝对地址读出（长读循环拆分）。 */
bool ExtOtaStorage_ReadAbs(W25QXX_Handle *hf, uint32_t abs_addr, uint8_t *data, uint32_t len)
{
    if (hf == NULL || data == NULL || len == 0U) {
        return false;
    }
    spi_flash_bus_lock();
    uint32_t left = len;
    uint32_t pos = 0U;
    while (left > 0U) {
        uint16_t n = (left > 65535U) ? 65535U : (uint16_t)left;
        W25QXX_Read(hf, data + pos, abs_addr + pos, n);
        pos += n;
        left -= n;
    }
    spi_flash_bus_unlock();
    return true;
}

#define SELFTEST_PROBE_LEN  (32U)
#define DIAG_N              (8U)
#define SWEEP_PROGRESS_SEC  (32U)

static uint8_t s_ext_ota_self_w[SELFTEST_PROBE_LEN]; // 自测每扇区写入的探针图案
static uint8_t s_ext_ota_self_r[SELFTEST_PROBE_LEN]; // 自测读回缓冲，与写入比对

/* 打印 8 字节十六进制，便于自测失败时对照 */
static void selftest_log_hex8(const char *tag, const uint8_t *p)
{
    LOGI("%s %02X%02X%02X%02X %02X%02X%02X%02X\r\n", tag, p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]);
}

/* 对 slot0 整槽逐扇区擦写校验：验证外部 SPI 擦除为 0xFF、写读一致与驱动边界。 */
bool ExtOtaStorage_SelfTest(W25QXX_Handle *hf)
{
    if (hf == NULL) {
        LOGI("[ext_ota] selftest: null handle\r\n");
        return false;
    }

    const uint8_t slot = 0U;
    uint32_t base = ext_ota_slot_base(slot);
    if (base == 0xFFFFFFFFU) {
        return false;
    }

    uint32_t n_sectors = EXT_OTA_SLOT_SIZE / W25_SECTOR_SIZE;
    uint8_t sample[DIAG_N]; // 擦除后读头几个字节，应为全 0xFF
    uint8_t raw_head[DIAG_N]; // 与 ExtOtaStorage_Read 并行：ReadAbs 对比

    LOGI("[ext_ota] sweep slot%u: sec 0..%lu (~%lu s erase)\r\n", (unsigned)slot, (unsigned long)(n_sectors - 1U),
         (unsigned long)n_sectors);
    spi_flash_bus_lock();
    LOGI("[ext_ota] diag: SR=0x%02X id=0x%04X\r\n", (unsigned)W25QXX_ReadSR(hf), (unsigned)hf->flash_id);
    spi_flash_bus_unlock();

    for (uint32_t si = 0U; si < n_sectors; si++) {
        uint32_t off = si * W25_SECTOR_SIZE; // 槽内相对偏移
        uint32_t abs_addr = base + off;

        if ((si % SWEEP_PROGRESS_SEC) == 0U) {
            LOGI("[ext_ota] sweep ... sec=%lu abs=0x%08lX\r\n", (unsigned long)si, (unsigned long)abs_addr);
        }

        if (!ExtOtaStorage_EraseAbsSector(hf, abs_addr)) {
            LOGI("[ext_ota] FAIL erase_abs sec=%lu abs=0x%08lX\r\n", (unsigned long)si, (unsigned long)abs_addr);
            return false;
        }

        if (!ExtOtaStorage_ReadAbs(hf, abs_addr, sample, DIAG_N)) {
            LOGI("[ext_ota] FAIL read_abs post_erase sec=%lu\r\n", (unsigned long)si);
            return false;
        }
        for (uint32_t j = 0U; j < DIAG_N; j++) {
            if (sample[j] != 0xFFU) {
                LOGI("[ext_ota] FAIL post_erase sec=%lu abs=0x%08lX SR=0x%02X\r\n", (unsigned long)si,
                     (unsigned long)abs_addr, (unsigned)W25QXX_ReadSR(hf));
                selftest_log_hex8("[ext_ota] got:", sample);
                return false;
            }
        }

        for (uint32_t j = 0U; j < SELFTEST_PROBE_LEN; j++) {
            s_ext_ota_self_w[j] = (uint8_t)(0xA5U ^ (j & 0xFFU) ^ (uint8_t)(si & 0xFFU));
        }

        if (!ExtOtaStorage_Write(hf, slot, off, s_ext_ota_self_w, SELFTEST_PROBE_LEN)) {
            LOGI("[ext_ota] FAIL write sec=%lu abs=0x%08lX\r\n", (unsigned long)si, (unsigned long)abs_addr);
            return false;
        }

        if (!ExtOtaStorage_ReadAbs(hf, abs_addr, raw_head, DIAG_N)) {
            LOGI("[ext_ota] FAIL read_abs raw_head sec=%lu\r\n", (unsigned long)si);
            return false;
        }

        memset(s_ext_ota_self_r, 0, sizeof(s_ext_ota_self_r));
        if (!ExtOtaStorage_Read(hf, slot, off, s_ext_ota_self_r, SELFTEST_PROBE_LEN)) {
            LOGI("[ext_ota] FAIL read sec=%lu abs=0x%08lX\r\n", (unsigned long)si, (unsigned long)abs_addr);
            return false;
        }

        if (memcmp(s_ext_ota_self_w, s_ext_ota_self_r, SELFTEST_PROBE_LEN) != 0) {
            LOGI("[ext_ota] FAIL cmp sec=%lu abs=0x%08lX SR=0x%02X\r\n", (unsigned long)si, (unsigned long)abs_addr,
                 (unsigned)W25QXX_ReadSR(hf));
            selftest_log_hex8("[ext_ota] expect:", s_ext_ota_self_w);
            selftest_log_hex8("[ext_ota] ext_rd:", s_ext_ota_self_r);
            selftest_log_hex8("[ext_ota] raw_rd:", raw_head);
            if (memcmp(s_ext_ota_self_w, raw_head, DIAG_N) == 0 &&
                memcmp(s_ext_ota_self_w, s_ext_ota_self_r, DIAG_N) != 0) {
                LOGI("[ext_ota] diag: raw OK ext FAIL -> ExtOtaStorage_Read\r\n");
            } else if (memcmp(s_ext_ota_self_w, raw_head, DIAG_N) != 0) {
                LOGI("[ext_ota] diag: raw mismatch -> write/WP/capacity\r\n");
            }
            return false;
        }
    }

    LOGI("[ext_ota] sweep: OK all %lu sectors (probe %u B/sector)\r\n", (unsigned long)n_sectors,
         (unsigned)SELFTEST_PROBE_LEN);
    return true;
}
