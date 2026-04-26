/*
 * paged_download.c — 分页 UART 写入外部 SPI 并提交 meta。
 */
#include "paged_download.h"
#include "uart_log.h"
#include "uart_out.h"
#include "ext_ota_layout.h"
#include "ext_ota_storage.h"
#include "ota_image.h"

#include "stm32g4xx_hal.h"
#include "crc.h"
#include "usart.h"
#include "w25qxx.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* APP compat: keep logs/build working for milestone A/B. */
#ifndef BOOT_OTA_PAGE_SIZE
#define BOOT_OTA_PAGE_SIZE (512U)
#endif

#ifndef BOOT_PAGED_CHUNK_TIMEOUT_MS
#define BOOT_PAGED_CHUNK_TIMEOUT_MS (3000U)
#endif

#ifndef BOOT_LOG_VERBOSE
#define BOOT_LOG_VERBOSE (0)
#endif

#define boot_log(...)  LOGI(__VA_ARGS__)
#define boot_log_v(...) LOGI(__VA_ARGS__)

#define BOOT_ERR(cls, reason, fmt, ...) \
    boot_log("[err] code=0x%02X%02X " fmt, (unsigned)(cls), (unsigned)(reason), ##__VA_ARGS__)

/* 向主机回单字节 ACK/NACK（流控与协议应答）。 */
static void paged_tx_u8(uint8_t b)
{
    uart_out_proto_write(&b, 1U, 1000U);
}

/* 4 字节小端转 uint32_t。 */
static uint32_t paged_le32(const uint8_t b[4])
{
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8U) | ((uint32_t)b[2] << 16U) | ((uint32_t)b[3] << 24U);
}

/* 对一页 512B 数据用硬件 CRC 计算 CRC32（与 MX_CRC_Init 配置一致）。 */
static uint32_t paged_crc32_hw_512(const uint8_t *page512)
{
    if (page512 == NULL) {
        return 0U;
    }

    /* CRC peripheral is configured by MX_CRC_Init(): default poly (0x04C11DB7), init=0xFFFFFFFF,
     * no input/output inversion, input format bytes. */
    __HAL_CRC_DR_RESET(&hcrc);

    /* HAL CRC expects uint32_t*; ensure word-aligned access even if page_buf is not aligned. */
    uintptr_t a = (uintptr_t)(const void *)page512;
    if ((a & 3U) != 0U) {
        uint32_t tmp[BOOT_OTA_PAGE_SIZE / 4U];
        memcpy(tmp, page512, BOOT_OTA_PAGE_SIZE);
        return HAL_CRC_Accumulate(&hcrc, tmp, BOOT_OTA_PAGE_SIZE);
    }
    return HAL_CRC_Accumulate(&hcrc, (uint32_t *)(const void *)page512, BOOT_OTA_PAGE_SIZE);
}

/* 从外部 SPI 槽位按偏移流式读入并累加 CRC（用于整包下载完成后的 payload 校验）。 */
static uint32_t paged_crc32_hw_stream_spi(uint8_t spi_slot, uint32_t spi_off, uint32_t len, uint8_t *scratch_512)
{
    if (len == 0U || scratch_512 == NULL) {
        return 0U;
    }

    __HAL_CRC_DR_RESET(&hcrc);

    uint32_t pos = 0U; // 已处理字节数
    while (pos < len) {
        uint32_t n = len - pos;
        if (n > (uint32_t)BOOT_OTA_PAGE_SIZE) {
            n = (uint32_t)BOOT_OTA_PAGE_SIZE;
        }
        if (!ExtOtaStorage_Read(&hflash, spi_slot, spi_off + pos, scratch_512, n)) {
            return 0U;
        }

        uintptr_t a = (uintptr_t)(const void *)scratch_512;
        if ((a & 3U) != 0U || (n & 3U) != 0U) {
            uint32_t tmp[BOOT_OTA_PAGE_SIZE / 4U];
            memset(tmp, 0, sizeof(tmp));
            memcpy(tmp, scratch_512, n);
            (void)HAL_CRC_Accumulate(&hcrc, tmp, n);
        } else {
            (void)HAL_CRC_Accumulate(&hcrc, (uint32_t *)(const void *)scratch_512, n);
        }

        pos += n;
    }

    return hcrc.Instance->DR;
}

/* 校验 UART 侧 paged 头魔数、版本与 bin_len 范围；主机填的 slot 字段被忽略，目标槽由 meta 游标决定。 */
static bool paged_hdr_valid(const ota_paged_hdr_t *h)
{
    if (h->magic != OTA_PAGED_HDR_MAGIC) {
        return false;
    }
    if (h->version != OTA_PAGED_HDR_VERSION) {
        return false;
    }
    /* Host wire field h->slot is ignored for SPI destination (see boot_meta.ext_ota_staging_cursor). */
    if (h->bin_len == 0U) {
        return false;
    }
    if (h->bin_len < OTA_IMAGE_HEADER_SIZE) {
        return false;
    }
    if (h->bin_len > EXT_OTA_SLOT_SIZE) {
        return false;
    }
    return true;
}

/* 打印外部槽内镜像头尾若干字节（仅 BOOT_LOG_VERBOSE）。 */
static void paged_log_ext_verify(uint8_t ext_slot, uint32_t bin_len)
{
#if !BOOT_LOG_VERBOSE
    (void)ext_slot;
    (void)bin_len;
#else
    uint8_t head[8];
    uint8_t tail[8];
    char line[96];

    if (bin_len == 0U) {
        return;
    }
    (void)memset(head, 0, sizeof(head));
    (void)memset(tail, 0, sizeof(tail));

    uint32_t nhead = (bin_len < 8U) ? bin_len : 8U;
    if (!ExtOtaStorage_Read(&hflash, ext_slot, 0U, head, nhead)) {
        boot_log("[ext_ota] verify: read head FAIL\r\n");
        return;
    }
    {
        size_t pos = 0U;
        int n = snprintf(line + pos, sizeof(line) - pos, "[ext_ota] verify: head@0 (%lu B) ", (unsigned long)nhead);
        if (n > 0) {
            pos += (size_t)n;
        }
        for (uint32_t i = 0U; i < nhead && pos + 3U < sizeof(line); i++) {
            n = snprintf(line + pos, sizeof(line) - pos, "%02X", (unsigned)head[i]);
            if (n > 0) {
                pos += (size_t)n;
            }
        }
        (void)snprintf(line + pos, sizeof(line) - pos, "\r\n");
        boot_log("%s", line);
    }

    if (bin_len > 8U) {
        uint32_t off = bin_len - 8U;
        if (!ExtOtaStorage_Read(&hflash, ext_slot, off, tail, 8U)) {
            boot_log("[ext_ota] verify: read tail FAIL\r\n");
            return;
        }
        (void)snprintf(line, sizeof(line),
                       "[ext_ota] verify: tail@%lu %02X%02X%02X%02X %02X%02X%02X%02X\r\n", (unsigned long)off,
                       (unsigned)tail[0], (unsigned)tail[1], (unsigned)tail[2], (unsigned)tail[3],
                       (unsigned)tail[4], (unsigned)tail[5], (unsigned)tail[6], (unsigned)tail[7]);
        boot_log("%s", line);
    }
#endif
}

/* 在完整 paged 头已合法后：擦除目标 SPI 槽、ACK、逐页收 UART+CRC、写外部 Flash、END、可选整包 CRC，并提交 meta。 */
static download_result_t paged_run_programming_session(const ota_paged_hdr_t *hdr, uint8_t *page_buf,
                                                       uint8_t *slot_out)
{
    /* APP milestone A/B: keep it simple — always stage into slot0. */
    uint8_t ext_slot = 0U;

    uint32_t abs0 = ext_ota_slot_base(ext_slot);

    if (!ExtOtaStorage_SlotValid(ext_slot)) {
        boot_log("[paged->ext] bad SPI slot %u\r\n", (unsigned)ext_slot);
        BOOT_ERR(0x04, 0x04, "SPI slot invalid=%u\r\n", (unsigned)ext_slot);
        paged_tx_u8(OTA_PAGED_NACK);
        return DOWNLOAD_ERR_PAGED_HEADER;
    }

    uint32_t crc_ok = 0U; // 页级 CRC 匹配次数
    uint32_t crc_bad = 0U; // 页级 CRC 不匹配次数
    uint32_t crc_retx = 0U; // 因 CRC 失败触发的重传次数
    uint32_t first_bad_page = 0U; // 首次失败页号（1 基），0 表示无
    uint32_t first_bad_wire = 0U;
    uint32_t first_bad_calc = 0U;

    ota_image_header_t ota_hdr;
    memset(&ota_hdr, 0, sizeof(ota_hdr));
    bool ota_hdr_ok = false; // 是否已从首页解析出合法 OTA 头

    uint32_t n_pages = (hdr->bin_len + (uint32_t)BOOT_OTA_PAGE_SIZE - 1U) / (uint32_t)BOOT_OTA_PAGE_SIZE;

    boot_log("[paged] SPI slot %u erase %lu B, %lu pages\r\n", (unsigned)ext_slot,
             (unsigned long)hdr->bin_len, (unsigned long)n_pages);
    boot_log_v("[paged->ext] hdr host_slot=%u (ignored) dest_ext=%u abs=0x%08lX bin_len=%lu pages=%lu\r\n",
               (unsigned)hdr->slot, (unsigned)ext_slot, (unsigned long)abs0, (unsigned long)hdr->bin_len,
               (unsigned long)n_pages);
    boot_log_v("[paged->ext] erasing SPI NOR slot %u (%lu B)...\r\n", (unsigned)ext_slot,
               (unsigned long)EXT_OTA_SLOT_SIZE);
    uint32_t t_erase0 = HAL_GetTick();

    if (!ExtOtaStorage_EraseSlot(&hflash, ext_slot)) {
        boot_log("[paged->ext] EraseSlot FAIL\r\n");
        BOOT_ERR(0x04, 0x03, "SPI erase slot%u FAIL\r\n", (unsigned)ext_slot);
        paged_tx_u8(OTA_PAGED_NACK);
        return DOWNLOAD_ERR_OTA_FLASH_FAILED;
    }
    boot_log("[paged->ext] erase done dt=%lu ms\r\n", (unsigned long)(HAL_GetTick() - t_erase0));

    boot_log_v("[paged->ext] programming to external flash (full .ota: OTA magic @ SPI+0)...\r\n");

    paged_tx_u8(OTA_PAGED_ACK);

    for (uint32_t i = 0U; i < n_pages; i++) {
        bool page_ok = false;
        for (uint32_t attempt = 0U; attempt < 10U; attempt++) {
            if (HAL_UART_Receive(&huart3, page_buf, (uint16_t)BOOT_OTA_PAGE_SIZE, (uint32_t)BOOT_PAGED_CHUNK_TIMEOUT_MS)
                != HAL_OK) {
                boot_log("[paged] page %lu recv timeout/fail\r\n", (unsigned long)(i + 1U));
                BOOT_ERR(0x02, 0x03, "page recv timeout page=%lu\r\n", (unsigned long)(i + 1U));
                paged_tx_u8(OTA_PAGED_NACK);
                return DOWNLOAD_ERR_PAGED_PAGE;
            }

            uint8_t crc_le4[4];
            if (HAL_UART_Receive(&huart3, crc_le4, 4U, (uint32_t)BOOT_PAGED_CHUNK_TIMEOUT_MS) != HAL_OK) {
                boot_log("[paged] page %lu CRC recv timeout/fail\r\n", (unsigned long)(i + 1U));
                BOOT_ERR(0x02, 0x04, "page crc timeout page=%lu\r\n", (unsigned long)(i + 1U));
                paged_tx_u8(OTA_PAGED_NACK);
                return DOWNLOAD_ERR_PAGED_PAGE;
            }

            uint32_t crc_wire = paged_le32(crc_le4);
            uint32_t crc_calc = paged_crc32_hw_512(page_buf);
            if (crc_wire != crc_calc) {
                crc_bad++;
                if (first_bad_page == 0U) {
                    first_bad_page = i + 1U;
                    first_bad_wire = crc_wire;
                    first_bad_calc = crc_calc;
                }
                crc_retx++;
                boot_log_v("[paged] CRC mismatch page %lu try %lu/10: wire=0x%08lX calc=0x%08lX -> NACK\r\n",
                           (unsigned long)(i + 1U), (unsigned long)(attempt + 1U), (unsigned long)crc_wire,
                           (unsigned long)crc_calc);
                BOOT_ERR(0x02, 0x07, "frame crc mismatch page=%lu try=%lu wire=0x%08lX calc=0x%08lX\r\n",
                         (unsigned long)(i + 1U), (unsigned long)(attempt + 1U), (unsigned long)crc_wire,
                         (unsigned long)crc_calc);
                paged_tx_u8(OTA_PAGED_NACK);
                continue; /* host should resend same page */
            }

            crc_ok++;
            page_ok = true;
            break;
        }

        if (!page_ok) {
            boot_log("[paged] CRC retry limit reached page %lu (10) -> FAIL\r\n", (unsigned long)(i + 1U));
            BOOT_ERR(0x02, 0x07, "retry exhausted page=%lu\r\n", (unsigned long)(i + 1U));
            return DOWNLOAD_ERR_PAGED_PAGE;
        }

        if (i == 0U) {
            uint32_t mg = (uint32_t)page_buf[0] | ((uint32_t)page_buf[1] << 8U) | ((uint32_t)page_buf[2] << 16U)
                          | ((uint32_t)page_buf[3] << 24U);
            if (mg != OTA_IMAGE_MAGIC) {
                boot_log("[paged->ext] first page must start with OTA_IMAGE_MAGIC (full .ota from pack_ota.py)\r\n");
                BOOT_ERR(0x03, 0x01, "OTA magic mismatch on first page\r\n");
                paged_tx_u8(OTA_PAGED_NACK);
                return DOWNLOAD_ERR_PAGED_PAGE;
            }

            if (hdr->bin_len < OTA_IMAGE_HEADER_SIZE) {
                boot_log("[paged->ext] bin_len %lu < OTA header %u\r\n", (unsigned long)hdr->bin_len,
                         (unsigned)OTA_IMAGE_HEADER_SIZE);
                paged_tx_u8(OTA_PAGED_NACK);
                return DOWNLOAD_ERR_PAGED_PAGE;
            }

            memcpy(&ota_hdr, page_buf, OTA_IMAGE_HEADER_SIZE);
            if (ota_hdr.hdr_version != OTA_IMAGE_HEADER_VERSION || ota_hdr.target_slot != 0U) {
                boot_log("[paged->ext] bad OTA header (ver/slot)\r\n");
                BOOT_ERR(0x03, 0x02, "OTA header ver/slot invalid\r\n");
                paged_tx_u8(OTA_PAGED_NACK);
                return DOWNLOAD_ERR_PAGED_PAGE;
            }
            if (ota_hdr.payload_size == 0U || (OTA_IMAGE_HEADER_SIZE + ota_hdr.payload_size) > hdr->bin_len) {
                boot_log("[paged->ext] bad OTA payload_size vs bin_len\r\n");
                paged_tx_u8(OTA_PAGED_NACK);
                return DOWNLOAD_ERR_PAGED_PAGE;
            }
            ota_hdr_ok = true;
        }

        uint32_t offset = i * (uint32_t)BOOT_OTA_PAGE_SIZE;
        uint32_t chunk = hdr->bin_len - offset;
        if (chunk > (uint32_t)BOOT_OTA_PAGE_SIZE) {
            chunk = (uint32_t)BOOT_OTA_PAGE_SIZE;
        }

        if (!ExtOtaStorage_Write(&hflash, ext_slot, offset, page_buf, chunk)) {
            boot_log("[paged->ext] write FAIL page %lu off=%lu\r\n", (unsigned long)(i + 1U),
                     (unsigned long)offset);
            BOOT_ERR(0x04, 0x02, "SPI write FAIL slot%u off=%lu\r\n", (unsigned)ext_slot, (unsigned long)offset);
            paged_tx_u8(OTA_PAGED_NACK);
            return DOWNLOAD_ERR_OTA_FLASH_FAILED;
        }

        paged_tx_u8(OTA_PAGED_ACK);
        boot_log_v("[paged->ext] page %lu/%lu -> ext off=%lu (%lu B)\r\n", (unsigned long)(i + 1U),
                     (unsigned long)n_pages, (unsigned long)offset, (unsigned long)chunk);
    }

    boot_log_v("[paged->ext] program done; readback check\r\n");
    paged_log_ext_verify(ext_slot, hdr->bin_len);

    uint8_t endb = 0U;
    if (HAL_UART_Receive(&huart3, &endb, 1U, (uint32_t)BOOT_PAGED_CHUNK_TIMEOUT_MS) != HAL_OK) {
        boot_log("[paged] END byte timeout\r\n");
        BOOT_ERR(0x02, 0x05, "END timeout\r\n");
        paged_tx_u8(OTA_PAGED_NACK);
        return DOWNLOAD_ERR_PAGED_END;
    }
    if (endb != OTA_PAGED_CMD_END) {
        boot_log("[paged] bad END 0x%02X\r\n", (unsigned)endb);
        BOOT_ERR(0x02, 0x06, "bad END 0x%02X\r\n", (unsigned)endb);
        paged_tx_u8(OTA_PAGED_NACK);
        return DOWNLOAD_ERR_PAGED_END;
    }

    /* Whole-image CRC verify (payload CRC from OTA header), if enabled by flags. */
    if (ota_hdr_ok && (ota_hdr.flags & 1U) != 0U) {
        uint32_t len = ota_hdr.payload_size;
        uint32_t c = paged_crc32_hw_stream_spi(ext_slot, OTA_IMAGE_HEADER_SIZE, len, page_buf);
        if (c == 0U && ota_hdr.payload_crc32 != 0U) {
            boot_log("[paged] ext_crc: calc FAIL (SPI read)\r\n");
            BOOT_ERR(0x04, 0x01, "SPI read fail during ext_crc\r\n");
            paged_tx_u8(OTA_PAGED_NACK);
            return DOWNLOAD_ERR_OTA_FLASH_FAILED;
        }
        if (c != ota_hdr.payload_crc32) {
            boot_log("[paged] ext_crc: MISMATCH calc=0x%08lX hdr=0x%08lX -> NACK END\r\n", (unsigned long)c,
                     (unsigned long)ota_hdr.payload_crc32);
            BOOT_ERR(0x03, 0x06, "payload CRC mismatch calc=0x%08lX hdr=0x%08lX\r\n", (unsigned long)c,
                     (unsigned long)ota_hdr.payload_crc32);
            paged_tx_u8(OTA_PAGED_NACK);
            return DOWNLOAD_ERR_OTA_FLASH_FAILED;
        }
        boot_log("[paged] ext_crc OK 0x%08lX (%lu B payload)\r\n", (unsigned long)c, (unsigned long)len);
    } else {
        boot_log_v("[paged] ext_crc: skipped (OTA flag off)\r\n");
    }

    paged_tx_u8(OTA_PAGED_ACK);
    boot_log("[paged] wire pages ok=%lu bad=%lu retx=%lu\r\n", (unsigned long)crc_ok, (unsigned long)crc_bad,
             (unsigned long)crc_retx);
    if (first_bad_page != 0U) {
        boot_log("[paged] first bad page %lu wire=0x%08lX calc=0x%08lX\r\n", (unsigned long)first_bad_page,
                 (unsigned long)first_bad_wire, (unsigned long)first_bad_calc);
    }
    *slot_out = ext_slot;

    /* Milestone E will add: set meta PENDING + reset into bootloader for install. */

    boot_log("[paged] END ok -> staged SPI%u\r\n", (unsigned)ext_slot);
    return DOWNLOAD_OK;
}

/* 主机已先发 4 字节 paged 魔数前缀：再收齐剩余头字段，进入编程会话。 */
download_result_t download_paged_receive_after_magic_prefix(const uint8_t magic_le4[4], uint8_t *page_buf,
                                                            uint8_t *slot_out)
{
    if (magic_le4 == NULL || page_buf == NULL || slot_out == NULL) {
        return DOWNLOAD_ERR_INVALID_ARG;
    }

    ota_paged_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    memcpy(&hdr.magic, magic_le4, 4U);

    /* 主机在魔数后应稍延时再发剩余 12B，使本函数先进入 Receive；若 16B 突发过早且本端尚未 Receive，
     * G4 UART 接收 FIFO/DR 可能溢出（尤其单字节深度或高波特率时）。 */
    if (HAL_UART_Receive(&huart3, (uint8_t *)&hdr + 4U, (uint16_t)(sizeof(hdr) - 4U),
                         (uint32_t)BOOT_PAGED_CHUNK_TIMEOUT_MS)
        != HAL_OK) {
        boot_log("[paged] header tail (12 B) timeout\r\n");
        paged_tx_u8(OTA_PAGED_NACK);
        return DOWNLOAD_ERR_PAGED_HEADER;
    }

    if (!paged_hdr_valid(&hdr)) {
        boot_log("[paged] bad header (magic/ver/slot/len; max %lu B on SPI)\r\n",
                 (unsigned long)EXT_OTA_SLOT_SIZE);
        paged_tx_u8(OTA_PAGED_NACK);
        return DOWNLOAD_ERR_PAGED_HEADER;
    }

    return paged_run_programming_session(&hdr, page_buf, slot_out);
}

/* 从 UART 收完整 16B paged 头后擦写外部 SPI 并完成 staging meta。 */
download_result_t download_paged_receive_and_program(uint8_t *page_buf, uint8_t *slot_out)
{
    if (page_buf == NULL || slot_out == NULL) {
        return DOWNLOAD_ERR_INVALID_ARG;
    }

    ota_paged_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));

    boot_log_v("[paged] wait header (%u B)...\r\n", (unsigned)sizeof(hdr));
    HAL_Delay(20);

    if (HAL_UART_Receive(&huart3, (uint8_t *)&hdr, (uint16_t)sizeof(hdr), (uint32_t)BOOT_PAGED_CHUNK_TIMEOUT_MS)
        != HAL_OK) {
        boot_log("[paged] header timeout\r\n");
        paged_tx_u8(OTA_PAGED_NACK);
        return DOWNLOAD_ERR_PAGED_HEADER;
    }
    boot_log("[paged] header rx ok: magic=0x%08lX ver=%u bin_len=%lu host_slot=%u\r\n",
             (unsigned long)hdr.magic, (unsigned)hdr.version, (unsigned long)hdr.bin_len, (unsigned)hdr.slot);

    if (!paged_hdr_valid(&hdr)) {
        boot_log("[paged] bad header (magic/ver/slot/len; max %lu B on SPI)\r\n",
                 (unsigned long)EXT_OTA_SLOT_SIZE);
        paged_tx_u8(OTA_PAGED_NACK);
        return DOWNLOAD_ERR_PAGED_HEADER;
    }

    return paged_run_programming_session(&hdr, page_buf, slot_out);
}
