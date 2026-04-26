/*
 * ota_paged_service.c — non-blocking paged UART OTA to external flash slot0.
 *
 * Wire protocol: 16B ota_paged_hdr_t, then N*(512B page + 4B CRC32), then 1B END (0xE5).
 * First ACK is sent after erase completes; then ACK each page, and ACK END.
 */
#include "ota_paged_service.h"

#include "paged_download.h" /* ota_paged_hdr_t + constants */
#include "ota_image.h"      /* OTA_IMAGE_MAGIC, header size */
#include "ext_ota_storage.h"
#include "ext_ota_layout.h"
#include "ota_stage_service.h"
#include "uart_log.h"
#include "uart_out.h"
#include "crc.h"
#include "w25qxx.h"
#include "usart.h"
#include "stm32g4xx_hal.h"
#include "cmsis_os.h"

#include <string.h>

#define OTA_LOG(...) LOGI(__VA_ARGS__)

#define OTA_PAGE_SIZE      (512U)
#define OTA_PAGE_CRC_SIZE  (4U)
#define OTA_W25_SECTOR_SZ  (4096U)

#define OTA_RX_TIMEOUT_MS  (60000U)

static ota_paged_state_t s_state = OTA_PAGED_IDLE;

static ota_paged_hdr_t s_hdr;
static uint8_t s_hdr_rx[sizeof(ota_paged_hdr_t)];
static uint32_t s_hdr_rx_n;

static uint8_t s_page_buf[OTA_PAGE_SIZE];
static uint32_t s_page_rx_n;
static uint8_t s_crc_rx[OTA_PAGE_CRC_SIZE];
static uint32_t s_crc_rx_n;

static uint32_t s_total_len;
static uint32_t s_pages_total;
static uint32_t s_page_idx;
static uint32_t s_bytes_written;

static ota_stage_plan_t s_stage;

static uint32_t s_erase_sector_total;
static uint32_t s_erase_sector_idx;
static uint32_t s_erase_t0;

static uint32_t s_last_rx_tick;

/* OTA UART TX mutex: only protects protocol bytes (ACK/NACK). */
osMutexDef(ota_uart_tx_mutex);
static osMutexId s_ota_uart_tx_mutex;

static void tx_lock(void)
{
    if (osKernelRunning() == 0) {
        return;
    }
    if (s_ota_uart_tx_mutex == NULL) {
        s_ota_uart_tx_mutex = osMutexCreate(osMutex(ota_uart_tx_mutex));
    }
    if (s_ota_uart_tx_mutex != NULL) {
        (void)osMutexWait(s_ota_uart_tx_mutex, 50U);
    }
}

static void tx_unlock(void)
{
    if (s_ota_uart_tx_mutex != NULL) {
        (void)osMutexRelease(s_ota_uart_tx_mutex);
    }
}

static void tx_u8(uint8_t b)
{
    tx_lock();
    uart_out_proto_write(&b, 1U, 1000U);
    tx_unlock();
}

static uint32_t le32(const uint8_t b[4])
{
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8U) | ((uint32_t)b[2] << 16U) | ((uint32_t)b[3] << 24U);
}

static uint32_t crc32_hw_512(const uint8_t *page512)
{
    __HAL_CRC_DR_RESET(&hcrc);
    uintptr_t a = (uintptr_t)(const void *)page512;
    if ((a & 3U) != 0U) {
        uint32_t tmp[OTA_PAGE_SIZE / 4U];
        memcpy(tmp, page512, OTA_PAGE_SIZE);
        return HAL_CRC_Accumulate(&hcrc, tmp, OTA_PAGE_SIZE);
    }
    return HAL_CRC_Accumulate(&hcrc, (uint32_t *)(const void *)page512, OTA_PAGE_SIZE);
}

static bool hdr_valid(const ota_paged_hdr_t *h)
{
    if (h->magic != OTA_PAGED_HDR_MAGIC) return false;
    if (h->version != OTA_PAGED_HDR_VERSION) return false;
    if (h->bin_len < OTA_IMAGE_HEADER_SIZE) return false;
    if (h->bin_len > EXT_OTA_SLOT_SIZE) return false;
    return true;
}

static void reset_rx_accumulators(void)
{
    s_hdr_rx_n = 0U;
    s_page_rx_n = 0U;
    s_crc_rx_n = 0U;
}

void ota_paged_service_begin(void)
{
    memset(&s_hdr, 0, sizeof(s_hdr));
    memset(s_hdr_rx, 0, sizeof(s_hdr_rx));
    reset_rx_accumulators();

    memset(&s_stage, 0, sizeof(s_stage));

    s_total_len = 0U;
    s_pages_total = 0U;
    s_page_idx = 0U;
    s_bytes_written = 0U;

    s_erase_sector_total = 0U;
    s_erase_sector_idx = 0U;
    s_erase_t0 = 0U;

    s_last_rx_tick = HAL_GetTick();

    s_state = OTA_PAGED_WAIT_HDR;
    OTA_LOG("[app_ota] paged: begin -> WAIT_HDR (need %u B)\r\n", (unsigned)sizeof(ota_paged_hdr_t));
    /* Host tool (ota_upgrade.py --auto) expects the bootloader-style probe line containing:
     * - "[paged] wait header"
     * - "wait for image size"
     * and a trailing "\r\n" to mark the line as complete. */
    OTA_LOG("[paged] wait header - wait for image size (4-byte probe: paged magic or LE total len)...\r\n");
}

void ota_paged_service_abort(const char *reason)
{
    OTA_LOG("[app_ota] paged: ABORT state=%u reason=%s\r\n", (unsigned)s_state, (reason != NULL) ? reason : "?");
    s_state = OTA_PAGED_FAIL;
}

bool ota_paged_service_is_active(void)
{
    return (s_state != OTA_PAGED_IDLE && s_state != OTA_PAGED_DONE && s_state != OTA_PAGED_FAIL);
}

ota_paged_state_t ota_paged_service_state(void)
{
    return s_state;
}

void ota_paged_service_feed_byte(uint8_t b)
{
    s_last_rx_tick = HAL_GetTick();

    switch (s_state) {
    case OTA_PAGED_WAIT_HDR:
        /* Robustness: ENTER_OTA is line-based and may leave '\r'/'\n' in the RX stream.
         * Ignore any leading CR/LF before the 16B paged header starts. */
        if (s_hdr_rx_n == 0U && (b == (uint8_t)'\r' || b == (uint8_t)'\n')) {
            OTA_LOG("[app_ota] paged: drop leading 0x%02X before hdr\r\n", (unsigned)b);
            return;
        }
        if (s_hdr_rx_n < 4U) {
            OTA_LOG("[app_ota] paged: hdr byte%lu = 0x%02X\r\n", (unsigned long)s_hdr_rx_n, (unsigned)b);
        }
        if (s_hdr_rx_n < sizeof(s_hdr_rx)) {
            s_hdr_rx[s_hdr_rx_n++] = b;
        }
        if (s_hdr_rx_n == sizeof(s_hdr_rx)) {
            memcpy(&s_hdr, s_hdr_rx, sizeof(s_hdr));
            OTA_LOG("[app_ota] paged: hdr rx ok magic=0x%08lX ver=%u len=%lu host_slot=%u\r\n",
                    (unsigned long)s_hdr.magic, (unsigned)s_hdr.version, (unsigned long)s_hdr.bin_len,
                    (unsigned)s_hdr.slot);
            if (!hdr_valid(&s_hdr)) {
                OTA_LOG("[app_ota] paged: bad hdr -> NACK (raw16=%02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X)\r\n",
                        (unsigned)s_hdr_rx[0], (unsigned)s_hdr_rx[1], (unsigned)s_hdr_rx[2], (unsigned)s_hdr_rx[3],
                        (unsigned)s_hdr_rx[4], (unsigned)s_hdr_rx[5], (unsigned)s_hdr_rx[6], (unsigned)s_hdr_rx[7],
                        (unsigned)s_hdr_rx[8], (unsigned)s_hdr_rx[9], (unsigned)s_hdr_rx[10], (unsigned)s_hdr_rx[11],
                        (unsigned)s_hdr_rx[12], (unsigned)s_hdr_rx[13], (unsigned)s_hdr_rx[14], (unsigned)s_hdr_rx[15]);
                tx_u8(OTA_PAGED_NACK);
                s_state = OTA_PAGED_FAIL;
                return;
            }

            s_total_len = s_hdr.bin_len;
            s_pages_total = (s_total_len + OTA_PAGE_SIZE - 1U) / OTA_PAGE_SIZE;
            s_page_idx = 0U;
            s_bytes_written = 0U;

            if (!ota_stage_service_begin(s_total_len, &s_stage)) {
                OTA_LOG("[app_ota] paged: stage begin FAIL -> NACK\r\n");
                tx_u8(OTA_PAGED_NACK);
                s_state = OTA_PAGED_FAIL;
                return;
            }

            /* Erase only needed sectors for bin_len. */
            s_erase_sector_total = (s_total_len + OTA_W25_SECTOR_SZ - 1U) / OTA_W25_SECTOR_SZ;
            s_erase_sector_idx = 0U;
            s_erase_t0 = HAL_GetTick();
            OTA_LOG("[app_ota] paged: ERASE slot%u sectors=%lu (len=%lu)\r\n", (unsigned)s_stage.slot,
                    (unsigned long)s_erase_sector_total, (unsigned long)s_total_len);
            s_state = OTA_PAGED_ERASE;
        }
        break;

    case OTA_PAGED_WAIT_PAGE:
        if (s_page_rx_n < OTA_PAGE_SIZE) {
            s_page_buf[s_page_rx_n++] = b;
        }
        if (s_page_rx_n == OTA_PAGE_SIZE) {
            OTA_LOG("[app_ota] paged: page_data full (page=%lu)\r\n", (unsigned long)(s_page_idx + 1U));
            s_crc_rx_n = 0U;
            s_state = OTA_PAGED_WAIT_PAGE_CRC;
        }
        break;

    case OTA_PAGED_WAIT_PAGE_CRC:
        if (s_crc_rx_n < OTA_PAGE_CRC_SIZE) {
            s_crc_rx[s_crc_rx_n++] = b;
            if (s_crc_rx_n == OTA_PAGE_CRC_SIZE) {
                OTA_LOG("[app_ota] paged: page_crc full (page=%lu)\r\n", (unsigned long)(s_page_idx + 1U));
            }
        }
        /* CRC will be checked + written from poll() to keep feed_byte lightweight. */
        break;

    case OTA_PAGED_WAIT_END:
        if (b != OTA_PAGED_CMD_END) {
            OTA_LOG("[app_ota] paged: bad END=0x%02X -> NACK\r\n", (unsigned)b);
            tx_u8(OTA_PAGED_NACK);
            s_state = OTA_PAGED_FAIL;
            return;
        }
        OTA_LOG("[app_ota] paged: END ok -> ACK\r\n");
        tx_u8(OTA_PAGED_ACK);
        s_state = OTA_PAGED_DONE;
        break;

    default:
        /* ignore bytes in other states */
        break;
    }
}

void ota_paged_service_poll(void)
{
    uint32_t now = HAL_GetTick();

    if (s_state == OTA_PAGED_DONE) {
        /* Stage is complete: hand over to bootloader by setting meta PENDING and resetting. */
        ota_stage_service_finish_and_reset(&s_stage);
        return;
    }

    if (ota_paged_service_is_active()) {
        if ((now - s_last_rx_tick) > OTA_RX_TIMEOUT_MS) {
            ota_paged_service_abort("rx timeout");
            return;
        }
    }

    switch (s_state) {
    case OTA_PAGED_ERASE: {
        if (s_erase_sector_idx >= s_erase_sector_total) {
            uint32_t dt = HAL_GetTick() - s_erase_t0;
            OTA_LOG("[app_ota] paged: erase done dt=%lu ms -> first ACK\r\n", (unsigned long)dt);
            tx_u8(OTA_PAGED_ACK);
            s_page_rx_n = 0U;
            s_state = OTA_PAGED_WAIT_PAGE;
            return;
        }

        /* Erase one sector per poll to keep system responsive. */
        uint32_t base = ext_ota_slot_base(s_stage.slot);
        uint32_t abs = base + s_erase_sector_idx * OTA_W25_SECTOR_SZ;
        uint32_t sec = abs / OTA_W25_SECTOR_SZ;
        W25QXX_Erase_Sector(&hflash, sec);
        s_erase_sector_idx++;

        if ((s_erase_sector_idx % 16U) == 0U || s_erase_sector_idx == s_erase_sector_total) {
            OTA_LOG("[app_ota] paged: erase %lu/%lu\r\n", (unsigned long)s_erase_sector_idx,
                    (unsigned long)s_erase_sector_total);
        }
        break;
    }

    case OTA_PAGED_WAIT_PAGE_CRC: {
        if (s_crc_rx_n < OTA_PAGE_CRC_SIZE) {
            return;
        }

        uint32_t crc_wire = le32(s_crc_rx);
        uint32_t crc_calc = crc32_hw_512(s_page_buf);
        OTA_LOG("[app_ota] paged: page%lu CRC wire=0x%08lX calc=0x%08lX\r\n",
                (unsigned long)(s_page_idx + 1U), (unsigned long)crc_wire, (unsigned long)crc_calc);
        if (crc_wire != crc_calc) {
            OTA_LOG("[app_ota] paged: page%lu CRC mismatch wire=0x%08lX calc=0x%08lX -> NACK\r\n",
                    (unsigned long)(s_page_idx + 1U), (unsigned long)crc_wire, (unsigned long)crc_calc);
            tx_u8(OTA_PAGED_NACK);
            /* Re-receive same page. */
            s_page_rx_n = 0U;
            s_crc_rx_n = 0U;
            s_state = OTA_PAGED_WAIT_PAGE;
            return;
        }

        uint32_t off = s_page_idx * OTA_PAGE_SIZE;
        uint32_t left = (s_total_len > off) ? (s_total_len - off) : 0U;
        uint32_t chunk = (left > OTA_PAGE_SIZE) ? OTA_PAGE_SIZE : left;
        if (chunk == 0U) {
            ota_paged_service_abort("page beyond len");
            return;
        }

        uint32_t t_w0 = HAL_GetTick();
        OTA_LOG("[app_ota] paged: write begin page=%lu off=%lu len=%lu (fast-erased)\r\n",
                (unsigned long)(s_page_idx + 1U), (unsigned long)off, (unsigned long)chunk);
        if (!ota_stage_service_write(&s_stage, off, s_page_buf, chunk)) {
            OTA_LOG("[app_ota] paged: ext write FAIL page%lu off=%lu -> NACK\r\n",
                    (unsigned long)(s_page_idx + 1U), (unsigned long)off);
            tx_u8(OTA_PAGED_NACK);
            s_state = OTA_PAGED_FAIL;
            return;
        }
        OTA_LOG("[app_ota] paged: write done page=%lu dt=%lu ms\r\n",
                (unsigned long)(s_page_idx + 1U), (unsigned long)(HAL_GetTick() - t_w0));

        s_bytes_written += chunk;
        tx_u8(OTA_PAGED_ACK);
        OTA_LOG("[app_ota] paged: page%lu -> ACK\r\n", (unsigned long)(s_page_idx + 1U));

        if ((s_page_idx % 8U) == 0U || (s_page_idx + 1U) == s_pages_total) {
            OTA_LOG("[app_ota] paged: page %lu/%lu ACK (wrote %lu/%lu)\r\n",
                    (unsigned long)(s_page_idx + 1U), (unsigned long)s_pages_total,
                    (unsigned long)s_bytes_written, (unsigned long)s_total_len);
        }

        s_page_idx++;
        s_page_rx_n = 0U;
        s_crc_rx_n = 0U;

        if (s_page_idx >= s_pages_total) {
            OTA_LOG("[app_ota] paged: all pages rx -> WAIT_END\r\n");
            s_state = OTA_PAGED_WAIT_END;
            return;
        }

        s_state = OTA_PAGED_WAIT_PAGE;
        break;
    }

    default:
        break;
    }
}

