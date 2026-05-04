/*
 * od_ext_registry.c
 *
 * OD extension registry for CANopenNode v4 (OD_extension_init()).
 *
 * CANopen OTA (0x2002 file size, 0x2003 CRC, 0x2000 cmd, 0x2010 payload):
 *   - Receive segmented writes on 0x2010; queue blocks for external SPI staging.
 *   - ota_stage_erase_poll + ota_stage_service_write run from od_ext_registry_ota_flash_poll()
 *     (OTA task), not inside OD callbacks.
 *   - Commit (0x2000=2) drains the queue synchronously then ota_stage_service_finish_and_reset().
 *
 * 0x2001 OTA_Status (uint8):
 *   0 = idle / aborted
 *   1 = receiving payload (0x2010 allowed; staging sectors fully erased)
 *   2 = commit OK
 *   3 = failed
 *   4 = erasing staging — host must not write payload (0x2010 nor FD OTA frames) until status becomes 1.
 *
 * Host-visible OTA_LastError (0x2006): 0xE029 = staging erase failed; 0xE02C = mixed SDO / FD data plane.
 * Chunk gate (0x2005 bit2, phase 2): stream is split into logical chunks of 0x2004 bytes; after each chunk the host
 * must write 0x200A:01 (ChunkIndex 1-based) then 0x200A:02 (CRC32). Per-chunk CRC matches PC _crc32_stm32_hw(slice),
 * same poly/init as full-file 0x2003 (bitwise, not HW word padding).
 *   0xE030 = chunk CRC mismatch; 0xE031 = chunk index mismatch; 0xE032 = unexpected 0x200A (no pending chunk);
 *   0xE033 = payload while chunk ACK pending; 0xE034 = commit while chunk ACK/slack pending.
 *   0xE036 = same logical chunk: wrong 0x200A:02 CRC exceeded max retries (currently 10) — payloads blocked until
 *            SDO expedited download 0x2000 cmd=3 (abort) clears pipeline.
 * Model A (phase 3): SPI queue is fed only after 0x200A validates the completed logical chunk
 * (see s_spi_defer_chunk flushed from od200a_write).
 *   0xE035 = OTA OD block crosses logical-chunk boundary (host must send block size ≤ 0x2004 when Caps bit2 on).
 */

#include "od_ext_registry.h"

#include "can_config.h"
#include "OD_for_402_20260504.h"
#include "can_driver_log.h"
#include "crc.h"
#include "ota_flash_trace.h"
#include "ota_paged_service.h"
#include "ota_stage_erase.h"
#include "ota_stage_service.h"

#include "FreeRTOS.h"
#include "semphr.h"

#include <string.h>

/*
 * Control experiment A2 (deadlock isolation):
 *   1 — poll() does NOT erase SPI or dequeue/write blocks; cmd=1 still arms session.
 *   Set to 0 for production CAN OTA.
 */
#ifndef OD_EXT_REGISTRY_CTRL_A2_NO_FLASH_POLL
#define OD_EXT_REGISTRY_CTRL_A2_NO_FLASH_POLL 0
#endif

#ifndef OD_EXT_REGISTRY_LOG_OTA_UART
#define OD_EXT_REGISTRY_LOG_OTA_UART 1
#endif
#ifndef OD_EXT_REGISTRY_PROGRESS_LOG_STEP
#define OD_EXT_REGISTRY_PROGRESS_LOG_STEP 16384U
#endif

#ifndef OD_EXT_REGISTRY_CO_OTA_DEADLOCK_DIAG
#define OD_EXT_REGISTRY_CO_OTA_DEADLOCK_DIAG 1
#endif
#ifndef OD_EXT_REGISTRY_CO_OTA_DIAG_POLL_MS
#define OD_EXT_REGISTRY_CO_OTA_DIAG_POLL_MS 250U
#endif
#ifndef OD_EXT_REGISTRY_CO_OTA_DIAG_CO_MS
#define OD_EXT_REGISTRY_CO_OTA_DIAG_CO_MS 250U
#endif

/* After each erased sector yield (ms): eases scheduling vs CAN stack (UART leaves 0 via begin). */
#ifndef OD_EXT_REGISTRY_ERASE_INTERSECTOR_DELAY_MS
#define OD_EXT_REGISTRY_ERASE_INTERSECTOR_DELAY_MS 4U
#endif

#define OD_OTA_Q_DEPTH (2U)
#define OD_OTA_BLOCK_MAX (1024U)

/* 阶段 1/2：0x2004/0x2005/0x2008 元数据；阶段 2 起 bit2 要求每逻辑块写 0x200A（见 chunk_gate）。 */
#define OTA_OD_PUBLISH_CHUNK_SIZE_BYTES (512U)
/** 0x2005 Caps：bit0=SDO 0x2010；bit1=私有 FD OTA 编译启用；bit2=逻辑块 CRC + 0x200A（阶段 2 起强制）。 */
#define OTA_OD_PUBLISH_CAPS_BIT_SDO_BLOCK (1u << 0)
#define OTA_OD_PUBLISH_CAPS_BIT_FD_OTA    (1u << 1)
#define OTA_OD_PUBLISH_CAPS_BIT_CHUNK_CRC (1u << 2) /* 阶段 2：0x200A 每块 CRC 门禁 */

#ifndef OTA_CHUNK_ACC_MAX_BYTES
#define OTA_CHUNK_ACC_MAX_BYTES (1024U)
#endif

#define OTA_LAST_ERR_CHUNK_CRC_MISMATCH   (0xE030U)
#define OTA_LAST_ERR_CHUNK_INDEX_MISMATCH (0xE031U)
#define OTA_LAST_ERR_CHUNK_UNEXPECTED     (0xE032U)
#define OTA_LAST_ERR_CHUNK_STALL_PAYLOAD  (0xE033U)
#define OTA_LAST_ERR_CHUNK_COMMIT_PENDING (0xE034U)
#define OTA_OD_BLOCK_MUST_ALIGN_CHUNK     (0xE035U) /* OD block splits un-acked chunk (use block len ≤ 0x2004) */
/** Wrong 0x200A :02 ChunkCRC attempts for same pending logical chunk exceeded limit; payloads blocked until 0x2000=3 abort. */
#define OTA_LAST_ERR_CHUNK_CRC_RETRY_EXHAUSTED (0xE036U)

#ifndef OTA_CHUNK_CRC_MISMATCH_MAX_RETRY
#define OTA_CHUNK_CRC_MISMATCH_MAX_RETRY 10U
#endif

typedef struct {
    uint32_t off;
    uint32_t len;
    uint8_t data[OD_OTA_BLOCK_MAX];
} od_ota_q_item_t;

/* Session + CRC (host-visible) */
static uint32_t s_ota_rx_bytes;
static uint8_t s_session_active;
static uint32_t s_session_total_len;
static uint32_t s_session_off;

/* External flash pipeline */
static ota_stage_plan_t s_stage_plan;
static uint8_t s_flash_armed;
static uint8_t s_erase_phase_complete;
static uint32_t s_next_expect_off;
static uint32_t s_bytes_spi;
static volatile uint8_t s_flash_write_failed;

static od_ota_q_item_t s_q[OD_OTA_Q_DEPTH];
static volatile uint8_t s_q_r;
static volatile uint8_t s_q_count;

/* Accumulator for one complete SDO download to 0x2010 */
static uint8_t s_od_acc[OD_OTA_BLOCK_MAX];
static uint32_t s_od_acc_used;

/* OTA debug log state (must be non-blocking inside OD callbacks) */
static volatile uint8_t s_log_begin_pending;
static volatile uint8_t s_log_end_pending;
static volatile uint32_t s_log_xfer_len;
static volatile uint32_t s_log_session_off;
static volatile uint32_t s_log_session_total;
static uint32_t s_log_next_progress_off;

static volatile uint32_t s_diag_2010_payload_cb_total;
static uint32_t s_diag_poll_last_tick;
static uint32_t s_diag_co_last_tick;
static uint8_t s_diag_erase_done_logged;

/** 0 unset, 1 = SDO/0x2010 only, 2 = CAN FD private only (same session, no mixing payload transport). */
static uint8_t s_ota_data_plane;
static volatile uint32_t s_diag_fd_chunk_total;

static SemaphoreHandle_t s_ota_ingest_mtx;

/* Phase 2: logical-chunk CRC gate (byte stream vs 0x2004, independent of 0x2010 block size). */
static uint8_t s_chunk_accum[OTA_CHUNK_ACC_MAX_BYTES];
static uint32_t s_chunk_part;
static uint8_t s_chunk_need_ack;
static uint16_t s_chunk_gate_expect_ix;
static uint32_t s_chunk_gate_expect_crc;
static uint16_t s_chunk_next_ix_1based;
/** Wrong 0x200A sub2 CRC while index matches gate (same logical chunk retries). */
static uint8_t s_chunk_crc_mismatch_retries;
/** Payload / further 0x200A blocked until MCU abort (0x2000 cmd 3) or pipeline reset. */
static uint8_t s_ota_chunk_crc_hard_lock;

/* Model A: one logical chunk staged for SPI only after od200a_write accepts CRC (matches s_chunk_accum at mark time). */
static struct {
    uint8_t valid;
    uint32_t off;
    uint32_t len;
    uint8_t data[OTA_CHUNK_ACC_MAX_BYTES];
} s_spi_defer_chunk;

static uint32_t crc32_stm32_bitwise_bytes(const uint8_t *data, uint32_t len)
{
    /* Match py_scrip/ota_can_update_bridge._crc32_stm32_hw (poly 0x04C11DB7, init 0xFFFFFFFF). */
    uint32_t crc = 0xFFFFFFFFu;
    const uint32_t poly = 0x04C11DB7u;
    for (uint32_t i = 0U; i < len; i++) {
        crc ^= ((uint32_t)data[i]) << 24u;
        for (int k = 0; k < 8; k++) {
            if (crc & 0x80000000u) {
                crc = ((crc << 1u) ^ poly) & 0xFFFFFFFFu;
            } else {
                crc = (crc << 1u) & 0xFFFFFFFFu;
            }
        }
    }
    return crc;
}

static uint16_t ota_logical_chunk_bytes(void)
{
    uint16_t csz = OD_for_402_20260504_RAM.x2004_OTA_ChunkSize;
    if (csz == 0U) {
        return (uint16_t)OTA_OD_PUBLISH_CHUNK_SIZE_BYTES;
    }
    if ((uint32_t)csz > OTA_CHUNK_ACC_MAX_BYTES) {
        return (uint16_t)OTA_CHUNK_ACC_MAX_BYTES;
    }
    return csz;
}

static int chunk_gate_enabled(void)
{
    if (s_session_active == 0U) {
        return 0;
    }
    return (OD_for_402_20260504_RAM.x2005_OTA_Caps & OTA_OD_PUBLISH_CAPS_BIT_CHUNK_CRC) != 0U;
}

static void chunk_session_reset(void)
{
    s_chunk_part = 0U;
    s_chunk_need_ack = 0U;
    s_chunk_next_ix_1based = 1U;
    s_chunk_gate_expect_ix = 0U;
    s_chunk_gate_expect_crc = 0U;
    s_spi_defer_chunk.valid = 0U;
    s_chunk_crc_mismatch_retries = 0U;
    s_ota_chunk_crc_hard_lock = 0U;
}

static void chunk_mark_full_ready(uint32_t byte_len, uint32_t chunk_end_exclusive)
{
    uint32_t c = crc32_stm32_bitwise_bytes(s_chunk_accum, byte_len);
    s_chunk_gate_expect_crc = c;
    s_chunk_gate_expect_ix = s_chunk_next_ix_1based;
    s_chunk_next_ix_1based++;
    s_chunk_need_ack = 1U;

    if (byte_len > OTA_CHUNK_ACC_MAX_BYTES) {
        return;
    }
    uint32_t off = chunk_end_exclusive - byte_len;
    s_spi_defer_chunk.off = off;
    s_spi_defer_chunk.len = byte_len;
    memcpy(s_spi_defer_chunk.data, s_chunk_accum, byte_len);
    s_spi_defer_chunk.valid = 1U;
}

static void chunk_stream_feed(const uint8_t *p, uint32_t len, uint32_t abs_base_off)
{
    if (!chunk_gate_enabled() || (p == NULL) || (len == 0U)) {
        return;
    }
    uint16_t csz = ota_logical_chunk_bytes();
    if (csz == 0U) {
        return;
    }
    uint32_t idx = 0U;
    while (idx < len) {
        uint32_t room = (uint32_t)csz - s_chunk_part;
        uint32_t n = len - idx;
        if (n > room) {
            n = room;
        }
        memcpy(s_chunk_accum + s_chunk_part, p + idx, n);
        s_chunk_part += n;
        idx += n;
        if (s_chunk_part == (uint32_t)csz) {
            chunk_mark_full_ready((uint32_t)csz, abs_base_off + idx);
            s_chunk_part = 0U;
        }
    }
}

static void chunk_flush_tail_at_eof(void)
{
    if (!chunk_gate_enabled()) {
        return;
    }
    if (s_session_off != s_session_total_len) {
        return;
    }
    if (s_chunk_part == 0U) {
        return;
    }
    chunk_mark_full_ready(s_chunk_part, s_session_off);
    s_chunk_part = 0U;
}

static uint32_t ota_od_publish_caps(void)
{
    uint32_t caps = OTA_OD_PUBLISH_CAPS_BIT_SDO_BLOCK | OTA_OD_PUBLISH_CAPS_BIT_CHUNK_CRC;
#if (OTA_FD_PROTOCOL_ENABLE != 0)
    caps |= OTA_OD_PUBLISH_CAPS_BIT_FD_OTA;
#endif
    return caps;
}

static void ota_od_publish_refresh(void)
{
    OD_for_402_20260504_RAM.x2004_OTA_ChunkSize = (uint16_t)OTA_OD_PUBLISH_CHUNK_SIZE_BYTES;
    OD_for_402_20260504_RAM.x2008_OTA_MaxBlockSize = (uint32_t)OD_OTA_BLOCK_MAX;
    OD_for_402_20260504_RAM.x2005_OTA_Caps = ota_od_publish_caps();
}

static void flash_pipeline_reset(void)
{
    uint32_t prim = __get_PRIMASK();
    __disable_irq();
    s_q_count = 0U;
    s_q_r = 0U;
    __set_PRIMASK(prim);

    s_flash_armed = 0U;
    s_erase_phase_complete = 0U;
    s_next_expect_off = 0U;
    s_bytes_spi = 0U;
    s_flash_write_failed = 0U;
    s_od_acc_used = 0U;
    memset(&s_stage_plan, 0, sizeof(s_stage_plan));
    s_diag_erase_done_logged = 0U;
    s_diag_2010_payload_cb_total = 0U;
    s_ota_data_plane = 0U;
    s_diag_fd_chunk_total = 0U;
    chunk_session_reset();
}

static uint8_t q_try_push(uint32_t off, uint32_t len, const uint8_t *src)
{
    if (len == 0U || len > OD_OTA_BLOCK_MAX || src == NULL) {
        return 1U;
    }
    uint32_t prim = __get_PRIMASK();
    __disable_irq();
    if (s_q_count >= OD_OTA_Q_DEPTH) {
        __set_PRIMASK(prim);
        return 2U;
    }
    uint8_t idx = (uint8_t)(((uint32_t)s_q_r + (uint32_t)s_q_count) % OD_OTA_Q_DEPTH);
    s_q[idx].off = off;
    s_q[idx].len = len;
    memcpy(s_q[idx].data, src, len);
    s_q_count++;
    __set_PRIMASK(prim);
    return 0U;
}

static uint8_t q_pop_front(od_ota_q_item_t *out)
{
    if (out == NULL) {
        return 1U;
    }
    uint32_t prim = __get_PRIMASK();
    __disable_irq();
    if (s_q_count == 0U) {
        __set_PRIMASK(prim);
        return 1U;
    }
    *out = s_q[s_q_r];
    s_q_r = (uint8_t)(((uint32_t)s_q_r + 1U) % OD_OTA_Q_DEPTH);
    s_q_count--;
    __set_PRIMASK(prim);
    return 0U;
}

static void flash_poll_process_one(void)
{
#if OD_EXT_REGISTRY_CTRL_A2_NO_FLASH_POLL
    /* A2: intentionally idle — no W25 erase / no stage write in OTA task. */
    return;
#else
    if ((s_flash_armed == 0U) || (s_flash_write_failed != 0U)) {
        return;
    }

    if (s_erase_phase_complete == 0U) {
        int er_st = ota_stage_erase_poll();
        if (er_st < 0) {
            s_flash_write_failed = 1U;
            s_flash_armed = 0U;
            OD_for_402_20260504_RAM.x2001_OTA_Status = 3U;
            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE029U; /* external flash erase / SPI busy or xfer */
            s_session_active = 0U;
            return;
        }
        if (er_st > 0) {
            s_erase_phase_complete = 1U;
            OD_for_402_20260504_RAM.x2001_OTA_Status = 1U;
#if (OD_EXT_REGISTRY_CO_OTA_DEADLOCK_DIAG != 0) && (CAN_DRIVER_LOG_ENABLE != 0)
            if (s_diag_erase_done_logged == 0U) {
                s_diag_erase_done_logged = 1U;
                can_driver_log_printf("[co][ota][diag] erase_all_done sectors=%lu tick=%lu\r\n",
                                      (unsigned long)ota_stage_erase_sector_total(), (unsigned long)HAL_GetTick());
            }
#endif
        }
        return;
    }

    if (s_q_count == 0U) {
        return;
    }

    od_ota_q_item_t item;
    if (q_pop_front(&item) != 0U) {
        return;
    }

#if (OTA_FLASH_SPI_TRACE != 0) && (CAN_DRIVER_LOG_ENABLE != 0)
    can_driver_log_printf("[co][ota][flash] wr pop off=%lu len=%lu t=%lu\r\n",
                          (unsigned long)item.off, (unsigned long)item.len, (unsigned long)HAL_GetTick());
#endif
    if (!ota_stage_service_write(&s_stage_plan, item.off, item.data, item.len)) {
#if (OTA_FLASH_SPI_TRACE != 0) && (CAN_DRIVER_LOG_ENABLE != 0)
        can_driver_log_printf("[co][ota][flash] wr FAIL off=%lu t=%lu\r\n", (unsigned long)item.off,
                              (unsigned long)HAL_GetTick());
#endif
        s_flash_write_failed = 1U;
        s_flash_armed = 0U;
        OD_for_402_20260504_RAM.x2001_OTA_Status = 3U;
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE025U;
        s_session_active = 0U;
        return;
    }
#if (OTA_FLASH_SPI_TRACE != 0) && (CAN_DRIVER_LOG_ENABLE != 0)
    can_driver_log_printf("[co][ota][flash] wr ok spi_total=%lu t=%lu\r\n",
                          (unsigned long)(s_bytes_spi + item.len), (unsigned long)HAL_GetTick());
#endif
    s_bytes_spi += item.len;
#endif /* !OD_EXT_REGISTRY_CTRL_A2_NO_FLASH_POLL */
}

static void flash_drain_all_for_commit(void)
{
#if OD_EXT_REGISTRY_CTRL_A2_NO_FLASH_POLL
    /* A2: without poll erase, erase_done never clears — do not spin here. Commit will fail length check below. */
    (void)0;
    return;
#else
    while ((s_flash_armed != 0U) && (s_flash_write_failed == 0U)) {
        if ((s_erase_phase_complete != 0U) && (s_q_count == 0U)) {
            break;
        }
        flash_poll_process_one();
    }
#endif /* !OD_EXT_REGISTRY_CTRL_A2_NO_FLASH_POLL */
}

static void crc32_hw_accumulate(const uint8_t *data, uint32_t len)
{
    /* Whole-image session CRC: STM32 HW CRC (word-wise) + host full-file uses _crc32_stm32_hw. */
    if (data == NULL || len == 0U) {
        return;
    }

    enum { CRC_SCRATCH_BYTES = 1024U };
    static uint32_t s_crc_scratch[CRC_SCRATCH_BYTES / 4U];

    uint32_t off = 0U;
    while (off < len) {
        uint32_t n = len - off;
        if (n > CRC_SCRATCH_BYTES) {
            n = CRC_SCRATCH_BYTES;
        }
        memset(s_crc_scratch, 0, sizeof(s_crc_scratch));
        memcpy((uint8_t *)s_crc_scratch, data + off, n);
        (void)HAL_CRC_Accumulate(&hcrc, s_crc_scratch, n);
        off += n;
    }
}

static ODR_t od2010_write_locked(OD_stream_t *stream, const void *buf, OD_size_t count, OD_size_t *countWritten)
{
    if (countWritten != NULL) {
        *countWritten = 0U;
    }

    if (stream == NULL) {
        return ODR_DEV_INCOMPAT;
    }

    if (buf == NULL || count == 0U) {
        return ODR_OK;
    }

    if (s_session_active == 0U) {
        return ODR_DEV_INCOMPAT;
    }

    if (chunk_gate_enabled() && (s_ota_chunk_crc_hard_lock != 0U) && (count > 0U)) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_LAST_ERR_CHUNK_CRC_RETRY_EXHAUSTED;
        return ODR_DEV_INCOMPAT;
    }

    if (s_flash_write_failed != 0U) {
        return ODR_HW;
    }

    /* Ready gate (same idea as UART paged ACK-after-erase): no 0x2010 payload until staging erase done */
    if ((s_flash_armed != 0U) && (s_erase_phase_complete == 0U) && (count > 0U)) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE028U;
        return ODR_DEV_INCOMPAT;
    }

    if (chunk_gate_enabled() && (s_chunk_need_ack != 0U) && (count > 0U)) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_LAST_ERR_CHUNK_STALL_PAYLOAD;
        return ODR_DATA_DEV_STATE;
    }

    if (count > 0U) {
        if (s_ota_data_plane == 2U) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE02CU;
            return ODR_DEV_INCOMPAT;
        }
        if (s_ota_data_plane == 0U) {
            s_ota_data_plane = 1U;
        }
    }

    s_diag_2010_payload_cb_total++;

    OD_size_t dataLenToProcess = stream->dataLength;
    if (stream->dataOffset > dataLenToProcess) {
        return ODR_DEV_INCOMPAT;
    }
    OD_size_t remain = dataLenToProcess - stream->dataOffset;
    if (count > remain) {
        return ODR_DATA_LONG;
    }

    if ((uint32_t)count > (s_session_total_len - s_session_off)) {
        return ODR_DATA_LONG;
    }

    if (stream->dataOffset == 0U) {
        s_log_xfer_len = (uint32_t)stream->dataLength;
        s_log_session_off = s_session_off;
        s_log_session_total = s_session_total_len;
        s_log_begin_pending = 1U;
        s_od_acc_used = 0U;
    }

    if (s_od_acc_used + (uint32_t)count > OD_OTA_BLOCK_MAX) {
        return ODR_DATA_LONG;
    }
    memcpy(s_od_acc + s_od_acc_used, buf, (size_t)count);
    s_od_acc_used += (uint32_t)count;

    crc32_hw_accumulate((const uint8_t *)buf, (uint32_t)count);
    s_session_off += (uint32_t)count;

    chunk_stream_feed((const uint8_t *)buf, (uint32_t)count, s_session_off - (uint32_t)count);
    if (chunk_gate_enabled()) {
        chunk_flush_tail_at_eof();
    }

    s_ota_rx_bytes += (uint32_t)count;
    OD_for_402_20260504_RAM.x2007_OTA_Progress = s_session_off;

    if (countWritten != NULL) {
        *countWritten = count;
    }

    stream->dataOffset += count;
    if (stream->dataOffset < stream->dataLength) {
        return ODR_PARTIAL;
    }

    /* One full OD block received — enqueue for SPI write */
    stream->dataOffset = 0U;
    s_log_session_off = s_session_off;
    s_log_session_total = s_session_total_len;
    s_log_end_pending = 1U;

    if (s_od_acc_used != (uint32_t)stream->dataLength) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE027U;
        return ODR_GENERAL;
    }

    uint32_t blk_off = s_session_off - (uint32_t)stream->dataLength;
    if (blk_off != s_next_expect_off) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE024U;
        return ODR_DEV_INCOMPAT;
    }

    if (chunk_gate_enabled()) {
        if ((s_chunk_part != 0U) && (s_session_off < s_session_total_len)) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_OD_BLOCK_MUST_ALIGN_CHUNK;
            return ODR_DEV_INCOMPAT;
        }
        s_next_expect_off += s_od_acc_used;
        return ODR_OK;
    }

    uint8_t qp = q_try_push(blk_off, s_od_acc_used, s_od_acc);
    if (qp == 2U) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE023U;
        return ODR_OUT_OF_MEM;
    }
    if (qp != 0U) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE027U;
        return ODR_GENERAL;
    }

    s_next_expect_off += s_od_acc_used;
    return ODR_OK;
}

static ODR_t od200a_write(OD_stream_t *stream, const void *buf, OD_size_t count, OD_size_t *countWritten)
{
    if (countWritten != NULL) {
        *countWritten = 0U;
    }
    if (stream == NULL) {
        return ODR_DEV_INCOMPAT;
    }
    if (buf == NULL || count == 0U) {
        return ODR_OK;
    }

    if (s_ota_ingest_mtx != NULL) {
        if (xSemaphoreTake(s_ota_ingest_mtx, pdMS_TO_TICKS(5000)) != pdTRUE) {
            return ODR_GENERAL;
        }
    }

    ODR_t r;

    if (chunk_gate_enabled() && (s_ota_chunk_crc_hard_lock != 0U)) {
        r = ODR_DEV_INCOMPAT;
    } else {
        r = OD_writeOriginal(stream, buf, count, countWritten);
        if ((r == ODR_OK) && chunk_gate_enabled()) {
            if (stream->subIndex == 2U) {
                if (s_chunk_need_ack == 0U) {
                    OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_LAST_ERR_CHUNK_UNEXPECTED;
                    r = ODR_INVALID_VALUE;
                } else {
                    uint16_t ix = OD_for_402_20260504_RAM.x200A_OTA_ChunkCRC.OTA_ChunkIndex;
                    uint32_t cr = OD_for_402_20260504_RAM.x200A_OTA_ChunkCRC.OTA_ChunkCRC;
                    if (ix != s_chunk_gate_expect_ix) {
                        OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_LAST_ERR_CHUNK_INDEX_MISMATCH;
                        r = ODR_INVALID_VALUE;
                    } else if (cr != s_chunk_gate_expect_crc) {
                        if (s_chunk_crc_mismatch_retries < 255U) {
                            s_chunk_crc_mismatch_retries++;
                        }
                        OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_LAST_ERR_CHUNK_CRC_MISMATCH;
                        r = ODR_INVALID_VALUE;
                        if (s_chunk_crc_mismatch_retries >= (uint8_t)OTA_CHUNK_CRC_MISMATCH_MAX_RETRY) {
                            s_ota_chunk_crc_hard_lock = 1U;
                            OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_LAST_ERR_CHUNK_CRC_RETRY_EXHAUSTED;
                            OD_for_402_20260504_RAM.x2001_OTA_Status = 3U;
#if (CAN_DRIVER_LOG_ENABLE != 0)
                            can_driver_log_printf("[co][ota] chunk_crc retry exhausted (max=%u): host should SDO write 0x2000 cmd=3 "
                                                  "abort, then retry from clean session\r\n",
                                                  (unsigned)OTA_CHUNK_CRC_MISMATCH_MAX_RETRY);
#endif
                        }
                    } else {
                        s_chunk_crc_mismatch_retries = 0U;
                        if (s_spi_defer_chunk.valid == 0U) {
                            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE027U;
                            r = ODR_GENERAL;
                        } else {
                            uint8_t qp = q_try_push(s_spi_defer_chunk.off, s_spi_defer_chunk.len, s_spi_defer_chunk.data);
                            if (qp == 2U) {
                                OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE023U;
                                r = ODR_OUT_OF_MEM;
                            } else if (qp != 0U) {
                                OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE027U;
                                r = ODR_GENERAL;
                            } else {
                                s_spi_defer_chunk.valid = 0U;
                                s_chunk_need_ack = 0U;
                            }
                        }
                    }
                }
            }
        }
    }

    if (s_ota_ingest_mtx != NULL) {
        (void)xSemaphoreGive(s_ota_ingest_mtx);
    }
    return r;
}

static ODR_t od2010_write(OD_stream_t *stream, const void *buf, OD_size_t count, OD_size_t *countWritten)
{
    if (countWritten != NULL) {
        *countWritten = 0U;
    }
    if (stream == NULL) {
        return ODR_DEV_INCOMPAT;
    }
    if (buf == NULL || count == 0U) {
        return ODR_OK;
    }

    if (s_ota_ingest_mtx != NULL) {
        if (xSemaphoreTake(s_ota_ingest_mtx, pdMS_TO_TICKS(5000)) != pdTRUE) {
            return ODR_GENERAL;
        }
    }
    ODR_t r = od2010_write_locked(stream, buf, count, countWritten);
    if (s_ota_ingest_mtx != NULL) {
        (void)xSemaphoreGive(s_ota_ingest_mtx);
    }
    return r;
}

static ODR_t od2000_write(OD_stream_t *stream, const void *buf, OD_size_t count, OD_size_t *countWritten)
{
    (void)stream;
    if (countWritten != NULL) {
        *countWritten = 0U;
    }
    if (buf == NULL || count == 0U) {
        return ODR_OK;
    }

    uint8_t cmd = *(const uint8_t *)buf;
    OD_for_402_20260504_RAM.x2000_OTACommand = cmd;

    if (cmd == 1U) {
        if (ota_paged_service_is_active()) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE022U;
            return ODR_DEV_INCOMPAT;
        }

        s_session_total_len = OD_for_402_20260504_RAM.x2002_OTA_FileSize;
        if (s_session_total_len == 0U) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE010U;
            return ODR_INVALID_VALUE;
        }

        flash_pipeline_reset();

        ota_od_publish_refresh();

        if (!ota_stage_service_begin(s_session_total_len, &s_stage_plan)) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE010U;
            return ODR_INVALID_VALUE;
        }

        ota_stage_erase_begin(&s_stage_plan);
        ota_stage_erase_set_inter_sector_delay_ms(OD_EXT_REGISTRY_ERASE_INTERSECTOR_DELAY_MS);

        s_erase_phase_complete = 0U;
        s_flash_armed = 1U;

        s_session_off = 0U;
        __HAL_CRC_DR_RESET(&hcrc);
        (void)hcrc.Instance->DR;
        s_log_next_progress_off = OD_EXT_REGISTRY_PROGRESS_LOG_STEP;
        OD_for_402_20260504_RAM.x2007_OTA_Progress = 0U;
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0U;
        /* 4 = erasing external staging; host polls until 1 before 0x2010 */
        OD_for_402_20260504_RAM.x2001_OTA_Status = 4U;
        s_session_active = 1U;
#if (OD_EXT_REGISTRY_CO_OTA_DEADLOCK_DIAG != 0) && (CAN_DRIVER_LOG_ENABLE != 0)
        can_driver_log_printf("[co][ota][diag] CAN_OTA_ARM slot=%u tot=%lu sectors=%lu t=%lu\r\n",
                              (unsigned)s_stage_plan.slot, (unsigned long)s_session_total_len,
                              (unsigned long)s_stage_plan.sectors, (unsigned long)HAL_GetTick());
#endif
        s_diag_poll_last_tick = HAL_GetTick();
        s_diag_co_last_tick = s_diag_poll_last_tick;
    } else if (cmd == 2U) {
        if (s_session_active == 0U) {
            return ODR_DEV_INCOMPAT;
        }
        if (chunk_gate_enabled() && (s_ota_chunk_crc_hard_lock != 0U)) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_LAST_ERR_CHUNK_CRC_RETRY_EXHAUSTED;
            return ODR_INVALID_VALUE;
        }
        if (chunk_gate_enabled()) {
            if ((s_chunk_need_ack != 0U) || (s_chunk_part != 0U) || (s_spi_defer_chunk.valid != 0U)) {
                OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_LAST_ERR_CHUNK_COMMIT_PENDING;
                return ODR_INVALID_VALUE;
            }
        }
        if (s_session_off != s_session_total_len) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE020U;
            return ODR_DATA_SHORT;
        }
        uint32_t exp_crc = OD_for_402_20260504_RAM.x2003_OTA_CRC;
        uint32_t got_crc = hcrc.Instance->DR;
        if (exp_crc != 0U && got_crc != exp_crc) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE021U;
            OD_for_402_20260504_RAM.x2001_OTA_Status = 3U;
            return ODR_INVALID_VALUE;
        }

#if (OD_EXT_REGISTRY_CO_OTA_DEADLOCK_DIAG != 0) && (CAN_DRIVER_LOG_ENABLE != 0)
        can_driver_log_printf("[co][ota][diag] COMMIT drain_begin t=%lu\r\n", (unsigned long)HAL_GetTick());
#endif
        flash_drain_all_for_commit();

        if (s_flash_write_failed != 0U) {
            return ODR_HW;
        }
        if (s_bytes_spi != s_session_total_len) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE026U;
            OD_for_402_20260504_RAM.x2001_OTA_Status = 3U;
            return ODR_HW;
        }

        OD_for_402_20260504_RAM.x2001_OTA_Status = 2U;
        s_session_active = 0U;
        s_flash_armed = 0U;

        ota_stage_service_finish_and_reset(&s_stage_plan);
        /* No return */
    } else if (cmd == 3U) {
        flash_pipeline_reset();
        ota_od_publish_refresh();
        s_session_active = 0U;
        s_session_off = 0U;
        __HAL_CRC_DR_RESET(&hcrc);
        (void)hcrc.Instance->DR;
        OD_for_402_20260504_RAM.x2007_OTA_Progress = 0U;
        OD_for_402_20260504_RAM.x2001_OTA_Status = 0U;
    } else {
        /* ignore unknown commands */
    }

    if (countWritten != NULL) {
        *countWritten = count;
    }
    return ODR_OK;
}

uint8_t od_ext_registry_ota_session_active(void)
{
    return s_session_active;
}

#if (OTA_FD_PROTOCOL_ENABLE != 0)
static int ota_fd_feed_return_locked(int ret)
{
    if (s_ota_ingest_mtx != NULL) {
        (void)xSemaphoreGive(s_ota_ingest_mtx);
    }
    return ret;
}

int od_ext_registry_ota_fd_feed(uint32_t file_off, const uint8_t *data, uint32_t len, uint32_t *processed_paylen_out)
{
    if (((data == NULL) && (len > 0U)) || (len > 60U)) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE02DU;
        return -1;
    }
    if (len == 0U) {
        if (processed_paylen_out != NULL) {
            *processed_paylen_out = 0U;
        }
        return 0;
    }

    if (s_ota_ingest_mtx != NULL) {
        if (xSemaphoreTake(s_ota_ingest_mtx, pdMS_TO_TICKS(5000)) != pdTRUE) {
            return -2;
        }
    }

    int ret = 0;

    if (s_session_active == 0U) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE010U;
        ret = -3;
    } else if (chunk_gate_enabled() && (s_ota_chunk_crc_hard_lock != 0U)) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_LAST_ERR_CHUNK_CRC_RETRY_EXHAUSTED;
        ret = -12;
    } else if (s_flash_write_failed != 0U) {
        ret = -4;
    } else if ((s_flash_armed != 0U) && (s_erase_phase_complete == 0U)) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE028U;
        ret = -5;
    } else if (s_ota_data_plane == 1U) {
        OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE02CU;
        ret = -6;
    } else {
        if (s_ota_data_plane == 0U) {
            s_ota_data_plane = 2U;
#if (CAN_DRIVER_LOG_ENABLE != 0)
            can_driver_log_printf("[co][ota][fd] data plane FD (exclusive vs 0x2010)\r\n");
#endif
        }

        if (file_off != s_next_expect_off) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE024U;
            ret = -7;
        } else if (file_off > s_session_total_len) {
            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE020U;
            ret = -8;
        } else {
            {
                uint32_t rem = s_session_total_len - file_off;
                if (len > rem) {
                    /* CAN FD DLC rounds up; tail frame may carry padding past declared file size */
                    len = rem;
                }
            }
            if (len == 0U) {
                ret = 0;
                if (processed_paylen_out != NULL) {
                    *processed_paylen_out = 0U;
                }
            } else {
                if (processed_paylen_out != NULL) {
                    *processed_paylen_out = len;
                }

                if (chunk_gate_enabled() && (s_chunk_need_ack != 0U)) {
                    OD_for_402_20260504_RAM.x2006_OTA_LastError = OTA_LAST_ERR_CHUNK_STALL_PAYLOAD;
                    ret = -11;
                } else {
                    s_diag_2010_payload_cb_total++;
                    s_diag_fd_chunk_total++;

                    crc32_hw_accumulate(data, len);
                    (void)hcrc.Instance->DR;

                    chunk_stream_feed(data, len, file_off);

                    if (!chunk_gate_enabled()) {
                        uint8_t qp = q_try_push(file_off, len, data);
                        if (qp == 2U) {
                            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE023U;
                            ret = -9;
                        } else if (qp != 0U) {
                            OD_for_402_20260504_RAM.x2006_OTA_LastError = 0xE027U;
                            ret = -10;
                        }
                    }
                    if (ret == 0) {
                        s_next_expect_off += len;
                        s_session_off += len;
                        s_ota_rx_bytes += len;
                        OD_for_402_20260504_RAM.x2007_OTA_Progress = s_session_off;
                        if (chunk_gate_enabled()) {
                            chunk_flush_tail_at_eof();
                        }
                    }
                }
            }
        }
    }

    return ota_fd_feed_return_locked(ret);
}
#else
int od_ext_registry_ota_fd_feed(uint32_t file_off, const uint8_t *data, uint32_t len, uint32_t *processed_paylen_out)
{
    (void)file_off;
    (void)data;
    (void)len;
    (void)processed_paylen_out;
    return -99;
}
#endif

void od_ext_registry_ota_flash_poll(void)
{
    flash_poll_process_one();
#if (OD_EXT_REGISTRY_CO_OTA_DEADLOCK_DIAG != 0) && (CAN_DRIVER_LOG_ENABLE != 0)
    if (s_flash_armed != 0U) {
        uint32_t t = HAL_GetTick();
        if ((t - s_diag_poll_last_tick) >= OD_EXT_REGISTRY_CO_OTA_DIAG_POLL_MS) {
            s_diag_poll_last_tick = t;
            can_driver_log_printf(
                "[co][ota][diag] POLL_OTAtsk slot=%u er_done=%u er=%lu/%lu q=%u spi_b=%lu cb_2010=%lu fd_chunks=%lu t=%lu\r\n",
                (unsigned)s_stage_plan.slot, (unsigned)s_erase_phase_complete,
                (unsigned long)ota_stage_erase_erased_count(), (unsigned long)ota_stage_erase_sector_total(),
                (unsigned)s_q_count, (unsigned long)s_bytes_spi, (unsigned long)s_diag_2010_payload_cb_total,
                (unsigned long)s_diag_fd_chunk_total, (unsigned long)t);
        }
    }
#endif
}

void od_ext_registry_diag_co_alive(uint32_t wall_ms, uint32_t co_process_dt_ms)
{
#if (OD_EXT_REGISTRY_CO_OTA_DEADLOCK_DIAG == 0) || (CAN_DRIVER_LOG_ENABLE == 0)
    (void)wall_ms;
    (void)co_process_dt_ms;
#else
    if ((s_session_active == 0U) && (s_flash_armed == 0U)) {
        return;
    }
    if ((wall_ms - s_diag_co_last_tick) < OD_EXT_REGISTRY_CO_OTA_DIAG_CO_MS) {
        return;
    }
    s_diag_co_last_tick = wall_ms;
    can_driver_log_printf("[co][ota][diag] CO_ALIVE sess=%u arm=%u co_dt_ms=%lu t=%lu\r\n",
                          (unsigned)s_session_active, (unsigned)s_flash_armed, (unsigned long)co_process_dt_ms,
                          (unsigned long)wall_ms);
#endif
}

void od_ext_registry_log_tick(void)
{
#if OD_EXT_REGISTRY_LOG_OTA_UART == 0
    (void)s_log_begin_pending;
    (void)s_log_end_pending;
    (void)s_log_xfer_len;
    (void)s_log_session_off;
    (void)s_log_session_total;
    (void)s_log_next_progress_off;
    return;
#endif
#if CAN_DRIVER_LOG_ENABLE == 0
    (void)s_log_begin_pending;
    (void)s_log_end_pending;
    (void)s_log_xfer_len;
    (void)s_log_session_off;
    (void)s_log_session_total;
    (void)s_log_next_progress_off;
    return;
#endif
    if (s_session_active != 0U) {
        s_log_begin_pending = 0U;
        s_log_end_pending = 0U;
        return;
    }

    if (s_log_begin_pending != 0U) {
        s_log_begin_pending = 0U;
        can_driver_log_printf("[co][ota] 0x2010 xfer begin: len=%lu session_off=%lu/%lu\r\n",
                              (unsigned long)s_log_xfer_len, (unsigned long)s_log_session_off,
                              (unsigned long)s_log_session_total);
    }

    if (s_session_active != 0U && s_session_off >= s_log_next_progress_off) {
        can_driver_log_printf("[co][ota] progress=%lu/%lu\r\n", (unsigned long)s_session_off,
                              (unsigned long)s_session_total_len);
        s_log_next_progress_off += OD_EXT_REGISTRY_PROGRESS_LOG_STEP;
    }

    if (s_log_end_pending != 0U) {
        s_log_end_pending = 0U;
        can_driver_log_printf("[co][ota] 0x2010 xfer end: session_off=%lu/%lu\r\n",
                              (unsigned long)s_log_session_off, (unsigned long)s_log_session_total);
    }
}

void od_ext_registry_init(OD_t *od)
{
    static uint8_t s_inited;
    if (s_inited != 0U) {
        return;
    }
    s_inited = 1U;

    if (od == NULL) {
        return;
    }

    if (s_ota_ingest_mtx == NULL) {
        s_ota_ingest_mtx = xSemaphoreCreateMutex();
    }

    OD_entry_t *e2010 = OD_find(od, 0x2010U);
    if (e2010 == NULL) {
        return;
    }

    static OD_extension_t ext2010;
    ext2010.object = NULL;
    ext2010.read = OD_readOriginal;
    ext2010.write = od2010_write;

    (void)OD_extension_init(e2010, &ext2010);

    OD_entry_t *e2000 = OD_find(od, 0x2000U);
    if (e2000 != NULL) {
        static OD_extension_t ext2000;
        ext2000.object = NULL;
        ext2000.read = OD_readOriginal;
        ext2000.write = od2000_write;
        (void)OD_extension_init(e2000, &ext2000);
    }

    OD_entry_t *e200A = OD_find(od, 0x200AU);
    if (e200A != NULL) {
        static OD_extension_t ext200A;
        ext200A.object = NULL;
        ext200A.read = OD_readOriginal;
        ext200A.write = od200a_write;
        (void)OD_extension_init(e200A, &ext200A);
    }

    ota_od_publish_refresh();
}
