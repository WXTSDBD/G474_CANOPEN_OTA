/*
 * od_ext_registry.h
 *
 * Central place to register OD extensions (dynamic OD callbacks).
 *
 * This keeps hand-written OD logic out of auto-generated OD_for_402_20260504.c (see 0x2010 patch there).
 */
#ifndef OD_EXT_REGISTRY_H
#define OD_EXT_REGISTRY_H

#include "301/CO_ODinterface.h"

#ifdef __cplusplus
extern "C" {
#endif

void od_ext_registry_init(OD_t *od);

/* Non-blocking OTA debug log polling.
 * Note: Do not print from OD extension callbacks, because they execute under CO_LOCK_OD().
 * Call this periodically from a normal task context. */
void od_ext_registry_log_tick(void);

/** Non-zero while CANopen OTA session active (0x2000 start .. commit/abort). For silencing hot-path logs. */
uint8_t od_ext_registry_ota_session_active(void);

/**
 * Feed one CAN FD private OTA chunk (see can_driver/can_config.h layout: LE offset + payload).
 * Must not interleave with 0x2010 segmented writes within the same session (caller uses either SDO data or FD).
 * Thread-safe vs 0x2010 OD callback via internal mutex.
 *
 * CAN FD payloads are padded up to discrete DLC lengths; wire "gross" len may exceed the remaining file bytes.
 * This function clamps to (session_total - file_off) before ingest.
 *
 * processed_paylen_out: optional. When non-NULL, set to the post-clamp payload length fed on this call (matches host
 * logical bytes once offset is valid). Undefined on early failures before clamp (caller should use wire paylen).
 *
 * @return 0 on success; non-zero on error (inspect OD_for_402_20260504_RAM x2006 OTA_LastError when set).
 */
int od_ext_registry_ota_fd_feed(uint32_t file_off, const uint8_t *data, uint32_t len, uint32_t *processed_paylen_out);

/**
 * Progress external-flash erase/write queued by CANopen OTA (0x2010 blocks).
 * Call from a normal task (e.g. OTA_Task_Entry); must not run only inside SDO callbacks.
 */
void od_ext_registry_ota_flash_poll(void);

/**
 * Deadlock/trace: call from FDCAN1_Send_Thread after CANopen_Process (~250 ms throttle when OTA armed/session).
 */
void od_ext_registry_diag_co_alive(uint32_t wall_ms, uint32_t co_process_dt_ms);

#ifdef __cplusplus
}
#endif

#endif /* OD_EXT_REGISTRY_H */

