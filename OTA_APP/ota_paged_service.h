/**
 * @file ota_paged_service.h
 * @brief Non-blocking paged UART OTA receiver (mutual exclusion mode).
 *
 * Bytes are fed from a single UART RX ring buffer via a dispatcher.
 * This module owns the UART RX stream during an OTA session (CLI is paused).
 */
#ifndef OTA_PAGED_SERVICE_H
#define OTA_PAGED_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    OTA_PAGED_IDLE = 0,
    OTA_PAGED_WAIT_HDR,
    OTA_PAGED_ERASE,
    OTA_PAGED_WAIT_PAGE,
    OTA_PAGED_WAIT_PAGE_CRC,
    OTA_PAGED_WAIT_END,
    OTA_PAGED_DONE,
    OTA_PAGED_FAIL,
} ota_paged_state_t;

void ota_paged_service_begin(void);
void ota_paged_service_abort(const char *reason);
void ota_paged_service_feed_byte(uint8_t b);
void ota_paged_service_poll(void);

bool ota_paged_service_is_active(void);
ota_paged_state_t ota_paged_service_state(void);

#endif /* OTA_PAGED_SERVICE_H */

