/*
 * ota_image.c — 解析 .ota 封装与可选软件 CRC 校验。
 */
#include "ota_image.h"
#include "boot_meta.h"
#include "uart_log.h"
#include <stdio.h>

/* 软件 CRC32（与片上 CRC 外设配置一致：poly 0x04C11DB7，初值 0xFFFFFFFF，无反转），用于解析阶段校验。 */
static uint32_t ota_crc32_payload(const uint8_t *payload, uint32_t len)
{
    uint32_t poly = 0x04C11DB7U;
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < len; i++) {
        crc ^= ((uint32_t)payload[i] << 24U);
        for (uint8_t k = 0U; k < 8U; k++) {
            if ((crc & 0x80000000U) != 0U) {
                crc = (crc << 1U) ^ poly;
            } else {
                crc <<= 1U;
            }
        }
    }
    return crc;
}

/* 解析缓冲区是裸 bin 还是 pack_ota.py 生成的 32B OTA 头+payload；可选按 flags bit0 校验 payload CRC。 */
bool ota_image_resolve(const uint8_t *buf, uint32_t total_len, bool *wrapped_out, uint8_t *target_slot_out,
                       const uint8_t **payload_out, uint32_t *payload_len_out)
{
    if (wrapped_out == NULL || target_slot_out == NULL || payload_out == NULL || payload_len_out == NULL
        || buf == NULL) {
        return false;
    }

    if (total_len < sizeof(ota_image_header_t)) {
        *wrapped_out = false;
        *payload_out = buf;
        *payload_len_out = total_len;
        boot_log("[ota] image layout: raw bin (rx %lu B, shorter than %u B header not possible)\r\n",
                 (unsigned long)total_len, (unsigned)OTA_IMAGE_HEADER_SIZE);
        return true;
    }

    const ota_image_header_t *h = (const ota_image_header_t *)(const void *)buf;
    if (h->magic != OTA_IMAGE_MAGIC) {
        *wrapped_out = false;
        *payload_out = buf;
        *payload_len_out = total_len;
        boot_log("[ota] image layout: raw bin (magic 0x%08lX != OTA), rx %lu B\r\n", (unsigned long)h->magic,
                 (unsigned long)total_len);
        return true;
    }

    if (h->hdr_version != OTA_IMAGE_HEADER_VERSION) {
        boot_log("[ota] OTA wrapper: bad hdr_version %u (expect %u)\r\n", (unsigned)h->hdr_version,
                 (unsigned)OTA_IMAGE_HEADER_VERSION);
        return false;
    }
    if (h->target_slot != BOOT_META_SLOT_A) {
        boot_log("[ota] OTA wrapper: target_slot %u invalid (only slot A supported)\r\n", (unsigned)h->target_slot);
        return false;
    }
    if (h->payload_size == 0U) {
        boot_log("[ota] OTA wrapper: payload_size is 0\r\n");
        return false;
    }
    if (h->payload_size > total_len - OTA_IMAGE_HEADER_SIZE) {
        boot_log("[ota] OTA wrapper: payload_size %lu > rx tail %lu\r\n", (unsigned long)h->payload_size,
                 (unsigned long)(total_len - OTA_IMAGE_HEADER_SIZE));
        return false;
    }
    if (total_len < OTA_IMAGE_HEADER_SIZE + h->payload_size) {
        boot_log("[ota] OTA wrapper: rx %lu < header+payload %lu\r\n", (unsigned long)total_len,
                 (unsigned long)(OTA_IMAGE_HEADER_SIZE + h->payload_size));
        return false;
    }

    const uint8_t *payload = buf + OTA_IMAGE_HEADER_SIZE;
    if ((h->flags & 1U) != 0U) {
        uint32_t c = ota_crc32_payload(payload, h->payload_size);
        if (c != h->payload_crc32) {
            boot_log("[ota] OTA wrapper: CRC mismatch (calc 0x%08lX hdr 0x%08lX)\r\n", (unsigned long)c,
                     (unsigned long)h->payload_crc32);
            return false;
        }
    }

    *wrapped_out = true;
    *target_slot_out = h->target_slot;
    *payload_out = payload;
    *payload_len_out = h->payload_size;
    boot_log("[ota] image layout: OTA wrapper hdr_ver=%u slot=%u payload=%lu B (rx total=%lu, crc %s)\r\n",
             (unsigned)h->hdr_version, (unsigned)h->target_slot, (unsigned long)h->payload_size,
             (unsigned long)total_len, ((h->flags & 1U) != 0U) ? "checked" : "skipped");
    return true;
}
