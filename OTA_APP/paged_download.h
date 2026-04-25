/*
 * paged_download.h — 分页 UART OTA：16B 头 + 512B 页 + CRC + END，写入外部 SPI 一槽。
 * 目标槽由 boot_meta_t.ext_ota_staging_cursor 决定（成功后轮转）；线路上 slot 字段被忽略。
 * 线数据须为完整 .ota（首页偏移 0 为 OTA_IMAGE_MAGIC）；片内安装在下一次冷启动完成。
 */
#ifndef PAGED_DOWNLOAD_H
#define PAGED_DOWNLOAD_H

#include <stdint.h>

/* APP-side minimal download result type.
 * Bootloader has its own download.h; keep APP self-contained for milestone A/B. */
typedef enum {
    DOWNLOAD_OK = 0,
    DOWNLOAD_ERR_INVALID_ARG,
    DOWNLOAD_ERR_PAGED_HEADER,
    DOWNLOAD_ERR_PAGED_PAGE,
    DOWNLOAD_ERR_PAGED_END,
    DOWNLOAD_ERR_OTA_FLASH_FAILED,
} download_result_t;

#define OTA_PAGED_HDR_MAGIC (0x0FA470A2U)

#define OTA_PAGED_HDR_VERSION (2U)

#define OTA_PAGED_CMD_END (0xE5U) // 主机发完所有页后的单字节结束符

#define OTA_PAGED_ACK (0x06U)

#define OTA_PAGED_NACK (0x15U)

#pragma pack(push, 1)
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t slot;       // 主机填写，引导忽略；实际槽见 ext_ota_staging_cursor
    uint8_t reserved0;
    uint32_t bin_len;   // 完整 .ota 长度：32B 头 + payload；页数 = ceil(bin_len/512)
    uint32_t reserved1;
} ota_paged_hdr_t;
#pragma pack(pop)

typedef char ota_paged_hdr_size_chk[(sizeof(ota_paged_hdr_t) == 16U) ? 1 : -1];

/* page_buf：≥BOOT_OTA_PAGE_SIZE；slot_out：本次写入的外部 SPI 槽号 */
download_result_t download_paged_receive_and_program(uint8_t *page_buf, uint8_t *slot_out);

/* magic_le4：已读的 4 字节魔数；再收齐剩余 12B 头后继续会话 */
download_result_t download_paged_receive_after_magic_prefix(const uint8_t magic_le4[4], uint8_t *page_buf,
                                                              uint8_t *slot_out);

#endif /* PAGED_DOWNLOAD_H */
