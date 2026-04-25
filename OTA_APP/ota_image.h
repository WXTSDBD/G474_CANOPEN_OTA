/*
 * ota_image.h — UART OTA 镜像布局：可选 32B 封装头 + 裸应用程序二进制。
 * 线上总长：封装时为 sizeof(ota_image_header_t)+payload_size；裸 bin 时总长即 bin 长。
 */
#ifndef OTA_IMAGE_H
#define OTA_IMAGE_H

#include <stdbool.h>
#include <stdint.h>

#define OTA_IMAGE_MAGIC (0x0FA470A1U)

#define OTA_IMAGE_HEADER_VERSION (1U)

#define OTA_IMAGE_HEADER_SIZE (32U)

#pragma pack(push, 1)
typedef struct {
    uint32_t magic;
    uint16_t hdr_version;
    uint8_t target_slot; // 须为 0（片内槽 A）
    uint8_t flags;       // bit0=1 时须校验 payload_crc32
    uint32_t payload_size;
    uint32_t payload_crc32;
    uint8_t reserved[16];
} ota_image_header_t;
#pragma pack(pop)

typedef char ota_image_hdr_size_chk[(sizeof(ota_image_header_t) == OTA_IMAGE_HEADER_SIZE) ? 1 : -1];

/*
 * wrapped_out：是否识别为 .ota；target_slot_out：头内目标槽；
 * payload_out/payload_len_out：指向载荷与长度。魔数匹配但头非法时返回 false。
 */
bool ota_image_resolve(const uint8_t *buf, uint32_t total_len, bool *wrapped_out, uint8_t *target_slot_out,
                       const uint8_t **payload_out, uint32_t *payload_len_out);

#endif /* OTA_IMAGE_H */
