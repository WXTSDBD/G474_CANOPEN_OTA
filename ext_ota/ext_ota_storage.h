/*
 * ext_ota_storage.h — 外部 Flash OTA 槽 API（隔离 W25Q 驱动；换芯片主要改本目录 .c 与 w25qxx）。
 */
#ifndef EXT_OTA_STORAGE_H
#define EXT_OTA_STORAGE_H

#include "w25qxx.h"
#include <stdbool.h>
#include <stdint.h>

bool ExtOtaStorage_SlotValid(uint8_t slot_idx);

/* hf：W25 句柄；slot_idx：0..EXT_OTA_SLOT_COUNT-1，擦除该槽全部 4KB 扇区 */
bool ExtOtaStorage_EraseSlot(W25QXX_Handle *hf, uint8_t slot_idx);

/* offset：槽内字节偏移；data/len：写入缓冲与长度 */
bool ExtOtaStorage_Write(W25QXX_Handle *hf, uint8_t slot_idx, uint32_t offset, const uint8_t *data,
                         uint32_t len);

/* Fast path: for erased regions (OTA staging). Avoids sector read-modify-write. */
bool ExtOtaStorage_WriteErased(W25QXX_Handle *hf, uint8_t slot_idx, uint32_t offset, const uint8_t *data,
                               uint32_t len);

bool ExtOtaStorage_Read(W25QXX_Handle *hf, uint8_t slot_idx, uint32_t offset, uint8_t *data, uint32_t len);

/* abs_addr：芯片内绝对字节地址（用于 persist 区，不经槽号换算） */
bool ExtOtaStorage_EraseAbsSector(W25QXX_Handle *hf, uint32_t abs_addr);
bool ExtOtaStorage_WriteAbs(W25QXX_Handle *hf, uint32_t abs_addr, const uint8_t *data, uint32_t len);
bool ExtOtaStorage_ReadAbs(W25QXX_Handle *hf, uint32_t abs_addr, uint8_t *data, uint32_t len);

/* 对 slot0 整槽逐扇区擦写自检（慢，仅诊断）；需先 W25QXX_Init_Device() */
bool ExtOtaStorage_SelfTest(W25QXX_Handle *hf);

#endif /* EXT_OTA_STORAGE_H */
