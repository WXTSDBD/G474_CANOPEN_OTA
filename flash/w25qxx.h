/*
 * w25qxx.h — Winbond W25Q 系列 SPI NOR 驱动（HAL SPI + GPIO 片选）。
 * 硬件须与 CubeMX 中 SPI / CS 一致；仅改本文件宏即可换引脚。
 */
#ifndef __W25QXX_H
#define __W25QXX_H

#include "stm32g4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include "spi.h"

#define W25QXX_SPI_HANDLE     (&hspi1)
#define W25QXX_CS_PORT        (GPIOA)
#define W25QXX_CS_PIN         (GPIO_PIN_4)
#define W25QXX_USE_DMA        0 /* 0：轮询；1：DMA（未接） */

#define W25Q80     0XEF13
#define W25Q16     0XEF14
#define W25Q32     0XEF15
#define W25Q64     0XEF16
#define W25Q128    0XEF17

#define W25X_WriteEnable        0x06
#define W25X_WriteDisable       0x04
#define W25X_ReadStatusReg      0x05
#define W25X_WriteStatusReg     0x01
#define W25X_ReadData           0x03
#define W25X_FastReadData       0x0B
#define W25X_FastReadDual       0x3B
#define W25X_PageProgram        0x02
#define W25X_BlockErase         0xD8
#define W25X_SectorErase        0x20
#define W25X_ChipErase          0xC7
#define W25X_PowerDown          0xB9
#define W25X_ReleasePowerDown   0xAB
#define W25X_DeviceID           0xAB
#define W25X_ManufactDeviceID   0x90
#define W25X_JedecDeviceID      0x9F

#define W25QXX_PAGE_SIZE        256
#define W25QXX_SECTOR_SIZE      4096
#define W25QXX_TIMEOUT    1000

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef      *cs_port;
    uint16_t           cs_pin;
    uint16_t           flash_id; // W25QXX_ReadID 结果，如 W25Q128=0xEF17
} W25QXX_Handle;

extern W25QXX_Handle hflash;

/* 填充 hflash 句柄并调用 W25QXX_Init */
uint8_t W25QXX_Init_Device(void);

uint8_t     W25QXX_Init(W25QXX_Handle *hflash);
uint16_t    W25QXX_ReadID(W25QXX_Handle *hflash);
uint8_t     W25QXX_ReadSR(W25QXX_Handle *hflash);
void        W25QXX_Write_SR(W25QXX_Handle *hflash, uint8_t sr);
void        W25QXX_Write_Enable(W25QXX_Handle *hflash);
void        W25QXX_Write_Disable(W25QXX_Handle *hflash);

/* ReadAddr：24bit 字节地址；NumByteToRead：单次≤65535（HAL 参数宽度） */
void        W25QXX_Read(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t ReadAddr, uint16_t NumByteToRead);
void        W25QXX_Write(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);

/* Fast path: write to an erased region (all 0xFF). Does not read/merge sectors. */
void        W25QXX_Write_Erased(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);

/* SectorAddr：扇区号（从 0 起），内部换算为字节地址 = SectorAddr * 4096 */
void        W25QXX_Erase_Sector(W25QXX_Handle *hflash, uint32_t SectorAddr);
void        W25QXX_Erase_Chip(W25QXX_Handle *hflash);

void        W25QXX_Wait_Busy(W25QXX_Handle *hflash);

void        W25QXX_PowerDown(W25QXX_Handle *hflash);
void        W25QXX_WakeUp(W25QXX_Handle *hflash);

#endif /* __W25QXX_H */
