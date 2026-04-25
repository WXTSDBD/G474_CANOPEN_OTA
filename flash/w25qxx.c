/*
 * w25qxx.c — W25Q SPI Flash：读 ID、状态、页编程、按扇区擦除、带扇区合并的任意长度写。
 */
#include "w25qxx.h"
#include <string.h>
W25QXX_Handle hflash;

/* 绑定全局 hflash 的 SPI/CS 并完成初始化 */
uint8_t W25QXX_Init_Device(void)
{
    hflash.hspi = W25QXX_SPI_HANDLE;
    hflash.cs_port = W25QXX_CS_PORT;
    hflash.cs_pin = W25QXX_CS_PIN;
    return W25QXX_Init(&hflash);
}

static uint8_t  SPI_ReadWriteByte(W25QXX_Handle *hflash, uint8_t TxData);
static void     SPI_Read_Bytes(W25QXX_Handle *hflash, uint8_t *pRx, uint16_t len);
static void     SPI_Write_Bytes(W25QXX_Handle *hflash, uint8_t *pTx, uint16_t len);
static void     W25QXX_Write_Page(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);
static void     W25QXX_Write_NoCheck(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);

/* 写路径读-改-写时用的整扇区缓存（4KB） */
static uint8_t  w25qxx_sector_buf[W25QXX_SECTOR_SIZE];

//--------------------------------------------------------------------------------
// 底层 SPI（HAL 阻塞）
//--------------------------------------------------------------------------------

static uint8_t SPI_ReadWriteByte(W25QXX_Handle *hflash, uint8_t TxData)
{
    uint8_t rxdata;
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(hflash->hspi, &TxData, &rxdata, 1, W25QXX_TIMEOUT);
    if (status != HAL_OK) {
        return 0;
    }
    return rxdata;
}

static void SPI_Read_Bytes(W25QXX_Handle *hflash, uint8_t *pRx, uint16_t len)
{
    uint8_t dummy = 0xFF;
    HAL_SPI_TransmitReceive(hflash->hspi, &dummy, pRx, len, W25QXX_TIMEOUT);
}

static void SPI_Write_Bytes(W25QXX_Handle *hflash, uint8_t *pTx, uint16_t len)
{
    HAL_SPI_Transmit(hflash->hspi, pTx, len, W25QXX_TIMEOUT);
}

#define CS_LOW()   HAL_GPIO_WritePin(hflash->cs_port, hflash->cs_pin, GPIO_PIN_RESET)
#define CS_HIGH()  HAL_GPIO_WritePin(hflash->cs_port, hflash->cs_pin, GPIO_PIN_SET)

/* 读状态寄存器 SR0；bit0 BUSY=1 表示正在忙 */
uint8_t W25QXX_ReadSR(W25QXX_Handle *hflash)
{
    uint8_t byte = 0;
    CS_LOW();
    SPI_ReadWriteByte(hflash, W25X_ReadStatusReg);
    byte = SPI_ReadWriteByte(hflash, 0xFF);
    CS_HIGH();
    return byte;
}

void W25QXX_Write_SR(W25QXX_Handle *hflash, uint8_t sr)
{
    CS_LOW();
    SPI_ReadWriteByte(hflash, W25X_WriteStatusReg);
    SPI_ReadWriteByte(hflash, sr);
    CS_HIGH();
}

void W25QXX_Write_Enable(W25QXX_Handle *hflash)
{
    CS_LOW();
    SPI_ReadWriteByte(hflash, W25X_WriteEnable);
    CS_HIGH();
}

void W25QXX_Write_Disable(W25QXX_Handle *hflash)
{
    CS_LOW();
    SPI_ReadWriteByte(hflash, W25X_WriteDisable);
    CS_HIGH();
}

/* 轮询 BUSY 直到空闲，最长约 500ms 防死等 */
void W25QXX_Wait_Busy(W25QXX_Handle *hflash)
{
    uint32_t tick_start = HAL_GetTick();
    while ((W25QXX_ReadSR(hflash) & 0x01) == 0x01) {
        if ((HAL_GetTick() - tick_start) > 500) {
            /* Diagnostic only: if this happens during OTA, flash may be stuck busy or SPI unstable. */
            uint8_t sr = W25QXX_ReadSR(hflash);
            break;
        }
    }
}

/* 0x90 读 Manufacturer/Device ID，返回高字节为 manufacturer 等 */
uint16_t W25QXX_ReadID(W25QXX_Handle *hflash)
{
    uint16_t Temp = 0;
    CS_LOW();
    SPI_ReadWriteByte(hflash, 0x90);
    SPI_ReadWriteByte(hflash, 0x00);
    SPI_ReadWriteByte(hflash, 0x00);
    SPI_ReadWriteByte(hflash, 0x00);
    Temp  = (uint16_t)SPI_ReadWriteByte(hflash, 0xFF) << 8;
    Temp |= (uint16_t)SPI_ReadWriteByte(hflash, 0xFF);
    CS_HIGH();
    return Temp;
}

/* 初始化：确认句柄，CS 拉高，读 ID 存入 flash_id */
uint8_t W25QXX_Init(W25QXX_Handle *hflash)
{
    if (!hflash || !hflash->hspi || !hflash->cs_port) {
        return 1;
    }
    CS_HIGH();
    HAL_Delay(1);
    hflash->flash_id = W25QXX_ReadID(hflash);
    return 0;
}

/* 标准读 0x03，24bit 地址 + 连续读 */
void W25QXX_Read(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t ReadAddr, uint16_t NumByteToRead)
{
    CS_LOW();
    SPI_ReadWriteByte(hflash, W25X_ReadData);
    SPI_ReadWriteByte(hflash, (uint8_t)(ReadAddr >> 16));
    SPI_ReadWriteByte(hflash, (uint8_t)(ReadAddr >> 8));
    SPI_ReadWriteByte(hflash, (uint8_t)ReadAddr);
    SPI_Read_Bytes(hflash, pBuffer, NumByteToRead);
    CS_HIGH();
}

/* 页编程 0x02，单页最多 256B，跨页由上层拆分 */
static void W25QXX_Write_Page(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    W25QXX_Write_Enable(hflash);
    CS_LOW();
    SPI_ReadWriteByte(hflash, W25X_PageProgram);
    SPI_ReadWriteByte(hflash, (uint8_t)(WriteAddr >> 16));
    SPI_ReadWriteByte(hflash, (uint8_t)(WriteAddr >> 8));
    SPI_ReadWriteByte(hflash, (uint8_t)WriteAddr);
    SPI_Write_Bytes(hflash, pBuffer, NumByteToWrite);
    CS_HIGH();
    W25QXX_Wait_Busy(hflash);
}

/* 已知目标区域为擦除态（全 0xFF）时的连续写，自动跨页 */
static void W25QXX_Write_NoCheck(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    uint16_t pageremain;
    pageremain = W25QXX_PAGE_SIZE - (WriteAddr % W25QXX_PAGE_SIZE);
    if (NumByteToWrite <= pageremain) {
        pageremain = NumByteToWrite;
    }

    while (1) {
        W25QXX_Write_Page(hflash, pBuffer, WriteAddr, pageremain);
        if (NumByteToWrite == pageremain) {
            break;
        } else {
            pBuffer += pageremain;
            WriteAddr += pageremain;
            NumByteToWrite -= pageremain;
            if (NumByteToWrite > W25QXX_PAGE_SIZE) {
                pageremain = W25QXX_PAGE_SIZE;
            } else {
                pageremain = NumByteToWrite;
            }
        }
    }
}

/* SectorAddr：扇区编号（0 起），内部乘以 4096 得到物理地址 */
void W25QXX_Erase_Sector(W25QXX_Handle *hflash, uint32_t SectorAddr)
{
    uint32_t addr = SectorAddr * W25QXX_SECTOR_SIZE;
    W25QXX_Write_Enable(hflash);
    W25QXX_Wait_Busy(hflash);
    CS_LOW();
    SPI_ReadWriteByte(hflash, W25X_SectorErase);
    SPI_ReadWriteByte(hflash, (uint8_t)(addr >> 16));
    SPI_ReadWriteByte(hflash, (uint8_t)(addr >> 8));
    SPI_ReadWriteByte(hflash, (uint8_t)addr);
    CS_HIGH();
    W25QXX_Wait_Busy(hflash);
}

void W25QXX_Erase_Chip(W25QXX_Handle *hflash)
{
    W25QXX_Write_Enable(hflash);
    W25QXX_Wait_Busy(hflash);
    CS_LOW();
    SPI_ReadWriteByte(hflash, W25X_ChipErase);
    CS_HIGH();
    W25QXX_Wait_Busy(hflash);
}

/* 任意长度写：按扇区读-比较-必要时擦除再合并写回 */
void W25QXX_Write(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    uint32_t secpos;
    uint16_t secoff;
    uint16_t secremain;
    uint16_t i;

    secpos = WriteAddr / W25QXX_SECTOR_SIZE;
    secoff = WriteAddr % W25QXX_SECTOR_SIZE;
    secremain = W25QXX_SECTOR_SIZE - secoff;

    if (NumByteToWrite <= secremain) {
        secremain = NumByteToWrite;
    }

    while (1) {
        W25QXX_Read(hflash, w25qxx_sector_buf, secpos * W25QXX_SECTOR_SIZE, W25QXX_SECTOR_SIZE);

        for (i = 0; i < secremain; i++) {
            if (w25qxx_sector_buf[secoff + i] != 0xFF) {
                break;
            }
        }

        if (i < secremain) {
            W25QXX_Erase_Sector(hflash, secpos);
            for (i = 0; i < secremain; i++) {
                w25qxx_sector_buf[secoff + i] = pBuffer[i];
            }
            W25QXX_Write_NoCheck(hflash, w25qxx_sector_buf, secpos * W25QXX_SECTOR_SIZE, W25QXX_SECTOR_SIZE);
        } else {
            W25QXX_Write_NoCheck(hflash, pBuffer, WriteAddr, secremain);
        }

        if (NumByteToWrite == secremain) {
            break;
        } else {
            secpos++;
            secoff = 0;
            pBuffer += secremain;
            WriteAddr += secremain;
            NumByteToWrite -= secremain;
            if (NumByteToWrite > W25QXX_SECTOR_SIZE) {
                secremain = W25QXX_SECTOR_SIZE;
            } else {
                secremain = NumByteToWrite;
            }
        }
    }
}

/* Fast path: write to an erased region (all 0xFF). */
void W25QXX_Write_Erased(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    if (hflash == NULL || pBuffer == NULL || NumByteToWrite == 0U) {
        return;
    }
    /* Caller must ensure destination bytes are 0xFF (erased) — typical for OTA staging after sector erase. */
    W25QXX_Write_NoCheck(hflash, pBuffer, WriteAddr, NumByteToWrite);
}

void W25QXX_PowerDown(W25QXX_Handle *hflash)
{
    CS_LOW();
    SPI_ReadWriteByte(hflash, W25X_PowerDown);
    CS_HIGH();
    HAL_Delay(1);
}

void W25QXX_WakeUp(W25QXX_Handle *hflash)
{
    CS_LOW();
    SPI_ReadWriteByte(hflash, W25X_ReleasePowerDown);
    CS_HIGH();
    HAL_Delay(1);
}
