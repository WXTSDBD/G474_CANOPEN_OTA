/*
 * w25qxx.c — W25Q SPI Flash：读 ID、状态、页编程、按扇区擦除、带扇区合并的任意长度写。
 * SPI 单次时钟带重试；BUSY 轮询带超时（可返回错误），避免无限死等。
 */
#include "w25qxx.h"
#include <stdint.h>
#include <string.h>

W25QXX_Handle hflash;

#ifndef W25QXX_SPI_BYTE_RETRIES
#define W25QXX_SPI_BYTE_RETRIES 4U
#endif

static uint8_t  W25QXX_Write_Page(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);
static uint8_t  W25QXX_Write_NoCheck(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);

static uint8_t w25qxx_sector_buf[W25QXX_SECTOR_SIZE];

#define CS_LOW(H)   HAL_GPIO_WritePin((H)->cs_port, (H)->cs_pin, GPIO_PIN_RESET)
#define CS_HIGH(H)  HAL_GPIO_WritePin((H)->cs_port, (H)->cs_pin, GPIO_PIN_SET)

static uint8_t spi_txrx_byte(W25QXX_Handle *h, uint8_t tx, uint8_t *rx_out)
{
    uint8_t rx = 0xFF;

    for (uint32_t attempt = 0U; attempt < W25QXX_SPI_BYTE_RETRIES; attempt++) {
        if (HAL_SPI_TransmitReceive(h->hspi, &tx, &rx, 1, W25QXX_TIMEOUT) == HAL_OK) {
            if (rx_out != NULL) {
                *rx_out = rx;
            }
            return W25QXX_OK;
        }
    }
    if (rx_out != NULL) {
        *rx_out = 0xFF;
    }
    return W25QXX_ERR_SPI;
}

static uint8_t spi_transmit_only(W25QXX_Handle *h, const uint8_t *pTx, uint16_t len)
{
    /* HAL 部分版本 const 签名不一致，复制到局部可避免警告 */
    for (uint32_t attempt = 0U; attempt < W25QXX_SPI_BYTE_RETRIES; attempt++) {
        if (HAL_SPI_Transmit(h->hspi, (uint8_t *)(uintptr_t)pTx, len, W25QXX_TIMEOUT) == HAL_OK) {
            return W25QXX_OK;
        }
    }
    return W25QXX_ERR_SPI;
}

static uint8_t spi_read_seq(W25QXX_Handle *h, uint8_t *pRx, uint16_t len)
{
    static const uint8_t ff = 0xFF;

    for (uint16_t i = 0U; i < len; i++) {
        if (spi_txrx_byte(h, ff, &pRx[i]) != W25QXX_OK) {
            return W25QXX_ERR_SPI;
        }
    }
    return W25QXX_OK;
}

uint8_t W25QXX_Init_Device(void)
{
    hflash.hspi = W25QXX_SPI_HANDLE;
    hflash.cs_port = W25QXX_CS_PORT;
    hflash.cs_pin = W25QXX_CS_PIN;
    return W25QXX_Init(&hflash);
}

uint8_t W25QXX_Wait_Busy_ms(W25QXX_Handle *hflash, uint32_t timeout_ms)
{
    if (hflash == NULL || hflash->hspi == NULL) {
        return W25QXX_ERR_SPI;
    }

    uint32_t tick_start = HAL_GetTick();
    for (;;) {
        uint8_t sr = W25QXX_ReadSR(hflash);
        if ((sr & 0x01U) == 0U) {
            return W25QXX_OK;
        }
        if ((HAL_GetTick() - tick_start) > timeout_ms) {
            return W25QXX_ERR_BUSY_TIMEOUT;
        }
    }
}

void W25QXX_Wait_Busy(W25QXX_Handle *hflash)
{
    (void)W25QXX_Wait_Busy_ms(hflash, W25QXX_BUSY_DEFAULT_MS);
}

uint8_t W25QXX_ReadSR(W25QXX_Handle *hflash)
{
    uint8_t byte = 0xFF;

    if (hflash == NULL || hflash->hspi == NULL) {
        return 0xFF;
    }

    CS_LOW(hflash);
    if (spi_txrx_byte(hflash, W25X_ReadStatusReg, NULL) != W25QXX_OK) {
        CS_HIGH(hflash);
        return 0xFF;
    }
    if (spi_txrx_byte(hflash, 0xFFU, &byte) != W25QXX_OK) {
        CS_HIGH(hflash);
        return 0xFF;
    }
    CS_HIGH(hflash);
    return byte;
}

void W25QXX_Write_SR(W25QXX_Handle *hflash, uint8_t sr)
{
    CS_LOW(hflash);
    (void)spi_txrx_byte(hflash, W25X_WriteStatusReg, NULL);
    (void)spi_txrx_byte(hflash, sr, NULL);
    CS_HIGH(hflash);
}

void W25QXX_Write_Enable(W25QXX_Handle *hflash)
{
    CS_LOW(hflash);
    (void)spi_txrx_byte(hflash, W25X_WriteEnable, NULL);
    CS_HIGH(hflash);
}

void W25QXX_Write_Disable(W25QXX_Handle *hflash)
{
    CS_LOW(hflash);
    (void)spi_txrx_byte(hflash, W25X_WriteDisable, NULL);
    CS_HIGH(hflash);
}

uint16_t W25QXX_ReadID(W25QXX_Handle *hflash)
{
    uint16_t Temp = 0;

    if (hflash == NULL || hflash->hspi == NULL) {
        return 0U;
    }

    CS_LOW(hflash);
    if (spi_txrx_byte(hflash, 0x90, NULL) != W25QXX_OK) {
        CS_HIGH(hflash);
        return 0U;
    }
    (void)spi_txrx_byte(hflash, 0x00, NULL);
    (void)spi_txrx_byte(hflash, 0x00, NULL);
    (void)spi_txrx_byte(hflash, 0x00, NULL);
    uint8_t hi = 0, lo = 0;
    if (spi_txrx_byte(hflash, 0xFFU, &hi) != W25QXX_OK ||
        spi_txrx_byte(hflash, 0xFFU, &lo) != W25QXX_OK) {
        CS_HIGH(hflash);
        return 0U;
    }
    Temp = ((uint16_t)hi << 8) | (uint16_t)lo;
    CS_HIGH(hflash);
    return Temp;
}

uint8_t W25QXX_Init(W25QXX_Handle *hflash)
{
    if (hflash == NULL || hflash->hspi == NULL || hflash->cs_port == NULL) {
        return 1;
    }
    CS_HIGH(hflash);
    HAL_Delay(1);
    hflash->flash_id = W25QXX_ReadID(hflash);
    return 0;
}

void W25QXX_Read(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t ReadAddr, uint16_t NumByteToRead)
{
    if (hflash == NULL || hflash->hspi == NULL || pBuffer == NULL || NumByteToRead == 0U) {
        return;
    }

    CS_LOW(hflash);
    if (spi_txrx_byte(hflash, W25X_ReadData, NULL) != W25QXX_OK ||
        spi_txrx_byte(hflash, (uint8_t)(ReadAddr >> 16), NULL) != W25QXX_OK ||
        spi_txrx_byte(hflash, (uint8_t)(ReadAddr >> 8), NULL) != W25QXX_OK ||
        spi_txrx_byte(hflash, (uint8_t)ReadAddr, NULL) != W25QXX_OK) {
        CS_HIGH(hflash);
        memset(pBuffer, 0xFF, NumByteToRead);
        return;
    }
    if (spi_read_seq(hflash, pBuffer, NumByteToRead) != W25QXX_OK) {
        memset(pBuffer, 0xFF, NumByteToRead);
    }
    CS_HIGH(hflash);
}

static uint8_t W25QXX_Write_Page(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    uint8_t ec;

    W25QXX_Write_Enable(hflash);
    CS_LOW(hflash);
    ec = spi_txrx_byte(hflash, W25X_PageProgram, NULL);
    if (ec == W25QXX_OK) {
        ec = spi_txrx_byte(hflash, (uint8_t)(WriteAddr >> 16), NULL);
    }
    if (ec == W25QXX_OK) {
        ec = spi_txrx_byte(hflash, (uint8_t)(WriteAddr >> 8), NULL);
    }
    if (ec == W25QXX_OK) {
        ec = spi_txrx_byte(hflash, (uint8_t)WriteAddr, NULL);
    }
    if (ec == W25QXX_OK && NumByteToWrite != 0U) {
        ec = spi_transmit_only(hflash, pBuffer, NumByteToWrite);
    }
    CS_HIGH(hflash);
    if (ec != W25QXX_OK) {
        return ec;
    }
    return W25QXX_Wait_Busy_ms(hflash, W25QXX_BUSY_PAGE_MS);
}

static uint8_t W25QXX_Write_NoCheck(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    uint16_t pageremain;

    pageremain = (uint16_t)(W25QXX_PAGE_SIZE - (WriteAddr % W25QXX_PAGE_SIZE));
    if (NumByteToWrite <= pageremain) {
        pageremain = NumByteToWrite;
    }

    while (1) {
        uint8_t ec = W25QXX_Write_Page(hflash, pBuffer, WriteAddr, pageremain);
        if (ec != W25QXX_OK) {
            return ec;
        }
        if (NumByteToWrite == pageremain) {
            break;
        }
        pBuffer += pageremain;
        WriteAddr += pageremain;
        NumByteToWrite -= pageremain;
        if (NumByteToWrite > W25QXX_PAGE_SIZE) {
            pageremain = W25QXX_PAGE_SIZE;
        } else {
            pageremain = NumByteToWrite;
        }
    }
    return W25QXX_OK;
}

uint8_t W25QXX_Erase_Sector(W25QXX_Handle *hflash, uint32_t SectorAddr)
{
    uint32_t addr = SectorAddr * W25QXX_SECTOR_SIZE;
    uint8_t ec;

    if (hflash == NULL || hflash->hspi == NULL) {
        return W25QXX_ERR_SPI;
    }

    ec = W25QXX_Wait_Busy_ms(hflash, W25QXX_BUSY_PRE_MS);
    if (ec != W25QXX_OK) {
        return ec;
    }

    W25QXX_Write_Enable(hflash);

    ec = W25QXX_Wait_Busy_ms(hflash, W25QXX_BUSY_PRE_MS);
    if (ec != W25QXX_OK) {
        return ec;
    }

    CS_LOW(hflash);
    ec = spi_txrx_byte(hflash, W25X_SectorErase, NULL);
    if (ec == W25QXX_OK) {
        ec = spi_txrx_byte(hflash, (uint8_t)(addr >> 16), NULL);
    }
    if (ec == W25QXX_OK) {
        ec = spi_txrx_byte(hflash, (uint8_t)(addr >> 8), NULL);
    }
    if (ec == W25QXX_OK) {
        ec = spi_txrx_byte(hflash, (uint8_t)addr, NULL);
    }
    CS_HIGH(hflash);
    if (ec != W25QXX_OK) {
        return ec;
    }

    return W25QXX_Wait_Busy_ms(hflash, W25QXX_BUSY_ERASE_MS);
}

uint8_t W25QXX_Erase_Chip(W25QXX_Handle *hflash)
{
    uint8_t ec;

    if (hflash == NULL || hflash->hspi == NULL) {
        return W25QXX_ERR_SPI;
    }

    ec = W25QXX_Wait_Busy_ms(hflash, W25QXX_BUSY_PRE_MS);
    if (ec != W25QXX_OK) {
        return ec;
    }

    W25QXX_Write_Enable(hflash);

    ec = W25QXX_Wait_Busy_ms(hflash, W25QXX_BUSY_PRE_MS);
    if (ec != W25QXX_OK) {
        return ec;
    }

    CS_LOW(hflash);
    ec = spi_txrx_byte(hflash, W25X_ChipErase, NULL);
    CS_HIGH(hflash);
    if (ec != W25QXX_OK) {
        return ec;
    }

    return W25QXX_Wait_Busy_ms(hflash, W25QXX_BUSY_CHIP_MS);
}

uint8_t W25QXX_Write(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    uint32_t secpos;
    uint16_t secoff;
    uint16_t secremain;
    uint16_t i;

    if (hflash == NULL || pBuffer == NULL || NumByteToWrite == 0U) {
        return W25QXX_ERR_SPI;
    }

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

        uint8_t ec;

        if (i < secremain) {
            ec = W25QXX_Erase_Sector(hflash, secpos);
            if (ec != W25QXX_OK) {
                return ec;
            }
            for (i = 0; i < secremain; i++) {
                w25qxx_sector_buf[secoff + i] = pBuffer[i];
            }
            ec = W25QXX_Write_NoCheck(hflash, w25qxx_sector_buf, secpos * W25QXX_SECTOR_SIZE, W25QXX_SECTOR_SIZE);
        } else {
            ec = W25QXX_Write_NoCheck(hflash, pBuffer, WriteAddr, secremain);
        }

        if (ec != W25QXX_OK) {
            return ec;
        }

        if (NumByteToWrite == secremain) {
            break;
        }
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

    return W25QXX_OK;
}

uint8_t W25QXX_Write_Erased(W25QXX_Handle *hflash, uint8_t *pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    if (hflash == NULL || pBuffer == NULL || NumByteToWrite == 0U) {
        return W25QXX_ERR_SPI;
    }
    return W25QXX_Write_NoCheck(hflash, pBuffer, WriteAddr, NumByteToWrite);
}

void W25QXX_PowerDown(W25QXX_Handle *hflash)
{
    CS_LOW(hflash);
    (void)spi_txrx_byte(hflash, W25X_PowerDown, NULL);
    CS_HIGH(hflash);
    HAL_Delay(1);
}

void W25QXX_WakeUp(W25QXX_Handle *hflash)
{
    CS_LOW(hflash);
    (void)spi_txrx_byte(hflash, W25X_ReleasePowerDown, NULL);
    CS_HIGH(hflash);
    HAL_Delay(1);
}
