/**
 * @file ota_flash_trace.h
 * @brief Enable UART line logs around external SPI erase/write (CAN / UART OTA).
 *
 * Disable for production: -DOTA_FLASH_SPI_TRACE=0 on the compiler command line.
 */
#ifndef OTA_FLASH_TRACE_H
#define OTA_FLASH_TRACE_H

#ifndef OTA_FLASH_SPI_TRACE
#define OTA_FLASH_SPI_TRACE 1
#endif

#endif /* OTA_FLASH_TRACE_H */
