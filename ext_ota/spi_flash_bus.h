/**
 * Recursive bus lock around all STM32 SPI1 accesses to Winbond NOR (same hspi1 CS).
 * Keep w25qxx.c untouched; wrappers call spi_flash_bus_lock()/unlock() per operation.
 *
 * Nested lock from the same RTOS task is allowed (recursive mutex).
 */
#ifndef SPI_FLASH_BUS_H
#define SPI_FLASH_BUS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void spi_flash_bus_lock(void);
void spi_flash_bus_unlock(void);

#ifdef __cplusplus
}
#endif

#endif /* SPI_FLASH_BUS_H */
