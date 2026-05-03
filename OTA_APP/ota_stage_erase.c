/**
 * @file ota_stage_erase.c
 */
#include "ota_stage_erase.h"

#include "ext_ota_layout.h"
#include "ota_flash_trace.h"
#include "spi_flash_bus.h"
#include "uart_log.h"
#include "w25qxx.h"

#include "cmsis_os.h"

extern W25QXX_Handle hflash;

#define OTA_W25_SECTOR_SZ (4096U)

static uint8_t s_valid;
static uint8_t s_slot;
static uint32_t s_sector_total;
static uint32_t s_sector_idx;
static uint16_t s_inter_sector_delay_ms;

void ota_stage_erase_begin(const ota_stage_plan_t *plan)
{
    s_valid = 0U;
    s_slot = 0U;
    s_sector_total = 0U;
    s_sector_idx = 0U;
    s_inter_sector_delay_ms = 0U;

    if (plan == NULL) {
        return;
    }
    if (plan->slot >= EXT_OTA_SLOT_COUNT) {
        return;
    }

    s_valid = 1U;
    s_slot = plan->slot;
    s_sector_total = plan->sectors;
    s_sector_idx = 0U;
}

void ota_stage_erase_set_inter_sector_delay_ms(uint16_t ms)
{
    s_inter_sector_delay_ms = ms;
}

int ota_stage_erase_poll(void)
{
    if (s_valid == 0U) {
        return 1;
    }
    if (s_sector_idx >= s_sector_total) {
        return 1;
    }

    uint32_t base = ext_ota_slot_base(s_slot);
    uint32_t abs = base + s_sector_idx * OTA_W25_SECTOR_SZ;
    uint32_t sec = abs / OTA_W25_SECTOR_SZ;
#if OTA_FLASH_SPI_TRACE
    uint32_t t0 = HAL_GetTick();
    LOGI("[ota_flash] er lk+ idx=%lu/%lu w25_sec=%lu t=%lu\r\n", (unsigned long)(s_sector_idx + 1U),
         (unsigned long)s_sector_total, (unsigned long)sec, (unsigned long)t0);
#endif
    spi_flash_bus_lock();
#if OTA_FLASH_SPI_TRACE
    LOGI("[ota_flash] er pre Erase_Sector w25_sec=%lu t=%lu\r\n", (unsigned long)sec,
         (unsigned long)HAL_GetTick());
#endif
    uint8_t erw = W25QXX_Erase_Sector(&hflash, sec);
#if OTA_FLASH_SPI_TRACE
    LOGI("[ota_flash] er post Erase_Sector w25_sec=%lu er=%u t=%lu dt=%lu\r\n", (unsigned long)sec,
         (unsigned)erw, (unsigned long)HAL_GetTick(), (unsigned long)(HAL_GetTick() - t0));
#endif
    spi_flash_bus_unlock();
#if OTA_FLASH_SPI_TRACE
    LOGI("[ota_flash] er ulk idx=%lu/%lu t=%lu\r\n", (unsigned long)(s_sector_idx + 1U),
         (unsigned long)s_sector_total, (unsigned long)HAL_GetTick());
#endif

    if (erw != W25QXX_OK) {
        s_valid = 0U;
        return -1;
    }

    s_sector_idx++;

    if (s_inter_sector_delay_ms > 0U && (osKernelRunning() != 0)) {
        osDelay(s_inter_sector_delay_ms);
    }

    return (s_sector_idx >= s_sector_total) ? 1 : 0;
}

uint32_t ota_stage_erase_erased_count(void)
{
    return s_sector_idx;
}

uint32_t ota_stage_erase_sector_total(void)
{
    return s_sector_total;
}
