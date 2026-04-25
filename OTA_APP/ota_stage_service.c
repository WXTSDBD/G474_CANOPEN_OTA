/**
 * @file ota_stage_service.c
 */
#include "ota_stage_service.h"

#include "app_meta.h"
#include "ext_ota_storage.h"
#include "ext_ota_layout.h"
#include "w25qxx.h"

extern W25QXX_Handle hflash;

#define OTA_W25_SECTOR_SZ (4096U)

bool ota_stage_service_begin(uint32_t ota_total_len, ota_stage_plan_t *out)
{
    if (out == NULL) {
        return false;
    }
    if (ota_total_len == 0U || ota_total_len > EXT_OTA_SLOT_SIZE) {
        return false;
    }

    out->slot = app_meta_ext_pick_staging_slot();
    out->total_len = ota_total_len;
    out->sectors = (ota_total_len + OTA_W25_SECTOR_SZ - 1U) / OTA_W25_SECTOR_SZ;
    return true;
}

bool ota_stage_service_write(const ota_stage_plan_t *plan, uint32_t off, const uint8_t *data, uint32_t len)
{
    if (plan == NULL || data == NULL || len == 0U) {
        return false;
    }
    if (plan->slot >= EXT_OTA_SLOT_COUNT) {
        return false;
    }
    if (off + len > plan->total_len) {
        return false;
    }
    return ExtOtaStorage_WriteErased(&hflash, plan->slot, off, data, len);
}

void ota_stage_service_finish_and_reset(const ota_stage_plan_t *plan)
{
    if (plan == NULL) {
        return;
    }
    app_meta_set_ext_pending_and_reset(plan->slot, plan->total_len);
}

