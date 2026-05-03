/**
 * @file product_config.h
 * @brief Product identity & application firmware version (edit only here for bumps).
 *
 * CAN FD 私有 OTA（`OTA_FD_PROTOCOL_ENABLE`）：默认已开启，见 `can_driver/can_config.h`；数据面 ID=`OTA_FD_RX_STD_ID`；可选每帧应答 ID=`OTA_FD_ACK_STD_ID`（`OTA_FD_ACK_ENABLE`）。
 * 若整包仅走 SDO/0x2010，可在工程选项里 `-DOTA_FD_PROTOCOL_ENABLE=0` 或编辑 `can_config.h`。
 */
#ifndef PRODUCT_CONFIG_H
#define PRODUCT_CONFIG_H

#define PRODUCT_CODE "APP"

#define PRODUCT_APP_VER_MAJOR 0
#define PRODUCT_APP_VER_MINOR 0
#define PRODUCT_APP_VER_PATCH 1

/** Pre-release tag: "A", "B", "RC", or "" for release build. */
#define PRODUCT_APP_PR_TAG "B"

/** Pre-release iteration; 0 with PRODUCT_APP_PR_TAG "" for release. */
#define PRODUCT_APP_PR_NUM 26

#define PRODUCT_STRINGIFY_(x) #x
#define PRODUCT_STRINGIFY(x)  PRODUCT_STRINGIFY_(x)

#define PRODUCT_APP_VERSION_CORE \
    PRODUCT_CODE " V" PRODUCT_STRINGIFY(PRODUCT_APP_VER_MAJOR) "." PRODUCT_STRINGIFY(PRODUCT_APP_VER_MINOR) "." \
        PRODUCT_STRINGIFY(PRODUCT_APP_VER_PATCH)

#if (PRODUCT_APP_PR_NUM > 0)
#define PRODUCT_APP_VERSION_STRING \
    PRODUCT_APP_VERSION_CORE "-" PRODUCT_APP_PR_TAG "." PRODUCT_STRINGIFY(PRODUCT_APP_PR_NUM)
#else
#define PRODUCT_APP_VERSION_STRING PRODUCT_APP_VERSION_CORE
#endif

#endif /* PRODUCT_CONFIG_H */
