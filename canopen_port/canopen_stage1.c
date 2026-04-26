/*
 * 阶段 1+2：CO_new -> CO_CANinit -> CO_LSSinit -> CO_CANopenInit -> CO_CANopenInitPDO；
 * 主循环调用 canopen_stage1_process。0x7F0 测试发送已关闭（tick_test_send 为空）。
 */
#include "canopen_stage1.h"

#include "301/CO_driver.h"
#include "OD_Min.h"
#include "co_hw_handle.h"
#include "can_driver_log.h"
#include "FreeRTOS.h"
#include "task.h"

void OD_alias_init(void);

#ifndef CANOPEN_STAGE1_PORT
#define CANOPEN_STAGE1_PORT CAN_PORT_1
#endif

#ifndef CANOPEN_STAGE1_BITRATE_KBD
#define CANOPEN_STAGE1_BITRATE_KBD 125U
#endif

#ifndef CANOPEN_NODE_ID
#define CANOPEN_NODE_ID 10U
#endif

#ifndef CANOPEN_HEARTBEAT_MS
#define CANOPEN_HEARTBEAT_MS 1000U
#endif

#define NMT_CONTROL                                                                                                    \
    CO_NMT_STARTUP_TO_OPERATIONAL | CO_NMT_ERR_ON_ERR_REG | CO_ERR_REG_GENERIC_ERR | CO_ERR_REG_COMMUNICATION
#define FIRST_HB_TIME_MS        500U
#define SDO_SRV_TIMEOUT_TIME_MS 1000U
#define SDO_CLI_TIMEOUT_TIME_MS 500U
#define SDO_CLI_BLOCK           false

static co_hw_handle_t s_hw;
static CO_t *s_co;
static uint8_t s_init_ok;
static uint8_t s_pending_node_id;
static uint16_t s_pending_bitrate;

/* example OD 中 1017 在 OD_PERSIST_COMM，常为 0：写入并同步 NMT，便于总线上看到周期 Heartbeat */
static void apply_default_heartbeat_if_zero(void)
{
    if (s_co == NULL || s_co->NMT == NULL) {
        return;
    }
    if (OD_Min_PERSIST_COMM.x1017_producerHeartbeatTime != 0U) {
        return;
    }
    OD_Min_PERSIST_COMM.x1017_producerHeartbeatTime = CANOPEN_HEARTBEAT_MS;
    s_co->NMT->HBproducerTime_us = (uint32_t)CANOPEN_HEARTBEAT_MS * 1000U;
    if (s_co->NMT->HBproducerTimer > s_co->NMT->HBproducerTime_us) {
        s_co->NMT->HBproducerTimer = s_co->NMT->HBproducerTime_us;
    }
}

void canopen_stage1_init(void)
{
    uint32_t heap_used = 0U;
    CO_ReturnError_t err;
    uint32_t err_info = 0U;
    static uint8_t s_logged_once;

    OD_alias_init();

    s_init_ok = 0U;
    s_hw.port = CANOPEN_STAGE1_PORT;
    s_pending_node_id = (uint8_t)CANOPEN_NODE_ID;
    s_pending_bitrate = CANOPEN_STAGE1_BITRATE_KBD;

    if (s_logged_once == 0U) {
        size_t free_heap = xPortGetFreeHeapSize();
#if defined(INCLUDE_uxTaskGetStackHighWaterMark) && (INCLUDE_uxTaskGetStackHighWaterMark != 0)
        UBaseType_t hwm_words = uxTaskGetStackHighWaterMark(NULL);
        can_driver_log_printf("[co] stage1 init: FreeRTOS heap free=%lu B, stackHWM=%lu words\r\n",
                              (unsigned long)free_heap, (unsigned long)hwm_words);
#else
        can_driver_log_printf("[co] stage1 init: FreeRTOS heap free=%lu B\r\n", (unsigned long)free_heap);
#endif
#if defined(INCLUDE_xPortGetMinimumEverFreeHeapSize) && (INCLUDE_xPortGetMinimumEverFreeHeapSize != 0)
        can_driver_log_printf("[co] stage1 init: FreeRTOS heap minEver=%lu B\r\n",
                              (unsigned long)xPortGetMinimumEverFreeHeapSize());
#endif
    }

    s_co = CO_new(NULL, &heap_used);
    if (s_co == NULL) {
        if (s_logged_once == 0U) {
            s_logged_once = 1U;
            can_driver_log_printf("[co] stage1 init: CO_new failed (heap_used=%lu)\r\n", (unsigned long)heap_used);
            can_driver_log_printf("[co] stage1 init: FreeRTOS heap free now=%lu B, minEver=%lu B\r\n",
                                  (unsigned long)xPortGetFreeHeapSize(),
#if defined(INCLUDE_xPortGetMinimumEverFreeHeapSize) && (INCLUDE_xPortGetMinimumEverFreeHeapSize != 0)
                                  (unsigned long)xPortGetMinimumEverFreeHeapSize()
#else
                                  0UL
#endif
            );
        }
        return;
    }

    s_co->CANmodule->CANnormal = false;
    CO_CANsetConfigurationMode(&s_hw);
    CO_CANmodule_disable(s_co->CANmodule);

    err = CO_CANinit(s_co, &s_hw, CANOPEN_STAGE1_BITRATE_KBD);
    if (err != CO_ERROR_NO) {
        if (s_logged_once == 0U) {
            s_logged_once = 1U;
            can_driver_log_printf("[co] stage1 init: CO_CANinit err=%d port=%u bitrate=%u\r\n", (int)err,
                                  (unsigned)s_hw.port, (unsigned)CANOPEN_STAGE1_BITRATE_KBD);
        }
        return;
    }

    {
        CO_LSS_address_t lss_address = {.identity = {.vendorID = OD_Min_PERSIST_COMM.x1018_identity.vendor_ID,
                                                     .productCode = OD_Min_PERSIST_COMM.x1018_identity.productCode,
                                                     .revisionNumber = OD_Min_PERSIST_COMM.x1018_identity.revisionNumber,
                                                     .serialNumber = OD_Min_PERSIST_COMM.x1018_identity.serialNumber}};
        err = CO_LSSinit(s_co, &lss_address, &s_pending_node_id, &s_pending_bitrate);
        if (err != CO_ERROR_NO) {
            if (s_logged_once == 0U) {
                s_logged_once = 1U;
                can_driver_log_printf("[co] stage1 init: CO_LSSinit err=%d node=%u bitrate=%u\r\n", (int)err,
                                      (unsigned)s_pending_node_id, (unsigned)s_pending_bitrate);
            }
            return;
        }
    }

    err = CO_CANopenInit(s_co, NULL, NULL, OD_Min, NULL, NMT_CONTROL, FIRST_HB_TIME_MS, SDO_SRV_TIMEOUT_TIME_MS,
                         SDO_CLI_TIMEOUT_TIME_MS, SDO_CLI_BLOCK, s_pending_node_id, &err_info);
    if (err != CO_ERROR_NO && err != CO_ERROR_NODE_ID_UNCONFIGURED_LSS) {
        if (s_logged_once == 0U) {
            s_logged_once = 1U;
            can_driver_log_printf("[co] stage1 init: CO_CANopenInit err=%d err_info=0x%08lX node=%u\r\n", (int)err,
                                  (unsigned long)err_info, (unsigned)s_pending_node_id);
        }
        return;
    }

    err = CO_CANopenInitPDO(s_co, s_co->em, OD_Min, s_pending_node_id, &err_info);
    if (err != CO_ERROR_NO && err != CO_ERROR_NODE_ID_UNCONFIGURED_LSS) {
        if (s_logged_once == 0U) {
            s_logged_once = 1U;
            can_driver_log_printf("[co] stage1 init: CO_CANopenInitPDO err=%d err_info=0x%08lX node=%u\r\n", (int)err,
                                  (unsigned long)err_info, (unsigned)s_pending_node_id);
        }
        return;
    }

    apply_default_heartbeat_if_zero();

    CO_CANsetNormalMode(s_co->CANmodule);
    s_init_ok = 1U;
    if (s_logged_once == 0U) {
        s_logged_once = 1U;
        can_driver_log_printf("[co] stage1 init OK: port=%u node=%u hb=%u ms\r\n", (unsigned)s_hw.port,
                              (unsigned)s_pending_node_id, (unsigned)OD_Min_PERSIST_COMM.x1017_producerHeartbeatTime);
    }
}

void canopen_stage1_process(uint32_t timeDifference_us)
{
    if ((s_init_ok == 0U) || (s_co == NULL)) {
        return;
    }
    if (timeDifference_us == 0U) {
        timeDifference_us = 1000U;
    }

    (void)CO_process(s_co, false, timeDifference_us, NULL);

#if ((CO_CONFIG_SYNC) & CO_CONFIG_SYNC_ENABLE)
    bool_t sync_was = CO_process_SYNC(s_co, timeDifference_us, NULL);
#else
    bool_t sync_was = false;
#endif
#if ((CO_CONFIG_PDO) & CO_CONFIG_RPDO_ENABLE)
    CO_process_RPDO(s_co, sync_was, timeDifference_us, NULL);
#endif
#if ((CO_CONFIG_PDO) & CO_CONFIG_TPDO_ENABLE)
    CO_process_TPDO(s_co, sync_was, timeDifference_us, NULL);
#endif
}

CO_t *canopen_stage1_co(void)
{
    return s_co;
}

uint8_t canopen_stage1_ready(void)
{
    return s_init_ok;
}

void canopen_stage1_tick_test_send(void)
{
    /* 阶段 2 由栈发 Heartbeat / Boot-up；不再发 0x7F0 测试帧。 */
}
