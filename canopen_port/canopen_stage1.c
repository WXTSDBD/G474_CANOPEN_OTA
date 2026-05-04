/*
 * 阶段 1+2：CO_new -> CO_CANinit -> CO_LSSinit -> CO_CANopenInit -> CO_CANopenInitPDO；
 * 主循环调用 canopen_stage1_process。0x7F0 测试发送已关闭（tick_test_send 为空）。
 */
#include "canopen_stage1.h"

#include "301/CO_driver.h"
#include "301/CO_NMT_Heartbeat.h"
#include "OD_for_402_20260504.h"
#include "co_hw_handle.h"
#include "can_driver.h"
#include "can_driver_log.h"
#include "co_diag.h"
#include "od_ext_registry.h"
#include "canopen_402_fsm.h"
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

/* No CO_NMT_STARTUP_TO_OPERATIONAL: stay in Pre-op after boot until NMT master sends Start (process PDO master-led). */
#define NMT_CONTROL CO_NMT_ERR_ON_ERR_REG | CO_ERR_REG_GENERIC_ERR | CO_ERR_REG_COMMUNICATION
#define FIRST_HB_TIME_MS        500U
#define SDO_SRV_TIMEOUT_TIME_MS 60000U
#define SDO_CLI_TIMEOUT_TIME_MS 500U
#define SDO_CLI_BLOCK           false

#ifndef CANOPEN_STAGE1_CO_TD_CAP_MS
/**
 * 传给 CO_process 的 timeDifference_us 上限（ms）。过大时会一次性推高 SDO 内部超时计数，
 * 易误触发 0x05040000；钳位可区分「调度 dt 毛刺」与真实长时间无帧。
 */
#define CANOPEN_STAGE1_CO_TD_CAP_MS 50U
#endif

volatile uint32_t co_diag_sdo_rx_busy_drop;
volatile uint32_t co_diag_sdo_seg_req_total;
volatile uint32_t co_diag_sdo_seg_rsp_total;
volatile uint32_t co_diag_sdo_abort_total;
volatile uint32_t co_diag_sdo_bad_dlc_drop;
volatile uint32_t co_diag_last_co_td_us_raw;
volatile uint32_t co_diag_last_co_td_us_applied;
volatile uint32_t co_diag_co_td_clamp_total;

static void co_diag_log_tick(void)
{
#if CAN_DRIVER_LOG_ENABLE
    static uint32_t s_last_busy_drop;
    uint32_t c = co_diag_sdo_rx_busy_drop;
    if (c != s_last_busy_drop) {
        can_driver_log_printf("[co][diag] SDO RX dropped (CANrxNew busy): +%lu total=%lu\r\n",
                              (unsigned long)(c - s_last_busy_drop), (unsigned long)c);
        s_last_busy_drop = c;
    }
#else
    (void)co_diag_sdo_rx_busy_drop;
#endif
}

static co_hw_handle_t s_hw;
static CO_t *s_co;
static uint8_t s_init_ok;
static uint8_t s_pending_node_id;
static uint16_t s_pending_bitrate;

/* OD 0x200B: NMT + TPDO1 snapshot for host SDO readback (updated each canopen_stage1_process). */
void canopen_stage1_refresh_comm_status_od(void)
{
    if (s_co == NULL) {
        return;
    }
    uint32_t v = 0U;
    if (s_co->NMT != NULL) {
        CO_NMT_internalState_t st = CO_NMT_getInternalState(s_co->NMT);
        v |= ((uint32_t)(uint8_t)st) & 0xFFU;
    }
    uint32_t cob = OD_for_402_20260504_PERSIST_COMM.x1800_TPDOCommunicationParameter.COB_IDUsedByTPDO;
    uint8_t flags = 0U;
    if ((s_co->NMT != NULL) && (CO_NMT_getInternalState(s_co->NMT) == CO_NMT_OPERATIONAL)) {
        flags |= 0x01U;
    }
    if ((cob & 0x80000000U) == 0U) {
        flags |= 0x02U;
    }
    v |= ((uint32_t)flags << 8);
    v |= (cob & 0x7FFU) << 16;
    OD_for_402_20260504_RAM.x200B_commStatus = v;
}

/* example OD 中 1017 在 OD_PERSIST_COMM，常为 0：写入并同步 NMT，便于总线上看到周期 Heartbeat */
static void apply_default_heartbeat_if_zero(void)
{
    if (s_co == NULL || s_co->NMT == NULL) {
        return;
    }
    if (OD_for_402_20260504_PERSIST_COMM.x1017_producerHeartbeatTime != 0U) {
        return;
    }
    OD_for_402_20260504_PERSIST_COMM.x1017_producerHeartbeatTime = CANOPEN_HEARTBEAT_MS;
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
        CO_LSS_address_t lss_address = {
            .identity = {.vendorID = OD_for_402_20260504_PERSIST_COMM.x1018_identity.vendor_ID,
                         .productCode = OD_for_402_20260504_PERSIST_COMM.x1018_identity.productCode,
                         .revisionNumber = OD_for_402_20260504_PERSIST_COMM.x1018_identity.revisionNumber,
                         .serialNumber = OD_for_402_20260504_PERSIST_COMM.x1018_identity.serialNumber}};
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

    err = CO_CANopenInit(s_co, NULL, NULL, OD_for_402_20260504, NULL, NMT_CONTROL, FIRST_HB_TIME_MS,
                         SDO_SRV_TIMEOUT_TIME_MS,
                         SDO_CLI_TIMEOUT_TIME_MS, SDO_CLI_BLOCK, s_pending_node_id, &err_info);
    if (err != CO_ERROR_NO && err != CO_ERROR_NODE_ID_UNCONFIGURED_LSS) {
        if (s_logged_once == 0U) {
            s_logged_once = 1U;
            can_driver_log_printf("[co] stage1 init: CO_CANopenInit err=%d err_info=0x%08lX node=%u\r\n", (int)err,
                                  (unsigned long)err_info, (unsigned)s_pending_node_id);
        }
        return;
    }

    err = CO_CANopenInitPDO(s_co, s_co->em, OD_for_402_20260504, s_pending_node_id, &err_info);
    if (err != CO_ERROR_NO && err != CO_ERROR_NODE_ID_UNCONFIGURED_LSS) {
        if (s_logged_once == 0U) {
            s_logged_once = 1U;
            can_driver_log_printf("[co] stage1 init: CO_CANopenInitPDO err=%d err_info=0x%08lX node=%u\r\n", (int)err,
                                  (unsigned long)err_info, (unsigned)s_pending_node_id);
        }
        return;
    }

    /* Register OD extensions (dynamic callbacks), e.g. 0x2010 data block */
    od_ext_registry_init(OD_for_402_20260504);

    canopen_402_fsm_init();

    apply_default_heartbeat_if_zero();

    CO_CANsetNormalMode(s_co->CANmodule);
    s_init_ok = 1U;
    if (s_logged_once == 0U) {
        s_logged_once = 1U;
        can_driver_log_printf("[co] stage1 init OK: port=%u node=%u hb=%u ms\r\n", (unsigned)s_hw.port,
                              (unsigned)s_pending_node_id, (unsigned)OD_for_402_20260504_PERSIST_COMM.x1017_producerHeartbeatTime);
    }
}

void canopen_stage1_process(uint32_t timeDifference_us)
{
    if ((s_init_ok == 0U) || (s_co == NULL)) {
        return;
    }
    uint32_t raw_us = timeDifference_us;
    if (raw_us == 0U) {
        raw_us = 1000U;
    }

    uint32_t cap_us = (uint32_t)CANOPEN_STAGE1_CO_TD_CAP_MS * 1000U;
    if (cap_us == 0U) {
        cap_us = raw_us;
    }
    uint32_t appl_us = raw_us;
    if (raw_us > cap_us) {
        appl_us = cap_us;
        co_diag_co_td_clamp_total++;
    }
    co_diag_last_co_td_us_raw = raw_us;
    co_diag_last_co_td_us_applied = appl_us;

    CO_NMT_reset_cmd_t co_reset = CO_process(s_co, false, appl_us, NULL);
    if ((co_reset == CO_RESET_COMM) || (co_reset == CO_RESET_APP)) {
        if (od_ext_registry_ota_session_active() == 0U) {
            canopen_402_fsm_apply_communication_reset();
        }
    }

#if ((CO_CONFIG_SYNC) & CO_CONFIG_SYNC_ENABLE)
    bool_t sync_was = CO_process_SYNC(s_co, appl_us, NULL);
#else
    bool_t sync_was = false;
#endif
#if ((CO_CONFIG_PDO) & CO_CONFIG_RPDO_ENABLE)
    CO_process_RPDO(s_co, sync_was, appl_us, NULL);
#endif
    /* 402 FSM after RPDO (fresh 6040), before TPDO (6041 in same cycle) */
    canopen_402_fsm_process(appl_us);
#if ((CO_CONFIG_PDO) & CO_CONFIG_TPDO_ENABLE)
    CO_process_TPDO(s_co, sync_was, appl_us, NULL);
#endif

    canopen_stage1_refresh_comm_status_od();

    /* Print OTA debug logs outside OD lock context */
    od_ext_registry_log_tick();
    if (od_ext_registry_ota_session_active() == 0U) {
        can_driver_diag_service();
        co_diag_log_tick();
    }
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
