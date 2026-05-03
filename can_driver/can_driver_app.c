/*
 * CAN 应用层：覆盖 Cube weak 的 FDCAN 发送线程；TX 队列与各口业务分区启动。
 * FDCAN1：板级 CAN + TX 队列 + CANopen（CAN_PORT_1）主循环与队列出队发送。
 * FDCAN2：板级 CAN（幂等）+ 简易 NMT；SDO 测试序列在 can_service。
 */
#include "can_driver_app.h"

#include "board_can.h"
#include "can_app_rx.h"
#include "can_driver.h"
#include "can_driver_log.h"
#include "co_dwt_trace.h"
#include "can_service.h"
#include "can_types.h"
#include "canopen_stage1.h"
#include "od_ext_registry.h"
#include "main.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "queue.h"
#include "task.h"

#include <string.h>

#ifndef CAN_DRIVER_APP_TX_QUEUE_DEPTH
#define CAN_DRIVER_APP_TX_QUEUE_DEPTH 24U
#endif

#ifndef CAN_DRIVER_APP_RX_QUEUE_DEPTH
#define CAN_DRIVER_APP_RX_QUEUE_DEPTH 32U
#endif

#ifndef CAN_DRIVER_APP_CO_MASTER_NODE_ID
#define CAN_DRIVER_APP_CO_MASTER_NODE_ID 10U
#endif

#ifndef CAN_DRIVER_APP_CO_MASTER_PERIOD_MS
#define CAN_DRIVER_APP_CO_MASTER_PERIOD_MS 2500U
#endif

#ifndef CAN_DRIVER_DIAG_CO_DT_WARN_MS
/** CO_process 调用周期间隙超过该值（ms，基于 osKernelSysTick）则打印，提示调度饿死 */
#define CAN_DRIVER_DIAG_CO_DT_WARN_MS 25U
#endif

#ifndef CAN_DRIVER_DIAG_CO_DT_WARN_LOG_INTERVAL_MS
/** CO tick gap 告警日志最小间隔（ms），避免高频刷串口进一步拖慢调度 */
#define CAN_DRIVER_DIAG_CO_DT_WARN_LOG_INTERVAL_MS 2000U
#endif

#ifndef CAN_DRIVER_DIAG_PERIOD_MS
/** 周期性 snap/fdcan/HWM；默认 5s，OTA 期间显著降低串口负载 */
#define CAN_DRIVER_DIAG_PERIOD_MS 5000U
#endif

#ifndef CAN_DRIVER_OTA_TRACE_PERIOD_MS
/** OTA 时延追踪日志间隔（ms） */
#define CAN_DRIVER_OTA_TRACE_PERIOD_MS 2000U
#endif

static QueueHandle_t s_tx_queue;
static QueueHandle_t s_rx_queue;
static TaskHandle_t s_fdcan1_send_task;
static volatile uint32_t s_trace_last_rx_ms;
static volatile uint32_t s_trace_last_co_enter_ms;
static volatile uint32_t s_trace_last_ack_ms;
static volatile uint32_t s_trace_last_rx_to_co_ms;
static volatile uint32_t s_trace_last_co_to_ack_ms;
static volatile uint32_t s_trace_last_rx_to_ack_ms;
static volatile uint32_t s_trace_max_rx_to_co_ms;
static volatile uint32_t s_trace_max_co_to_ack_ms;
static volatile uint32_t s_trace_max_rx_to_ack_ms;
static volatile uint32_t s_trace_rx_cnt;
static volatile uint32_t s_trace_ack_cnt;
static volatile uint32_t s_trace_last_ack_id;
static volatile uint32_t s_trace_last_ack_cs;
static volatile uint8_t s_trace_pending;

QueueHandle_t can_driver_app_tx_queue(void)
{
    return s_tx_queue;
}

QueueHandle_t can_driver_app_rx_queue(void)
{
    return s_rx_queue;
}

void can_driver_app_init(void)
{
#if CO_DWT_TRACE_ENABLE
    static uint8_t s_dwt_inited;
    if (s_dwt_inited == 0U) {
        s_dwt_inited = 1U;
        co_dwt_trace_init();
    }
#endif
#if CAN_DRIVER_LOG_ENABLE
    static uint8_t s_queue_sizes_logged;
    if (s_queue_sizes_logged == 0U) {
        s_queue_sizes_logged = 1U;
        can_driver_log_printf(
            "[can][init] queue plan: sizeof(can_frame_t)=%lu sizeof(tx_mail)=%lu sizeof(rx_mail)=%lu "
            "depth TX=%lu RX=%lu heap_free=%lu B\r\n",
            (unsigned long)sizeof(can_frame_t), (unsigned long)sizeof(can_driver_tx_mail_t),
            (unsigned long)sizeof(can_driver_rx_mail_t), (unsigned long)CAN_DRIVER_APP_TX_QUEUE_DEPTH,
            (unsigned long)CAN_DRIVER_APP_RX_QUEUE_DEPTH, (unsigned long)xPortGetFreeHeapSize());
#if defined(INCLUDE_xPortGetMinimumEverFreeHeapSize) && (INCLUDE_xPortGetMinimumEverFreeHeapSize != 0)
        can_driver_log_printf("[can][init] heap minEver(before queues)=%lu B\r\n",
                              (unsigned long)xPortGetMinimumEverFreeHeapSize());
#endif
    }
#endif

    if (s_tx_queue == NULL) {
        s_tx_queue = xQueueCreate((UBaseType_t)CAN_DRIVER_APP_TX_QUEUE_DEPTH, sizeof(can_driver_tx_mail_t));
        if (s_tx_queue == NULL) {
#if CAN_DRIVER_LOG_ENABLE
            can_driver_log_printf(
                "[can][init] FATAL: TX xQueueCreate failed depth=%lu item_sz=%lu B heap_free=%lu B "
                "(SDO will fail if TX path breaks; check configTOTAL_HEAP_SIZE)\r\n",
                (unsigned long)CAN_DRIVER_APP_TX_QUEUE_DEPTH, (unsigned long)sizeof(can_driver_tx_mail_t),
                (unsigned long)xPortGetFreeHeapSize());
#if defined(INCLUDE_xPortGetMinimumEverFreeHeapSize) && (INCLUDE_xPortGetMinimumEverFreeHeapSize != 0)
            can_driver_log_printf("[can][init] heap minEver=%lu B\r\n",
                                  (unsigned long)xPortGetMinimumEverFreeHeapSize());
#endif
#endif
            return;
        }
        can_driver_set_tx_queue(s_tx_queue);
#if CAN_DRIVER_LOG_ENABLE
        can_driver_log_printf("[can][init] TX queue OK heap_free=%lu B\r\n",
                              (unsigned long)xPortGetFreeHeapSize());
#endif
    }

    if (s_rx_queue == NULL) {
        s_rx_queue = xQueueCreate((UBaseType_t)CAN_DRIVER_APP_RX_QUEUE_DEPTH, sizeof(can_driver_rx_mail_t));
        if (s_rx_queue == NULL) {
#if CAN_DRIVER_LOG_ENABLE
            can_driver_log_printf(
                "[can][init] FATAL: RX xQueueCreate failed depth=%lu item_sz=%lu B heap_free=%lu B "
                "(ISR will drop all RX; HB/TX may still work - increase heap or reduce queue depth)\r\n",
                (unsigned long)CAN_DRIVER_APP_RX_QUEUE_DEPTH, (unsigned long)sizeof(can_driver_rx_mail_t),
                (unsigned long)xPortGetFreeHeapSize());
#if defined(INCLUDE_xPortGetMinimumEverFreeHeapSize) && (INCLUDE_xPortGetMinimumEverFreeHeapSize != 0)
            can_driver_log_printf("[can][init] heap minEver=%lu B\r\n",
                                  (unsigned long)xPortGetMinimumEverFreeHeapSize());
#endif
#endif
            return;
        }
        can_driver_set_rx_queue(s_rx_queue);
#if CAN_DRIVER_LOG_ENABLE
        can_driver_log_printf("[can][init] RX queue OK drv_rx_reg=%u heap_free=%lu B\r\n",
                              (unsigned)can_driver_rx_queue_registered(), (unsigned long)xPortGetFreeHeapSize());
#endif
    }
}

void can_driver_app_co_master_tick(void)
{
    static uint32_t s_last_ms;
    static uint8_t s_phase;
    uint32_t now = HAL_GetTick();

    if ((now - s_last_ms) < CAN_DRIVER_APP_CO_MASTER_PERIOD_MS) {
        return;
    }
    s_last_ms = now;
    s_phase ^= 1U;

    can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.fd_format = 0U;
    f.id = 0x000U;
    f.dlc = 2U;
    f.data[0] = (s_phase != 0U) ? 0x80U : 0x01U;
    f.data[1] = (uint8_t)CAN_DRIVER_APP_CO_MASTER_NODE_ID;
    f.data[2] = 0U;
    f.data[3] = 0U;
    f.data[4] = 0U;
    f.data[5] = 0U;
    f.data[6] = 0U;
    f.data[7] = 0U;

    (void)can_service_send(CAN_PORT_2, &f);
}

void can_driver_app_kick_co_process(void)
{
    TaskHandle_t th = s_fdcan1_send_task;
    if (th != NULL) {
        xTaskNotifyGive(th);
    }
}

void can_driver_app_trace_rx_port1(uint32_t can_id)
{
#if CO_DWT_TRACE_ENABLE
    if ((can_id >= 0x600U) && (can_id <= 0x67FU)) {
        co_dwt_trace_rx_task_port1_sdo_c2s();
    }
#endif
    uint32_t now = HAL_GetTick();
    s_trace_last_rx_ms = now;
    s_trace_rx_cnt++;
    s_trace_pending = 1U;
}

void can_driver_app_trace_co_process_enter(void)
{
    uint32_t now = HAL_GetTick();
    s_trace_last_co_enter_ms = now;
    if (s_trace_pending != 0U) {
        uint32_t dt = now - s_trace_last_rx_ms;
        s_trace_last_rx_to_co_ms = dt;
        if (dt > s_trace_max_rx_to_co_ms) {
            s_trace_max_rx_to_co_ms = dt;
        }
    }
}

void can_driver_app_trace_sdo_tx(uint32_t can_id, uint8_t cs)
{
#if CO_DWT_TRACE_ENABLE
    co_dwt_trace_ack_sent();
#endif
    uint32_t now = HAL_GetTick();
    s_trace_last_ack_ms = now;
    s_trace_ack_cnt++;
    s_trace_last_ack_id = can_id & 0x7FFU;
    s_trace_last_ack_cs = (uint32_t)cs;

    if (s_trace_last_co_enter_ms != 0U) {
        uint32_t dt_co_ack = now - s_trace_last_co_enter_ms;
        s_trace_last_co_to_ack_ms = dt_co_ack;
        if (dt_co_ack > s_trace_max_co_to_ack_ms) {
            s_trace_max_co_to_ack_ms = dt_co_ack;
        }
    }

    if (s_trace_last_rx_ms != 0U) {
        uint32_t dt_rx_ack = now - s_trace_last_rx_ms;
        s_trace_last_rx_to_ack_ms = dt_rx_ack;
        if (dt_rx_ack > s_trace_max_rx_to_ack_ms) {
            s_trace_max_rx_to_ack_ms = dt_rx_ack;
        }
    }
    s_trace_pending = 0U;
}

/* 强符号覆盖 app_freertos.c 中的 __weak */
void FDCAN1_Send_Thread(void const *argument)
{
    (void)argument;

    can_driver_app_init();
    board_can_ports_init();
    canopen_stage1_init();
    s_fdcan1_send_task = xTaskGetCurrentTaskHandle();

    uint32_t co_tick_prev = osKernelSysTick();
    uint32_t co_gap_warn_prev_ms = HAL_GetTick();
    uint32_t diag_period_prev_ms = HAL_GetTick();
    uint32_t ota_trace_prev_ms = HAL_GetTick();
    for (;;) {
        uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));

        uint32_t co_now = osKernelSysTick();
        uint32_t co_dt_ms = co_now - co_tick_prev;
        if (co_dt_ms == 0U) {
            co_dt_ms = 1U;
        }
        co_tick_prev = co_now;

#if CAN_DRIVER_LOG_ENABLE
        if ((od_ext_registry_ota_session_active() == 0U) && (co_dt_ms > CAN_DRIVER_DIAG_CO_DT_WARN_MS)) {
            uint32_t warn_now_ms = HAL_GetTick();
            if ((warn_now_ms - co_gap_warn_prev_ms) >= CAN_DRIVER_DIAG_CO_DT_WARN_LOG_INTERVAL_MS) {
                co_gap_warn_prev_ms = warn_now_ms;
                can_driver_log_printf("[co][diag] CO tick gap dt_ms=%lu (typ ~1; starvation?)\r\n",
                                      (unsigned long)co_dt_ms);
            }
        }
#endif
#if CO_DWT_TRACE_ENABLE
        if (notified > 0U) {
            co_dwt_trace_co_enter_after_notify();
        }
#endif
        can_driver_app_trace_co_process_enter();

        canopen_stage1_process(co_dt_ms * 1000U);
#if CAN_DRIVER_LOG_ENABLE
        od_ext_registry_diag_co_alive(HAL_GetTick(), co_dt_ms);
#endif

#if CAN_DRIVER_LOG_ENABLE
        uint32_t wall_ms = HAL_GetTick();
        if ((wall_ms - diag_period_prev_ms) >= CAN_DRIVER_DIAG_PERIOD_MS) {
            diag_period_prev_ms = wall_ms;
            if (od_ext_registry_ota_session_active() == 0U) {
                can_driver_diag_log_periodic_summary();
                can_driver_t *fd1 = can_driver_from_port(CAN_PORT_1);
                if (fd1 != NULL) {
                    can_driver_log_fdcan_health(fd1);
                }
#if defined(INCLUDE_uxTaskGetStackHighWaterMark) && (INCLUDE_uxTaskGetStackHighWaterMark != 0)
                can_driver_log_printf("[can][diag] stack HWM FDCAN1_Send=%lu words\r\n",
                                      (unsigned long)uxTaskGetStackHighWaterMark(NULL));
#endif
            }
        }
        if ((wall_ms - ota_trace_prev_ms) >= CAN_DRIVER_OTA_TRACE_PERIOD_MS) {
            ota_trace_prev_ms = wall_ms;
            if (od_ext_registry_ota_session_active() != 0U) {
#if CO_DWT_TRACE_ENABLE
                uint32_t dwt_li_sr, dwt_li_rc, dwt_li_ca, dwt_li_sa;
                uint32_t dwt_mx_sr, dwt_mx_rc, dwt_mx_ca, dwt_mx_sa;
                co_dwt_trace_get_last(&dwt_li_sr, &dwt_li_rc, &dwt_li_ca, &dwt_li_sa);
                co_dwt_trace_get_max(&dwt_mx_sr, &dwt_mx_rc, &dwt_mx_ca, &dwt_mx_sa);
#endif
                can_driver_log_printf(
#if CO_DWT_TRACE_ENABLE
                    "[co][ota][trace] rx=%lu ack=%lu last(ms):rx->co=%lu co->ack=%lu rx->ack=%lu max=%lu/%lu/%lu "
                    "last_ack=0x%03lX cs=0x%02lX "
                    "dwt_last[isr->rx=%lu rx->co=%lu co->q=%lu isr->hw=%lu] "
                    "dwt_max[isr->rx=%lu rx->co=%lu co->q=%lu isr->hw=%lu]\r\n",
#else
                    "[co][ota][trace] rx=%lu ack=%lu last(ms):rx->co=%lu co->ack=%lu rx->ack=%lu max=%lu/%lu/%lu "
                    "last_ack=0x%03lX cs=0x%02lX\r\n",
#endif
                    (unsigned long)s_trace_rx_cnt, (unsigned long)s_trace_ack_cnt,
                    (unsigned long)s_trace_last_rx_to_co_ms, (unsigned long)s_trace_last_co_to_ack_ms,
                    (unsigned long)s_trace_last_rx_to_ack_ms, (unsigned long)s_trace_max_rx_to_co_ms,
                    (unsigned long)s_trace_max_co_to_ack_ms, (unsigned long)s_trace_max_rx_to_ack_ms,
                    (unsigned long)s_trace_last_ack_id, (unsigned long)s_trace_last_ack_cs
#if CO_DWT_TRACE_ENABLE
                    ,
                    (unsigned long)dwt_li_sr, (unsigned long)dwt_li_rc, (unsigned long)dwt_li_ca,
                    (unsigned long)dwt_li_sa, (unsigned long)dwt_mx_sr, (unsigned long)dwt_mx_rc,
                    (unsigned long)dwt_mx_ca, (unsigned long)dwt_mx_sa
#endif
                );
            }
        }
#endif

        QueueHandle_t q = can_driver_app_tx_queue();
        if (q != NULL) {
            can_driver_tx_mail_t mail;
            while (xQueueReceive(q, &mail, 0) == pdTRUE) {
                can_driver_t *drv = can_driver_from_port(mail.port);
                if (drv != NULL) {
                    (void)can_driver_send_to_hw(drv, &mail.frame);
                }
            }
        }
    }
}

void FDCAN2_Send_Thread(void const *argument)
{
    (void)argument;

    can_driver_app_init();
    board_can_ports_init();

    static uint8_t s_logged_1017_ok;
    static uint8_t s_logged_nmt3_ok;
    static uint8_t s_logged_target1_all;

    for (;;) {
        if (can_service_suppress_co_master_tick() == 0U) {
            can_driver_app_co_master_tick();
        }
        can_service_sdo_goal1_reads_tick();
        can_service_sdo_1017_rw_tick();
        can_service_nmt_step3_tick();
        if ((s_logged_1017_ok == 0U) && (can_service_sdo_1017_rw_ok() != 0U)) {
            s_logged_1017_ok = 1U;
            can_driver_log_printf("TARGET1 step2: 0x1017 write+read OK (value=%u ms)\r\n",
                                  (unsigned)CAN_SVC_SDO_1017_WRITE_VALUE);
        }
        if ((s_logged_nmt3_ok == 0U) && (can_service_nmt_step3_ok() != 0U)) {
            s_logged_nmt3_ok = 1U;
            can_driver_log_printf("TARGET1 step3: NMT PreOp->Op->Stop->Op OK (HB 7F/05/04/05)\r\n");
        }
        if ((s_logged_target1_all == 0U) && (can_service_target1_all_ok() != 0U)) {
            s_logged_target1_all = 1U;
            can_driver_log_printf("TARGET1: ALL OK (goal1 SDO read + 1017 rw + NMT3)\r\n");
        }
        osDelay(10);
    }
}

void FDCAN1_Recieve_Thread(void const *argument)
{
    (void)argument;

    can_driver_app_init();
    board_can_ports_init();

    uint32_t recv_diag_prev_ms = HAL_GetTick();

    for (;;) {
        QueueHandle_t q = can_driver_app_rx_queue();
        if (q == NULL) {
            osDelay(10);
            continue;
        }

        can_driver_rx_mail_t mail;
        if (xQueueReceive(q, &mail, portMAX_DELAY) != pdTRUE) {
            continue;
        }

#if CAN_DRIVER_LOG_ENABLE && defined(INCLUDE_uxTaskGetStackHighWaterMark) \
    && (INCLUDE_uxTaskGetStackHighWaterMark != 0)
        uint32_t rw = HAL_GetTick();
        if ((rw - recv_diag_prev_ms) >= CAN_DRIVER_DIAG_PERIOD_MS) {
            recv_diag_prev_ms = rw;
            if (od_ext_registry_ota_session_active() == 0U) {
                can_driver_log_printf("[can][diag] stack HWM FDCAN1_Rx=%lu words\r\n",
                                      (unsigned long)uxTaskGetStackHighWaterMark(NULL));
            }
        }
#endif

        can_driver_t *drv = can_driver_from_port(mail.port);
#if CAN_DRIVER_LOG_RX
        can_driver_log_rx(mail.port, &mail.frame);
#endif
        if (drv != NULL) {
            can_app_on_rx(drv, &mail.frame);
        }
    }
}

void FDCAN2_Recieve_Thread(void const *argument)
{
    (void)argument;
    /* 全端口 RX 由 FDCAN1_Recieve_Thread 统一出队；本线程占位避免改 Cube 线程表 */
    for (;;) {
        osDelay(1000);
    }
}
