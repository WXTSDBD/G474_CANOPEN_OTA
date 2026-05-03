/*
 * STM32 HAL FDCAN；TX 在 RTOS 调度运行后可经队列异步发送（can_driver_app）。
 */
#include "can_driver.h"
#include <string.h>
#include "can_driver_log.h"
#include "co_dwt_trace.h"
#include "co_diag.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

struct can_driver {
    FDCAN_HandleTypeDef *hfdcan;
    uint8_t              instance;
    FDCAN_TxHeaderTypeDef tx_header;
    uint8_t               tx_data[CAN_FRAME_MAX_DLC];
    can_driver_rx_callback_t rx_callback;
};

struct can_driver s_drivers[CAN_PORT_COUNT];

static QueueHandle_t s_can_tx_queue;
static QueueHandle_t s_can_rx_queue;

/* ISR / 任务上下文累加，由 can_driver_diag_service() 打印变化 */
static volatile uint32_t s_rx_isr_queue_drop[CAN_PORT_COUNT];
static volatile uint32_t s_tx_queue_drop[CAN_PORT_COUNT];

#ifndef CAN_DRIVER_DIAG_RX_QUEUE_WARN
#define CAN_DRIVER_DIAG_RX_QUEUE_WARN 24U
#endif

void can_driver_set_tx_queue(void *queue_handle)
{
    s_can_tx_queue = (QueueHandle_t)queue_handle;
}

void can_driver_set_rx_queue(void *queue_handle)
{
    s_can_rx_queue = (QueueHandle_t)queue_handle;
}

static uint32_t dlc_to_hal(uint8_t dlc)
{
    static const uint32_t map[9] = {
        FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3,
        FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7,
        FDCAN_DLC_BYTES_8,
    };
    if (dlc > 8U) {
        dlc = 8U;
    }
    return map[dlc];
}

/** HAL RxHeader.DataLength 编码 → 实际数据字节数（0..64） */
static uint8_t hal_rx_dlc_to_payload_bytes(uint32_t hal_dlc)
{
    switch (hal_dlc) {
        case FDCAN_DLC_BYTES_0:
            return 0U;
        case FDCAN_DLC_BYTES_1:
            return 1U;
        case FDCAN_DLC_BYTES_2:
            return 2U;
        case FDCAN_DLC_BYTES_3:
            return 3U;
        case FDCAN_DLC_BYTES_4:
            return 4U;
        case FDCAN_DLC_BYTES_5:
            return 5U;
        case FDCAN_DLC_BYTES_6:
            return 6U;
        case FDCAN_DLC_BYTES_7:
            return 7U;
        case FDCAN_DLC_BYTES_8:
            return 8U;
        case FDCAN_DLC_BYTES_12:
            return 12U;
        case FDCAN_DLC_BYTES_16:
            return 16U;
        case FDCAN_DLC_BYTES_20:
            return 20U;
        case FDCAN_DLC_BYTES_24:
            return 24U;
        case FDCAN_DLC_BYTES_32:
            return 32U;
        case FDCAN_DLC_BYTES_48:
            return 48U;
        case FDCAN_DLC_BYTES_64:
            return 64U;
        default:
            return 0U;
    }
}

int can_driver_init(can_driver_t **out_drv, FDCAN_HandleTypeDef *hfdcan, uint8_t instance)
{
    if (out_drv == NULL || hfdcan == NULL || instance >= CAN_PORT_COUNT) {
        return -1;
    }

    struct can_driver *d = &s_drivers[instance];
    memset(d, 0, sizeof(*d));
    d->hfdcan = hfdcan;
    d->instance = instance;
    *out_drv = (can_driver_t *)d;

    FDCAN_FilterTypeDef sFilterConfig = {
        .IdType       = FDCAN_STANDARD_ID,
        .FilterIndex  = 0,
        .FilterType   = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1    = 0x0000,
        .FilterID2    = 0x0000,
    };
    if (HAL_FDCAN_ConfigFilter(hfdcan, &sFilterConfig) != HAL_OK) {
        return -1;
    }

    HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                 FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

    if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
        return -1;
    }

    if (HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        return -1;
    }

    d->tx_header.IdType              = FDCAN_STANDARD_ID;
    d->tx_header.TxFrameType         = FDCAN_DATA_FRAME;
    d->tx_header.DataLength          = FDCAN_DLC_BYTES_8;
    d->tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    d->tx_header.BitRateSwitch       = FDCAN_BRS_OFF;
    d->tx_header.FDFormat            = FDCAN_CLASSIC_CAN;
    d->tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    d->tx_header.MessageMarker       = 0x00U;

    return 0;
}

int can_driver_send_to_hw(can_driver_t *drv, const can_frame_t *frame)
{
    if (drv == NULL || frame == NULL || frame->dlc > 8U) {
        return -1;
    }

    struct can_driver *d = (struct can_driver *)drv;
    memset(d->tx_data, 0, sizeof(d->tx_data));
    memcpy(d->tx_data, frame->data, frame->dlc <= 8U ? frame->dlc : 8U);

    d->tx_header.Identifier = frame->id;
    d->tx_header.DataLength = dlc_to_hal(frame->dlc);

    HAL_StatusTypeDef st = HAL_FDCAN_AddMessageToTxFifoQ(d->hfdcan, &d->tx_header, d->tx_data);
#if CO_DWT_TRACE_ENABLE
    if ((st == HAL_OK) && (d->instance == (uint8_t)CAN_PORT_1) && (frame->id >= 0x580U)
        && (frame->id <= 0x5FFU)) {
        co_dwt_trace_sdo_hw_tx_done_port1(frame->id, frame->data[0]);
    }
#endif
    if (st != HAL_OK) {
        static uint8_t s_tx_fail_logged[CAN_PORT_COUNT];
        uint8_t idx = d->instance;
        if (idx < CAN_PORT_COUNT && s_tx_fail_logged[idx] == 0U) {
            s_tx_fail_logged[idx] = 1U;
            uint32_t e = HAL_FDCAN_GetError(d->hfdcan);
            FDCAN_ProtocolStatusTypeDef ps;
            (void)HAL_FDCAN_GetProtocolStatus(d->hfdcan, &ps);
            can_driver_log_printf("[can] TX fail P%u id=0x%03lX dlc=%u st=%d err=0x%08lX ps:BO=%u EP=%u EW=%u LEC=%u\r\n",
                                  (unsigned)idx, (unsigned long)frame->id, (unsigned)frame->dlc, (int)st,
                                  (unsigned long)e, (unsigned)ps.BusOff, (unsigned)ps.ErrorPassive,
                                  (unsigned)ps.Warning, (unsigned)ps.LastErrorCode);
        }
        return -1;
    }
    return 0;
}

int can_driver_send(can_driver_t *drv, const can_frame_t *frame)
{
    if (drv == NULL || frame == NULL || frame->dlc > 8U) {
        return -1;
    }

    struct can_driver *d = (struct can_driver *)drv;

    if ((s_can_tx_queue == NULL) || (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING)) {
        return can_driver_send_to_hw(drv, frame);
    }

    can_driver_tx_mail_t mail;
    mail.port = (can_port_t)d->instance;
    mail.frame = *frame;

    BaseType_t ok;
    if (xPortIsInsideInterrupt()) {
        BaseType_t hpw = pdFALSE;
        ok = xQueueSendFromISR(s_can_tx_queue, &mail, &hpw);
        portYIELD_FROM_ISR(hpw);
    } else {
        ok = xQueueSend(s_can_tx_queue, &mail, 0U);
    }

    if (ok != pdTRUE) {
        uint8_t idx = d->instance;
        if (idx < CAN_PORT_COUNT) {
            s_tx_queue_drop[idx]++;
        }
    }

    return (ok == pdTRUE) ? 0 : -1;
}

void can_driver_register_rx_callback(can_driver_t *drv, can_driver_rx_callback_t cb)
{
    if (drv != NULL) {
        ((struct can_driver *)drv)->rx_callback = cb;
    }
}

void can_driver_irq_handler(can_driver_t *drv)
{
    if (drv == NULL) {
        return;
    }

    struct can_driver *d = (struct can_driver *)drv;
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[CAN_FRAME_MAX_DLC];

    if (HAL_FDCAN_GetRxMessage(d->hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
        return;
    }

    if (rx_header.IdType != FDCAN_STANDARD_ID || rx_header.RxFrameType != FDCAN_DATA_FRAME) {
        return;
    }

    uint32_t nbytes = (uint32_t)hal_rx_dlc_to_payload_bytes(rx_header.DataLength);
    if (nbytes > (uint32_t)CAN_FRAME_MAX_DLC) {
        nbytes = (uint32_t)CAN_FRAME_MAX_DLC;
    }

    can_frame_t frame;
    (void)memset(&frame, 0, sizeof(frame));
    frame.id = rx_header.Identifier;
    frame.fd_format = (rx_header.FDFormat == FDCAN_FD_CAN) ? 1U : 0U;
    frame.dlc = (uint8_t)nbytes;
    (void)memcpy(frame.data, rx_data, (size_t)nbytes);

#if CAN_DRIVER_RX_DEBUG
    if (d->instance < CAN_PORT_COUNT) {
        can_driver_debug_rx_hook(d->instance, &frame);
    }
#endif

    if ((s_can_rx_queue != NULL) && (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)) {
        can_driver_rx_mail_t mail;
        mail.port = (can_port_t)d->instance;
        mail.frame = frame;
        BaseType_t hpw = pdFALSE;
        BaseType_t ok = xQueueSendFromISR(s_can_rx_queue, &mail, &hpw);
        if (ok != pdTRUE) {
            uint8_t idx = d->instance;
            if (idx < CAN_PORT_COUNT) {
                s_rx_isr_queue_drop[idx]++;
            }
        }
#if CO_DWT_TRACE_ENABLE
        else if ((mail.port == CAN_PORT_1) && (frame.fd_format == 0U) && (frame.id >= 0x600U)
                 && (frame.id <= 0x67FU)) {
            co_dwt_trace_isr_port1_sdo_c2s();
        }
#endif
        portYIELD_FROM_ISR(hpw);
    } else if (d->rx_callback != NULL) {
        d->rx_callback(drv, &frame);
    }
}

can_driver_t *can_driver_from_handle(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == NULL) {
        return NULL;
    }
    for (uint32_t i = 0; i < CAN_PORT_COUNT; i++) {
        if (s_drivers[i].hfdcan == hfdcan) {
            return (can_driver_t *)&s_drivers[i];
        }
    }
    return NULL;
}

can_driver_t *can_driver_from_port(can_port_t port)
{
    unsigned p = (unsigned)port;
    if (p >= CAN_PORT_COUNT) {
        return NULL;
    }
    return (can_driver_t *)&s_drivers[p];
}

can_port_t can_driver_get_port(const can_driver_t *drv)
{
    if (drv == NULL) {
        return CAN_PORT_1;
    }
    return (can_port_t)((const struct can_driver *)drv)->instance;
}

unsigned can_driver_rx_mail_waiting(void)
{
    if (s_can_rx_queue == NULL) {
        return 0U;
    }
    return (unsigned)uxQueueMessagesWaiting(s_can_rx_queue);
}

uint8_t can_driver_rx_queue_registered(void)
{
    return (s_can_rx_queue != NULL) ? 1U : 0U;
}

void can_driver_log_fdcan_health(can_driver_t *drv)
{
#if CAN_DRIVER_LOG_ENABLE
    if (drv == NULL) {
        return;
    }
    struct can_driver *d = (struct can_driver *)drv;
    if (d->hfdcan == NULL) {
        return;
    }

    FDCAN_ProtocolStatusTypeDef ps;
    FDCAN_ErrorCountersTypeDef ec;
    (void)memset(&ps, 0, sizeof(ps));
    (void)memset(&ec, 0, sizeof(ec));
    (void)HAL_FDCAN_GetProtocolStatus(d->hfdcan, &ps);
    (void)HAL_FDCAN_GetErrorCounters(d->hfdcan, &ec);

    can_driver_log_printf(
        "[fdcan][P%u] TEC=%u REC=%u log=%u RP=%u | BusOff=%u EP=%u EW=%u LEC=%u\r\n",
        (unsigned)d->instance, (unsigned)ec.TxErrorCnt, (unsigned)ec.RxErrorCnt, (unsigned)ec.ErrorLogging,
        (unsigned)ec.RxErrorPassive, (unsigned)ps.BusOff, (unsigned)ps.ErrorPassive, (unsigned)ps.Warning,
        (unsigned)ps.LastErrorCode);
#else
    (void)drv;
#endif
}

void can_driver_diag_log_periodic_summary(void)
{
#if CAN_DRIVER_LOG_ENABLE
    unsigned wait_rx = can_driver_rx_mail_waiting();

    can_driver_log_printf(
        "[can][diag] snap rx_reg=%u rx_q_wait=%u ISR_RXq_drop[P0..P2]=%lu,%lu,%lu TXq_fail[P0..P2]=%lu,%lu,%lu "
        "CO_tx_bufFull=%lu hwFail=%lu SDO_rx_busy_drop=%lu\r\n",
        (unsigned)can_driver_rx_queue_registered(), wait_rx, (unsigned long)s_rx_isr_queue_drop[0],
        (unsigned long)s_rx_isr_queue_drop[1],
        (unsigned long)s_rx_isr_queue_drop[2], (unsigned long)s_tx_queue_drop[0],
        (unsigned long)s_tx_queue_drop[1], (unsigned long)s_tx_queue_drop[2],
        (unsigned long)co_diag_co_cansend_bufferfull, (unsigned long)co_diag_co_cansend_hwfail,
        (unsigned long)co_diag_sdo_rx_busy_drop);
    can_driver_log_printf(
        "[can][diag] snap2 SDO_seg_req=%lu seg_rsp=%lu abort=%lu bad_dlc=%lu "
        "CO_td_clamp=%lu last_td_raw_us=%lu app_us=%lu\r\n",
        (unsigned long)co_diag_sdo_seg_req_total, (unsigned long)co_diag_sdo_seg_rsp_total,
        (unsigned long)co_diag_sdo_abort_total, (unsigned long)co_diag_sdo_bad_dlc_drop,
        (unsigned long)co_diag_co_td_clamp_total, (unsigned long)co_diag_last_co_td_us_raw,
        (unsigned long)co_diag_last_co_td_us_applied);
#else
    (void)0;
#endif
}

void can_driver_diag_service(void)
{
#if CAN_DRIVER_LOG_ENABLE
    unsigned i;
    uint8_t queue_drop_changed = 0U;

    static uint32_t s_prx[CAN_PORT_COUNT];
    static uint32_t s_ptx[CAN_PORT_COUNT];
    for (i = 0U; i < (unsigned)CAN_PORT_COUNT; i++) {
        uint32_t r = s_rx_isr_queue_drop[i];
        uint32_t t = s_tx_queue_drop[i];
        if (r != s_prx[i] || t != s_ptx[i]) {
            queue_drop_changed = 1U;
        }
    }
    if (queue_drop_changed != 0U) {
        can_driver_log_printf(
            "[can][diag] ISR_RXq_full_drop P0=%lu P1=%lu P2=%lu | TXq_enqueue_fail P0=%lu P1=%lu P2=%lu\r\n",
            (unsigned long)s_rx_isr_queue_drop[0], (unsigned long)s_rx_isr_queue_drop[1],
            (unsigned long)s_rx_isr_queue_drop[2], (unsigned long)s_tx_queue_drop[0],
            (unsigned long)s_tx_queue_drop[1], (unsigned long)s_tx_queue_drop[2]);

        for (i = 0U; i < (unsigned)CAN_PORT_COUNT; i++) {
            s_prx[i] = s_rx_isr_queue_drop[i];
            s_ptx[i] = s_tx_queue_drop[i];
        }
    }

    static uint32_t s_plf;
    static uint32_t s_plh;
    uint32_t lf = co_diag_co_cansend_bufferfull;
    uint32_t lh = co_diag_co_cansend_hwfail;
    if (lf != s_plf || lh != s_plh) {
        can_driver_log_printf("[co][diag] CO_CANsend accum bufFull=%lu hwFail=%lu\r\n", (unsigned long)lf,
                              (unsigned long)lh);
        s_plf = lf;
        s_plh = lh;
    }

    unsigned wait_rx = can_driver_rx_mail_waiting();
    static uint8_t s_rx_backlog_warn;
    if (wait_rx >= CAN_DRIVER_DIAG_RX_QUEUE_WARN) {
        if (s_rx_backlog_warn == 0U) {
            can_driver_log_printf("[can][diag] RX mailbox backlog depth=%u (warn>=%u)\r\n", wait_rx,
                                  (unsigned)CAN_DRIVER_DIAG_RX_QUEUE_WARN);
            s_rx_backlog_warn = 1U;
        }
    } else if (wait_rx < (CAN_DRIVER_DIAG_RX_QUEUE_WARN / 3U)) {
        s_rx_backlog_warn = 0U;
    }
#endif
}
