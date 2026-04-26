/*
 * STM32 HAL FDCAN；TX 在 RTOS 调度运行后可经队列异步发送（can_driver_app）。
 */
#include "can_driver.h"
#include <string.h>
#include "can_driver_log.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

struct can_driver {
    FDCAN_HandleTypeDef *hfdcan;
    uint8_t              instance;
    FDCAN_TxHeaderTypeDef tx_header;
    uint8_t               tx_data[8];
    can_driver_rx_callback_t rx_callback;
};

struct can_driver s_drivers[CAN_PORT_COUNT];

static QueueHandle_t s_can_tx_queue;
static QueueHandle_t s_can_rx_queue;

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

static uint8_t hal_dlc_to_bytes(uint32_t hal_dlc)
{
    if (hal_dlc <= FDCAN_DLC_BYTES_8) {
        return (uint8_t)hal_dlc;
    }
    return 8U;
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
    memcpy(d->tx_data, frame->data, frame->dlc);

    d->tx_header.Identifier = frame->id;
    d->tx_header.DataLength = dlc_to_hal(frame->dlc);

    HAL_StatusTypeDef st = HAL_FDCAN_AddMessageToTxFifoQ(d->hfdcan, &d->tx_header, d->tx_data);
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
    uint8_t rx_data[8];

    if (HAL_FDCAN_GetRxMessage(d->hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
        return;
    }

    if (rx_header.IdType != FDCAN_STANDARD_ID || rx_header.RxFrameType != FDCAN_DATA_FRAME) {
        return;
    }

    can_frame_t frame;
    frame.id = rx_header.Identifier;
    frame.dlc = hal_dlc_to_bytes(rx_header.DataLength);
    if (frame.dlc > 8U) {
        frame.dlc = 8U;
    }
    memset(frame.data, 0, sizeof(frame.data));
    memcpy(frame.data, rx_data, frame.dlc);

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
        (void)xQueueSendFromISR(s_can_rx_queue, &mail, &hpw);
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
