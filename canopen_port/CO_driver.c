/*
 * CANopenNode 与板级 CAN 的粘合层：CO_CANsend 走 can_service（阶段 0 无 RX/TX 队列中断）。
 */
#include "301/CO_driver.h"
#include <string.h>
#include "can_service.h"
#include "co_diag.h"
#include "co_hw_handle.h"
#include "can_driver_app.h"
#include "can_types.h"
#include "canopen_rx_bridge.h"

volatile uint32_t co_diag_co_cansend_bufferfull;
volatile uint32_t co_diag_co_cansend_hwfail;

/* 从 CANmodule 取出板级端口绑定 */
static co_hw_handle_t *co_hw(CO_CANmodule_t *CANmodule)
{
    return (co_hw_handle_t *)CANmodule->CANptr;
}

/* 将 CO_CANtx_t.ident 打包格式解成 can_frame_t；RTR 本驱动不支持返回 -1 */
static int co_tx_to_frame(const CO_CANtx_t *buffer, can_frame_t *frame)
{
    uint32_t packed = buffer->ident;                                      // CO_CANtxBufferInit 写入的打包字
    uint16_t id = (uint16_t)(packed & 0x07FFU);                           // 11 位标准 ID
    uint8_t dlc_from_ident = (uint8_t)((packed >> 11) & 0x0FU);           // 嵌入的 DLC
    bool_t rtr = ((packed & 0x8000U) != 0U);                              // RTR 位

    if (rtr) {
        return -1;
    }

    uint8_t dlc = buffer->DLC;                                            // 栈可能单独维护 DLC
    if (dlc == 0U) {
        dlc = dlc_from_ident;
    }
    if (dlc > 8U) {
        dlc = 8U;
    }

    frame->id = id;
    frame->dlc = dlc;
    frame->fd_format = 0U;
    memcpy(frame->data, buffer->data, 8U);
    return 0;
}

/* 组帧并调用服务层发送 */
static int co_try_hw_send(CO_CANmodule_t *CANmodule, CO_CANtx_t *buffer)
{
    can_frame_t frame;

    if (co_tx_to_frame(buffer, &frame) != 0) {
        return -1;
    }
    co_hw_handle_t *hw = co_hw(CANmodule);
    if (hw == NULL) {
        return -1;
    }
    return can_service_send(hw->port, &frame);
}

/* Cube 已配置波特率时此处可空 */
void CO_CANsetConfigurationMode(void *CANptr)
{
    (void)CANptr;
}

/* 允许栈内发送路径 */
void CO_CANsetNormalMode(CO_CANmodule_t *CANmodule)
{
    if (CANmodule != NULL) {
        CANmodule->CANnormal = true;
    }
}

/* 初始化 CAN 模块对象与 RX/TX 槽数组；不重复配置 HAL 位时序 */
CO_ReturnError_t CO_CANmodule_init(CO_CANmodule_t *CANmodule, void *CANptr, CO_CANrx_t rxArray[], uint16_t rxSize, CO_CANtx_t txArray[], uint16_t txSize, uint16_t CANbitRate)
{
    uint16_t i;

    (void)CANbitRate;

    if (CANmodule == NULL || rxArray == NULL || txArray == NULL) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    CANmodule->CANptr = CANptr;
    CANmodule->rxArray = rxArray;
    CANmodule->rxSize = rxSize;
    CANmodule->txArray = txArray;
    CANmodule->txSize = txSize;
    CANmodule->CANerrorStatus = 0;
    CANmodule->CANnormal = false;
    /* 软件遍历 rxArray 匹配；未把槽位下发到 FDCAN 硬件滤波 */
    CANmodule->useCANrxFilters = false;
    CANmodule->bufferInhibitFlag = false;
    CANmodule->firstCANtxMessage = true;
    CANmodule->CANtxCount = 0U;
    CANmodule->errOld = 0U;

    for (i = 0U; i < rxSize; i++) {
        rxArray[i].ident = 0U;
        rxArray[i].mask = 0xFFFFU;
        rxArray[i].object = NULL;
        rxArray[i].CANrx_callback = NULL;
    }
    for (i = 0U; i < txSize; i++) {
        txArray[i].bufferFull = false;
        txArray[i].DLC = 0U;
        memset(txArray[i].data, 0, sizeof(txArray[i].data));
    }

    return CO_ERROR_NO;
}

void CO_CANmodule_disable(CO_CANmodule_t *CANmodule)
{
    if (CANmodule != NULL) {
        CANmodule->CANnormal = false;
    }
}

/* 登记 RX 槽；阶段 0 仅软件匹配，未接 RX 中断 */
CO_ReturnError_t CO_CANrxBufferInit(CO_CANmodule_t *CANmodule, uint16_t index, uint16_t ident, uint16_t mask, bool_t rtr, void *object, void (*CANrx_callback)(void *object, void *message))
{
    CO_ReturnError_t ret = CO_ERROR_NO;

    if ((CANmodule != NULL) && (object != NULL) && (CANrx_callback != NULL) && (index < CANmodule->rxSize)) {
        CO_CANrx_t *buffer = &CANmodule->rxArray[index];

        buffer->object = object;
        buffer->CANrx_callback = CANrx_callback;

        buffer->ident = ident & 0x07FFU;
        if (rtr) {
            buffer->ident |= 0x0800U;
        }
        buffer->mask = (mask & 0x07FFU) | 0x0800U;

        if (CANmodule->useCANrxFilters) {
            // 后续可把 ident/mask 下发到 FDCAN 过滤器
        }
    } else {
        ret = CO_ERROR_ILLEGAL_ARGUMENT;
    }

    return ret;
}

/* 配置 TX 槽默认 ID/DLC，返回槽指针供填 data[] */
CO_CANtx_t *CO_CANtxBufferInit(CO_CANmodule_t *CANmodule, uint16_t index, uint16_t ident, bool_t rtr, uint8_t noOfBytes, bool_t syncFlag)
{
    CO_CANtx_t *buffer = NULL;

    if ((CANmodule != NULL) && (index < CANmodule->txSize)) {
        buffer = &CANmodule->txArray[index];

        buffer->ident = ((uint32_t)ident & 0x07FFU) | ((uint32_t)(((uint32_t)noOfBytes & 0xFU) << 11U))
                        | ((uint32_t)(rtr ? 0x8000U : 0U));
        buffer->DLC = noOfBytes;
        buffer->bufferFull = false;
        buffer->syncFlag = syncFlag;
        memset(buffer->data, 0, sizeof(buffer->data));
    }

    return buffer;
}

/* 阶段 0：直接投递 HAL TX FIFO；失败置溢出位（无 TX 完成队列） */
CO_ReturnError_t CO_CANsend(CO_CANmodule_t *CANmodule, CO_CANtx_t *buffer)
{
    CO_ReturnError_t err = CO_ERROR_NO;

    if ((CANmodule == NULL) || (buffer == NULL)) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    if (buffer->bufferFull) {
        if (!CANmodule->firstCANtxMessage) {
            CANmodule->CANerrorStatus |= CO_CAN_ERRTX_OVERFLOW;
        }
        co_diag_co_cansend_bufferfull++;
        return CO_ERROR_TX_OVERFLOW;
    }

    CO_LOCK_CAN_SEND(CANmodule);
    CANmodule->bufferInhibitFlag = buffer->syncFlag;

    if (co_try_hw_send(CANmodule, buffer) != 0) {
        CANmodule->CANerrorStatus |= CO_CAN_ERRTX_OVERFLOW;
        err = CO_ERROR_TX_OVERFLOW;
        co_diag_co_cansend_hwfail++;
    } else {
        uint32_t can_id = buffer->ident & 0x07FFU;
        if ((can_id >= 0x580U) && (can_id <= 0x5FFU)) {
            can_driver_app_trace_sdo_tx(can_id, buffer->data[0]);
        }
    }

    CO_UNLOCK_CAN_SEND(CANmodule);

    return err;
}

void CO_CANclearPendingSyncPDOs(CO_CANmodule_t *CANmodule)
{
    uint32_t tpdoDeleted = 0U;

    if (CANmodule == NULL) {
        return;
    }

    CO_LOCK_CAN_SEND(CANmodule);
    if (CANmodule->bufferInhibitFlag) {
        CANmodule->bufferInhibitFlag = false;
        tpdoDeleted = 1U;
    }
    if (CANmodule->CANtxCount != 0U) {
        uint16_t i;
        CO_CANtx_t *buffer = &CANmodule->txArray[0];

        for (i = CANmodule->txSize; i > 0U; i--) {
            if (buffer->bufferFull) {
                if (buffer->syncFlag) {
                    buffer->bufferFull = false;
                    CANmodule->CANtxCount--;
                    tpdoDeleted = 2U;
                }
            }
            buffer++;
        }
    }
    CO_UNLOCK_CAN_SEND(CANmodule);

    if (tpdoDeleted != 0U) {
        CANmodule->CANerrorStatus |= CO_CAN_ERRTX_PDO_LATE;
    }
}

void CO_CANmodule_process(CO_CANmodule_t *CANmodule)
{
    (void)CANmodule;
    // 阶段 0：不读 HAL 错误计数；后续可对齐 CO_driver_blank
}

void CO_CANinterrupt(CO_CANmodule_t *CANmodule)
{
    (void)CANmodule;
}

void CO_CANmodule_notify_rx(CO_CANmodule_t *CANmodule, const can_frame_t *frame)
{
    if ((CANmodule == NULL) || (frame == NULL) || (CANmodule->rxArray == NULL)) {
        return;
    }

    CO_CANrxMsg_t rcvMsg;
    rcvMsg.ident = (uint16_t)(frame->id & 0x07FFU);
    rcvMsg.dlc = frame->dlc;
    if (rcvMsg.dlc > 8U) {
        rcvMsg.dlc = 8U;
    }
    memset(rcvMsg.data, 0, sizeof(rcvMsg.data));
    if (rcvMsg.dlc > 0U) {
        memcpy(rcvMsg.data, frame->data, rcvMsg.dlc);
    }

    uint32_t rcvMsgIdent = rcvMsg.ident;
    CO_CANrx_t *buffer = &CANmodule->rxArray[0];
    uint16_t i;
    bool_t msgMatched = false;

    for (i = CANmodule->rxSize; i > 0U; i--) {
        if (buffer->CANrx_callback != NULL
            && (((rcvMsgIdent ^ buffer->ident) & buffer->mask) == 0U)) {
            msgMatched = true;
            break;
        }
        buffer++;
    }

    if (msgMatched && (buffer->CANrx_callback != NULL)) {
        buffer->CANrx_callback(buffer->object, (void *)&rcvMsg);
    }
}
