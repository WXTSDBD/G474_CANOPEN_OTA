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
#include "can_service.h"
#include "can_types.h"
#include "canopen_stage1.h"
#include "main.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "queue.h"
#include "task.h"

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

static QueueHandle_t s_tx_queue;
static QueueHandle_t s_rx_queue;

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
    if (s_tx_queue == NULL) {
        s_tx_queue = xQueueCreate((UBaseType_t)CAN_DRIVER_APP_TX_QUEUE_DEPTH, sizeof(can_driver_tx_mail_t));
        if (s_tx_queue == NULL) {
            return;
        }
        can_driver_set_tx_queue(s_tx_queue);
    }

    if (s_rx_queue == NULL) {
        s_rx_queue = xQueueCreate((UBaseType_t)CAN_DRIVER_APP_RX_QUEUE_DEPTH, sizeof(can_driver_rx_mail_t));
        if (s_rx_queue == NULL) {
            return;
        }
        can_driver_set_rx_queue(s_rx_queue);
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

/* 强符号覆盖 app_freertos.c 中的 __weak */
void FDCAN1_Send_Thread(void const *argument)
{
    (void)argument;

    can_driver_app_init();
    board_can_ports_init();
    canopen_stage1_init();

    uint32_t co_tick_prev = osKernelSysTick();
    for (;;) {
        uint32_t co_now = osKernelSysTick();
        uint32_t co_dt_ms = co_now - co_tick_prev;
        if (co_dt_ms == 0U) {
            co_dt_ms = 1U;
        }
        co_tick_prev = co_now;

        canopen_stage1_process(co_dt_ms * 1000U);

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

        osDelay(10);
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
