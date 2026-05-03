/*
 * DWT CYCCNT 调试：周期汇总由 can_driver_app 打印；OTA 分段串口见 co_dwt_trace_sdo_hw_tx_done_port1。
 */
#include "co_dwt_trace.h"

#if CO_DWT_TRACE_ENABLE

#include "stm32g4xx.h"

#if CO_OTA_SEG_UART_LOG_ENABLE
#include "can_driver_log.h"
#include "od_ext_registry.h"
#endif

static inline uint32_t co_dwt_read_cyccnt(void)
{
    return DWT->CYCCNT;
}

void co_dwt_trace_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static volatile uint32_t s_cc_isr;
static volatile uint32_t s_cc_rx;
static volatile uint32_t s_cc_co;
static volatile uint32_t s_cc_ackq;

static volatile uint32_t s_last_isr_rx;
static volatile uint32_t s_last_rx_co;
static volatile uint32_t s_last_co_ackq;
static volatile uint32_t s_last_isr_hw;

static uint32_t s_max_isr_rx;
static uint32_t s_max_rx_co;
static uint32_t s_max_co_ack;
static uint32_t s_max_isr_hw;

static volatile uint8_t s_have_isr;
static volatile uint8_t s_have_rx;
static volatile uint8_t s_have_co;
static volatile uint8_t s_have_ackq;

#if CO_OTA_SEG_UART_LOG_ENABLE
static uint32_t s_seg_uart_seq;
#endif

static void dwt_update_max(uint32_t *max_slot, uint32_t v)
{
    if (v > *max_slot) {
        *max_slot = v;
    }
}

void co_dwt_trace_isr_port1_sdo_c2s(void)
{
    s_cc_isr = co_dwt_read_cyccnt();
    s_have_isr = 1U;
    s_have_rx = 0U;
    s_have_co = 0U;
    s_have_ackq = 0U;
}

void co_dwt_trace_rx_task_port1_sdo_c2s(void)
{
    if (s_have_isr == 0U) {
        return;
    }
    s_cc_rx = co_dwt_read_cyccnt();
    s_last_isr_rx = s_cc_rx - s_cc_isr;
    dwt_update_max(&s_max_isr_rx, s_last_isr_rx);
    s_have_rx = 1U;
}

void co_dwt_trace_co_enter_after_notify(void)
{
    if (s_have_rx == 0U) {
        return;
    }
    s_cc_co = co_dwt_read_cyccnt();
    s_last_rx_co = s_cc_co - s_cc_rx;
    dwt_update_max(&s_max_rx_co, s_last_rx_co);
    s_have_co = 1U;
}

void co_dwt_trace_ack_sent(void)
{
    if (s_have_co == 0U) {
        return;
    }
    s_cc_ackq = co_dwt_read_cyccnt();
    s_last_co_ackq = s_cc_ackq - s_cc_co;
    dwt_update_max(&s_max_co_ack, s_last_co_ackq);
    s_have_ackq = 1U;
}

void co_dwt_trace_sdo_hw_tx_done_port1(uint32_t can_id, uint8_t cs)
{
    if (s_have_ackq == 0U) {
        return;
    }

    uint32_t cc_hw = co_dwt_read_cyccnt();
    uint32_t d_q_hw = cc_hw - s_cc_ackq;
    uint32_t d_isr_hw = cc_hw - s_cc_isr;

    s_last_isr_hw = d_isr_hw;
    dwt_update_max(&s_max_isr_hw, d_isr_hw);

#if CO_OTA_SEG_UART_LOG_ENABLE
#if CAN_DRIVER_LOG_ENABLE
    if (od_ext_registry_ota_session_active() != 0U) {
        s_seg_uart_seq++;
        uint8_t do_print = 1U;
#if CO_OTA_SEG_UART_EVERY_N > 1
        if ((s_seg_uart_seq % (uint32_t)CO_OTA_SEG_UART_EVERY_N) != 0U) {
            do_print = 0U;
        }
#endif
        if (do_print != 0U) {
            /* cy:* = DWT CYCCNT 快照；d:* = cycles 差值；ih = ISR→HAL TX FIFO，便于与 CAN 分析仪对齐 */
            can_driver_log_printf(
                "[co][ota][seg] n=%lu cy:i=%lu r=%lu c=%lu q=%lu h=%lu "
                "d:ir=%lu rc=%lu cq=%lu qh=%lu ih=%lu id=0x%03lX cs=0x%02X\r\n",
                (unsigned long)s_seg_uart_seq, (unsigned long)s_cc_isr, (unsigned long)s_cc_rx,
                (unsigned long)s_cc_co, (unsigned long)s_cc_ackq, (unsigned long)cc_hw,
                (unsigned long)s_last_isr_rx, (unsigned long)s_last_rx_co, (unsigned long)s_last_co_ackq,
                (unsigned long)d_q_hw, (unsigned long)d_isr_hw, (unsigned long)(can_id & 0x7FFU),
                (unsigned)cs);
        }
    }
#else
    (void)can_id;
    (void)cs;
#endif
#else
    (void)can_id;
    (void)cs;
#endif /* CO_OTA_SEG_UART_LOG_ENABLE */

    s_have_isr = 0U;
    s_have_rx = 0U;
    s_have_co = 0U;
    s_have_ackq = 0U;
}

void co_dwt_trace_get_last(uint32_t *isr_rx, uint32_t *rx_co, uint32_t *co_ack, uint32_t *isr_ack)
{
    if (isr_rx != NULL) {
        *isr_rx = s_last_isr_rx;
    }
    if (rx_co != NULL) {
        *rx_co = s_last_rx_co;
    }
    if (co_ack != NULL) {
        *co_ack = s_last_co_ackq;
    }
    if (isr_ack != NULL) {
        *isr_ack = s_last_isr_hw;
    }
}

void co_dwt_trace_get_max(uint32_t *isr_rx, uint32_t *rx_co, uint32_t *co_ack, uint32_t *isr_ack)
{
    if (isr_rx != NULL) {
        *isr_rx = s_max_isr_rx;
    }
    if (rx_co != NULL) {
        *rx_co = s_max_rx_co;
    }
    if (co_ack != NULL) {
        *co_ack = s_max_co_ack;
    }
    if (isr_ack != NULL) {
        *isr_ack = s_max_isr_hw;
    }
}

#endif /* CO_DWT_TRACE_ENABLE */
