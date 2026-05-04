#ifndef CO_DWT_TRACE_H
#define CO_DWT_TRACE_H

#include <stdint.h>

#ifndef CO_DWT_TRACE_ENABLE
/** 默认关：与 CAN_DRIVER_LOG_ENABLE 配合减少串口负载；需要 SDO 延迟剖析时再改为 1 */
#define CO_DWT_TRACE_ENABLE 0
#endif

#ifndef CO_OTA_SEG_UART_LOG_ENABLE
/** 方法 B：OTA 期间每个 SDO 应答写入 TX FIFO 后打一行 CYCCNT（依赖 CAN_DRIVER_LOG_ENABLE） */
#define CO_OTA_SEG_UART_LOG_ENABLE 0
#endif

#ifndef CO_OTA_SEG_UART_EVERY_N
/** 每 N 次应答打印一行，减轻串口负载（1=每段都打） */
#define CO_OTA_SEG_UART_EVERY_N 1
#endif

#if CO_DWT_TRACE_ENABLE

/** 使能 DWT CYCCNT（上电调用一次） */
void co_dwt_trace_init(void);

/** ISR：PORT1 收到 SDO Client->Server（0x600–0x67F）并入队成功后调用 */
void co_dwt_trace_isr_port1_sdo_c2s(void);

/** RX 任务：即将把该帧交给 CANopen 前调用（仅应对 SDO C2S 帧调用） */
void co_dwt_trace_rx_task_port1_sdo_c2s(void);

/** Send 线程：仅在本轮由 notify 唤醒（非 take 超时）时调用 */
void co_dwt_trace_co_enter_after_notify(void);

/** CO_CANsend 成功，应答已进入 RTOS TX 队列（尚未 HAL 投递 FIFO） */
void co_dwt_trace_ack_sent(void);

/** PORT1 SDO S->C（0x580–0x5FF）HAL_AddMessageToTxFifoQ 成功后调用：结束本轮采样并可打串口 */
void co_dwt_trace_sdo_hw_tx_done_port1(uint32_t can_id, uint8_t cs);

/** 读出最近一次完整链路的原始 CYCCNT 差值（isr_ack = ISR→HW FIFO，与分析仪更对齐） */
void co_dwt_trace_get_last(uint32_t *isr_rx, uint32_t *rx_co, uint32_t *co_ack, uint32_t *isr_ack);

/** 同上，从运行以来观测到的最大值 */
void co_dwt_trace_get_max(uint32_t *isr_rx, uint32_t *rx_co, uint32_t *co_ack, uint32_t *isr_ack);

#else

static inline void co_dwt_trace_init(void) {}
static inline void co_dwt_trace_isr_port1_sdo_c2s(void) {}
static inline void co_dwt_trace_rx_task_port1_sdo_c2s(void) {}
static inline void co_dwt_trace_co_enter_after_notify(void) {}
static inline void co_dwt_trace_ack_sent(void) {}
static inline void co_dwt_trace_sdo_hw_tx_done_port1(uint32_t id, uint8_t cs)
{
    (void)id;
    (void)cs;
}
static inline void co_dwt_trace_get_last(uint32_t *a, uint32_t *b, uint32_t *c, uint32_t *d)
{
    (void)a;
    (void)b;
    (void)c;
    (void)d;
}
static inline void co_dwt_trace_get_max(uint32_t *a, uint32_t *b, uint32_t *c, uint32_t *d)
{
    (void)a;
    (void)b;
    (void)c;
    (void)d;
}

#endif

#endif /* CO_DWT_TRACE_H */
