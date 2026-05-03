/*
 * CANopen / SDO 诊断计数（供 CO_SDOserver 与 canopen_stage1 共用）。
 */
#ifndef CO_DIAG_H
#define CO_DIAG_H

#include <stdint.h>

/** CANrxNew 仍为真时又收到 SDO 帧，栈内静默丢弃的次数（疑似分段丢失根因之一） */
extern volatile uint32_t co_diag_sdo_rx_busy_drop;

/** CO_CANsend：TX bufferFull（不应到达或未就绪） */
extern volatile uint32_t co_diag_co_cansend_bufferfull;
/** CO_CANsend：HW / can_driver_send 路径投递失败（队列满或 HAL 失败） */
extern volatile uint32_t co_diag_co_cansend_hwfail;

/** SDO segmented download: 收到的 segment 请求总数（0x00/0x10 + last） */
extern volatile uint32_t co_diag_sdo_seg_req_total;
/** SDO segmented download: 发出的 segment ACK 总数（0x20/0x30） */
extern volatile uint32_t co_diag_sdo_seg_rsp_total;
/** SDO server 侧进入 abort 分支总数（会发送 0x80） */
extern volatile uint32_t co_diag_sdo_abort_total;
/** SDO RX 收到 DLC!=8 被忽略总数 */
extern volatile uint32_t co_diag_sdo_bad_dlc_drop;

/** 最近一次传入 CO_process 的 dt（µs）：原始 / 钳位后（见 CANOPEN_STAGE1_CO_TD_CAP_MS） */
extern volatile uint32_t co_diag_last_co_td_us_raw;
extern volatile uint32_t co_diag_last_co_td_us_applied;
/** CO dt 被钳位次数（原始 dt 超过上限） */
extern volatile uint32_t co_diag_co_td_clamp_total;

#endif
