/*
 * 服务层：转发 driver；嵌入式主站验收策略（目标一）与 can_driver_app 解耦。
 *
 * 拓扑与角色
 *   - FDCAN1 / CAN_PORT_1：CANopenNode 从站（示例 OD，Node-ID 见 CAN_SVC_SLAVE_NODE_ID）。
 *   - FDCAN2 / CAN_PORT_2：本文件实现的「主站」侧发 SDO/NMT、收 0x580+Node / 0x700+Node。
 *   - 波特率由板级与 canopen_stage1 配置，两路需一致；无 PC/CANopen Explorer 时用本模块自测。
 *
 * 目标一（从站最小能力闭环）四步与 API
 *   1) SDO 读：can_service_sdo_goal1_reads_tick + can_service_sdo_goal1_all_ok()
 *      expedited 读 0x1000:00、0x1001:00、0x1018:01。
 *   2) SDO 写读回：can_service_sdo_1017_rw_tick + can_service_sdo_1017_rw_ok()
 *      写 0x1017:00（默认 2000 ms）再读回比对；用于验证 SDO 服务器写路径（示例 OD 未增厂商区）。
 *   3) NMT 多状态：can_service_nmt_step3_tick + can_service_nmt_step3_ok()
 *      在 2) 成功后发 Pre-op/Start/Stop/Start，在 PORT_2 心跳首字节校验 0x7F/0x05/0x04/0x05。
 *   4) 汇总：can_service_target1_all_ok() = 上述三者均为真。
 *
 * 线程约定
 *   - *_tick() 仅在 FDCAN2_Send_Thread 周期调用。
 *   - on_port2_*() 仅在接收线程出队后调用（非中断）。
 *
 * 可调宏（节选）
 *   CAN_SVC_SLAVE_NODE_ID、CAN_SVC_SDO_GOAL1_START_DELAY_MS、CAN_SVC_SDO_1017_WRITE_VALUE、
 *   CAN_SVC_NMT3_POST_1017_MS、CAN_SVC_DIAG_LOG。
 */
#include "can_service.h"

#include "can_driver.h"
#include "can_driver_log.h"
#include "canopen_stage1.h"
#include "main.h"

#include <string.h>

#ifndef CAN_SVC_DIAG_LOG
#define CAN_SVC_DIAG_LOG  1
#endif

#ifndef CAN_SVC_MASTER_PORT
#define CAN_SVC_MASTER_PORT CAN_PORT_2
#endif

#ifndef CAN_SVC_SLAVE_NODE_ID
#define CAN_SVC_SLAVE_NODE_ID 10U
#endif

#ifndef CAN_SVC_SDO_GOAL1_START_DELAY_MS
#define CAN_SVC_SDO_GOAL1_START_DELAY_MS 3500U
#endif

#ifndef CAN_SVC_SDO_GOAL1_STEP_GAP_MS
#define CAN_SVC_SDO_GOAL1_STEP_GAP_MS 100U
#endif

#ifndef CAN_SVC_SDO_1017_POST_GOAL1_MS
#define CAN_SVC_SDO_1017_POST_GOAL1_MS 300U
#endif

#ifndef CAN_SVC_NMT3_POST_1017_MS
#define CAN_SVC_NMT3_POST_1017_MS 400U
#endif

#ifndef CAN_SVC_NMT3_INTER_CMD_MS
#define CAN_SVC_NMT3_INTER_CMD_MS 150U
#endif

/* CiA301 心跳首字节 NMT 从站状态 */
#define CAN_SVC_HB_STOPPED       0x04U
#define CAN_SVC_HB_OPERATIONAL   0x05U
#define CAN_SVC_HB_PRE_OPERATIONAL 0x7FU

static void can_svc_send_sdo_expedited_read(uint16_t index, uint8_t subindex)
{
    can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.fd_format = 0U;
    f.id = 0x600U + (uint32_t)CAN_SVC_SLAVE_NODE_ID;
    f.dlc = 8U;
    f.data[0] = 0x40U;
    f.data[1] = (uint8_t)(index & 0xFFU);
    f.data[2] = (uint8_t)((index >> 8) & 0xFFU);
    f.data[3] = subindex;
    (void)can_service_send(CAN_SVC_MASTER_PORT, &f);
}

static void can_svc_send_sdo_expedited_write_uint16(uint16_t index, uint8_t subindex, uint16_t value)
{
    can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.fd_format = 0U;
    f.id = 0x600U + (uint32_t)CAN_SVC_SLAVE_NODE_ID;
    f.dlc = 8U;
    f.data[0] = 0x2BU;
    f.data[1] = (uint8_t)(index & 0xFFU);
    f.data[2] = (uint8_t)((index >> 8) & 0xFFU);
    f.data[3] = subindex;
    f.data[4] = (uint8_t)(value & 0xFFU);
    f.data[5] = (uint8_t)((value >> 8) & 0xFFU);
    (void)can_service_send(CAN_SVC_MASTER_PORT, &f);
}

static void can_svc_send_nmt(uint8_t cs)
{
    can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.fd_format = 0U;
    f.id = 0x000U;
    f.dlc = 2U;
    f.data[0] = cs;
    f.data[1] = (uint8_t)CAN_SVC_SLAVE_NODE_ID;
    (void)can_service_send(CAN_SVC_MASTER_PORT, &f);
}

/* 0=未开始 1=已发1000 2=已发1001 3=已发1018:01 完成 */
static uint8_t s_goal1_step;
static uint32_t s_goal1_next_ms;
static uint8_t s_goal1_done;

static uint8_t s_ok_1000;
static uint8_t s_ok_1001;
static uint8_t s_ok_1018_01;

/* 0x1017 expedited 写后读回：0=等 goal1 全 OK 并延时 1=已发写等 0x60 2=已发读等 0x4B 3=结束 */
static uint8_t  s_1017_rw_step;
static uint32_t s_1017_deadline_ms;
static uint8_t  s_1017_rw_ok;

/*
 * NMT 第三步：0=等 1017 后延时 1=已发 Pre-op 等 HB 0x7F 2=已发 Start 等 0x05 3=已发 Stop 等 0x04
 *              4=已发 Start 等 0x05 5=完成
 */
static uint8_t  s_nmt3_phase;
static uint32_t s_nmt3_arm_deadline_ms;
static uint32_t s_nmt3_last_cmd_ms;
static uint8_t  s_nmt3_hb_latch;
static uint8_t  s_nmt3_ok;

int can_service_send(can_port_t port, const can_frame_t *frame)
{
    can_driver_t *drv = can_driver_from_port(port);
    if (drv == NULL || frame == NULL) {
        return -1;
    }
    return can_driver_send(drv, frame);
}

void can_service_process(void)
{
}

void can_service_tick_1ms(void)
{
}

void can_service_sdo_goal1_reads_tick(void)
{
    if (s_goal1_done != 0U) {
        return;
    }
    if (canopen_stage1_ready() == 0U) {
        return;
    }

    uint32_t now = HAL_GetTick();
    if (now < CAN_SVC_SDO_GOAL1_START_DELAY_MS) {
        return;
    }

    if (s_goal1_step == 0U) {
        can_svc_send_sdo_expedited_read(0x1000U, 0x00U);
        s_goal1_step = 1U;
        s_goal1_next_ms = now + CAN_SVC_SDO_GOAL1_STEP_GAP_MS;
        return;
    }

    if (s_goal1_step == 1U) {
        if (now < s_goal1_next_ms) {
            return;
        }
        can_svc_send_sdo_expedited_read(0x1001U, 0x00U);
        s_goal1_step = 2U;
        s_goal1_next_ms = now + CAN_SVC_SDO_GOAL1_STEP_GAP_MS;
        return;
    }

    if (s_goal1_step == 2U) {
        if (now < s_goal1_next_ms) {
            return;
        }
        can_svc_send_sdo_expedited_read(0x1018U, 0x01U);
        s_goal1_step = 3U;
        s_goal1_done = 1U;
    }
}

void can_service_sdo_1017_rw_tick(void)
{
    if (s_1017_rw_step >= 3U) {
        return;
    }
    if (canopen_stage1_ready() == 0U) {
        return;
    }
    if (can_service_sdo_goal1_all_ok() == 0U) {
        return;
    }

    uint32_t now = HAL_GetTick();

    if (s_1017_rw_step == 0U) {
        if (s_1017_deadline_ms == 0U) {
            s_1017_deadline_ms = now + CAN_SVC_SDO_1017_POST_GOAL1_MS;
#if CAN_SVC_DIAG_LOG
            can_driver_log_printf("1017 RW: goal1 OK, arm write in %ums (FDCAN2 thread)\r\n",
                                  (unsigned)CAN_SVC_SDO_1017_POST_GOAL1_MS);
#endif
            return;
        }
        if (now < s_1017_deadline_ms) {
            return;
        }
        can_svc_send_sdo_expedited_write_uint16(0x1017U, 0x00U, (uint16_t)CAN_SVC_SDO_1017_WRITE_VALUE);
        s_1017_rw_step = 1U;
        s_1017_deadline_ms = 0U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("1017 RW: TX expedited write 0x1017:00 val=%u ms (0x2B, FDCAN2 thread)\r\n",
                              (unsigned)CAN_SVC_SDO_1017_WRITE_VALUE);
#endif
    }
}

void can_service_on_port2_heartbeat(const can_frame_t *frame)
{
    if (frame == NULL) {
        return;
    }

    uint32_t hb_id = 0x700U + (uint32_t)CAN_SVC_SLAVE_NODE_ID;
    if (frame->id != hb_id) {
        return;
    }
    if (frame->dlc < 1U) {
        return;
    }

    uint8_t st = frame->data[0];

    if (s_nmt3_phase == 1U && st == CAN_SVC_HB_PRE_OPERATIONAL) {
        s_nmt3_hb_latch = 1U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("NMT3: HB state=0x7F Pre-op (recv thread)\r\n");
#endif
        return;
    }
    if (s_nmt3_phase == 2U && st == CAN_SVC_HB_OPERATIONAL) {
        s_nmt3_hb_latch = 1U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("NMT3: HB state=0x05 Operational (recv thread)\r\n");
#endif
        return;
    }
    if (s_nmt3_phase == 3U && st == CAN_SVC_HB_STOPPED) {
        s_nmt3_hb_latch = 1U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("NMT3: HB state=0x04 Stopped (recv thread)\r\n");
#endif
        return;
    }
    if (s_nmt3_phase == 4U && st == CAN_SVC_HB_OPERATIONAL) {
        s_nmt3_hb_latch = 1U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("NMT3: HB state=0x05 Operational (final, recv thread)\r\n");
#endif
    }
}

void can_service_nmt_step3_tick(void)
{
    if (s_nmt3_phase >= 5U) {
        return;
    }
    if (canopen_stage1_ready() == 0U) {
        return;
    }
    if (s_1017_rw_ok == 0U) {
        return;
    }

    uint32_t now = HAL_GetTick();

    if (s_nmt3_phase == 0U) {
        if (s_nmt3_arm_deadline_ms == 0U) {
            s_nmt3_arm_deadline_ms = now + CAN_SVC_NMT3_POST_1017_MS;
#if CAN_SVC_DIAG_LOG
            can_driver_log_printf("NMT3: arm after 1017 OK, start in %ums (FDCAN2)\r\n",
                                  (unsigned)CAN_SVC_NMT3_POST_1017_MS);
#endif
            return;
        }
        if (now < s_nmt3_arm_deadline_ms) {
            return;
        }
        can_svc_send_nmt(0x80U);
        s_nmt3_last_cmd_ms = now;
        s_nmt3_phase = 1U;
        s_nmt3_hb_latch = 0U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("NMT3: TX Enter Pre-op 0x80 node=%u (FDCAN2)\r\n",
                              (unsigned)CAN_SVC_SLAVE_NODE_ID);
#endif
        return;
    }

    if (s_nmt3_phase == 1U) {
        if (s_nmt3_hb_latch == 0U) {
            return;
        }
        if ((now - s_nmt3_last_cmd_ms) < CAN_SVC_NMT3_INTER_CMD_MS) {
            return;
        }
        can_svc_send_nmt(0x01U);
        s_nmt3_last_cmd_ms = now;
        s_nmt3_phase = 2U;
        s_nmt3_hb_latch = 0U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("NMT3: TX Start 0x01 -> expect HB 0x05 (FDCAN2)\r\n");
#endif
        return;
    }

    if (s_nmt3_phase == 2U) {
        if (s_nmt3_hb_latch == 0U) {
            return;
        }
        if ((now - s_nmt3_last_cmd_ms) < CAN_SVC_NMT3_INTER_CMD_MS) {
            return;
        }
        can_svc_send_nmt(0x02U);
        s_nmt3_last_cmd_ms = now;
        s_nmt3_phase = 3U;
        s_nmt3_hb_latch = 0U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("NMT3: TX Stop 0x02 -> expect HB 0x04 (FDCAN2)\r\n");
#endif
        return;
    }

    if (s_nmt3_phase == 3U) {
        if (s_nmt3_hb_latch == 0U) {
            return;
        }
        if ((now - s_nmt3_last_cmd_ms) < CAN_SVC_NMT3_INTER_CMD_MS) {
            return;
        }
        can_svc_send_nmt(0x01U);
        s_nmt3_last_cmd_ms = now;
        s_nmt3_phase = 4U;
        s_nmt3_hb_latch = 0U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("NMT3: TX Start 0x01 -> expect HB 0x05 final (FDCAN2)\r\n");
#endif
        return;
    }

    if (s_nmt3_phase == 4U) {
        if (s_nmt3_hb_latch == 0U) {
            return;
        }
        s_nmt3_phase = 5U;
        s_nmt3_ok = 1U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("NMT3: sequence complete PreOp->Op->Stop->Op (FDCAN2)\r\n");
#endif
    }
}

uint8_t can_service_nmt_step3_ok(void)
{
    return s_nmt3_ok;
}

uint8_t can_service_suppress_co_master_tick(void)
{
    return (uint8_t)((s_1017_rw_ok != 0U) && (s_nmt3_phase < 5U));
}

void can_service_on_port2_sdo_response(const can_frame_t *frame)
{
    if (frame == NULL) {
        return;
    }

    uint32_t sdo_tx = 0x580U + (uint32_t)CAN_SVC_SLAVE_NODE_ID;
    if (frame->id != sdo_tx) {
        return;
    }
    if (frame->dlc < 8U) {
        return;
    }

    const uint8_t *d = frame->data;

#if CAN_SVC_DIAG_LOG
    if ((s_1017_rw_step == 1U || s_1017_rw_step == 2U) && (d[0] == 0x80U)) {
        uint32_t ac = (uint32_t)d[4] | ((uint32_t)d[5] << 8U) | ((uint32_t)d[6] << 16U) | ((uint32_t)d[7] << 24U);
        can_driver_log_printf("1017 RW: SDO abort CS=0x80 idx=%02X%02X sub=%02X code=0x%08lX (recv thread)\r\n",
                              (unsigned)d[2], (unsigned)d[1], (unsigned)d[3], (unsigned long)ac);
    }
#endif

    /* 0x1000:00 expedited 4 bytes upload */
    if (d[0] == 0x43U && d[1] == 0x00U && d[2] == 0x10U && d[3] == 0x00U) {
        s_ok_1000 = 1U;
        return;
    }

    /* 0x1001:00 expedited 1 byte upload (CS 0x4F) */
    if (d[0] == 0x4FU && d[1] == 0x01U && d[2] == 0x10U && d[3] == 0x00U) {
        s_ok_1001 = 1U;
        return;
    }

    /* 0x1018:01 vendor id expedited 4 bytes */
    if (d[0] == 0x43U && d[1] == 0x18U && d[2] == 0x10U && d[3] == 0x01U) {
        s_ok_1018_01 = 1U;
        return;
    }

    /* 0x1017:00 写确认 -> 发读 */
    if (s_1017_rw_step == 1U && d[0] == 0x60U && d[1] == 0x17U && d[2] == 0x10U && d[3] == 0x00U) {
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("1017 RW: RX 0x60 write ack, TX read 0x1017:00 (recv thread)\r\n");
#endif
        can_svc_send_sdo_expedited_read(0x1017U, 0x00U);
        s_1017_rw_step = 2U;
        return;
    }

    /* 0x1017:00 expedited 2 字节读 */
    if (s_1017_rw_step == 2U && d[0] == 0x4BU && d[1] == 0x17U && d[2] == 0x10U && d[3] == 0x00U) {
        uint16_t v = (uint16_t)d[4] | (uint16_t)((uint16_t)d[5] << 8);
        if (v == (uint16_t)CAN_SVC_SDO_1017_WRITE_VALUE) {
            s_1017_rw_ok = 1U;
        }
        s_1017_rw_step = 3U;
#if CAN_SVC_DIAG_LOG
        can_driver_log_printf("1017 RW: RX read val=%u expect=%u %s (recv thread)\r\n", (unsigned)v,
                              (unsigned)CAN_SVC_SDO_1017_WRITE_VALUE,
                              (s_1017_rw_ok != 0U) ? "MATCH" : "MISMATCH");
#endif
    }
}

uint8_t can_service_sdo_goal1_all_ok(void)
{
    return (uint8_t)((s_ok_1000 != 0U) && (s_ok_1001 != 0U) && (s_ok_1018_01 != 0U));
}

uint8_t can_service_sdo_1017_rw_ok(void)
{
    return s_1017_rw_ok;
}

uint8_t can_service_target1_all_ok(void)
{
    return (uint8_t)((can_service_sdo_goal1_all_ok() != 0U) && (can_service_sdo_1017_rw_ok() != 0U)
                     && (can_service_nmt_step3_ok() != 0U));
}
