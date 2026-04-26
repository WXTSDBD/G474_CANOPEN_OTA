/*
 * 服务层：对上提供与 HAL 无关的发送/策略接口；内部转 can_driver。
 */
#ifndef CAN_SERVICE_H
#define CAN_SERVICE_H

#include "can_types.h"

#ifndef CAN_SVC_SDO_1017_WRITE_VALUE
#define CAN_SVC_SDO_1017_WRITE_VALUE 2000U
#endif

int can_service_send(can_port_t port, const can_frame_t *frame);

void can_service_process(void);

void can_service_tick_1ms(void);

/** 嵌入式主站：目标 1 第一步 — 依次 expedited 读 0x1000 / 0x1001 / 0x1018:01（在 FDCAN2 线程周期调用） */
void can_service_sdo_goal1_reads_tick(void);

/** PORT_2 收到从站 SDO 应答（0x580+NodeId）时由 COMMUNICATION 调用 */
void can_service_on_port2_sdo_response(const can_frame_t *frame);

/** 调试/验收：三步应答是否均解析成功 */
uint8_t can_service_sdo_goal1_all_ok(void);

/**
 * 目标一第二步：在 goal1 全 OK 后写 0x1017:00（UINT16）再读回校验（FDCAN2 线程周期调用）。
 * 写入值默认 2000 ms，可宏 CAN_SVC_SDO_1017_WRITE_VALUE 覆盖。
 */
void can_service_sdo_1017_rw_tick(void);

/** 写读回与期望值一致时为 1 */
uint8_t can_service_sdo_1017_rw_ok(void);

/**
 * 目标一第三步：0x1017 成功后在 FDCAN2 发 NMT 序列 Pre-op -> Start -> Stop -> Start，
 * 在 PORT_2 收 0x700+NodeId 心跳首字节校验 0x7F/0x05/0x04/0x05。
 */
void can_service_nmt_step3_tick(void);

/** PORT_2 收到心跳帧时由 COMMUNICATION 调用（接收线程） */
void can_service_on_port2_heartbeat(const can_frame_t *frame);

/** 第三步整体验收通过 */
uint8_t can_service_nmt_step3_ok(void);

/** 为 1 时暂停 can_driver_app_co_master_tick，避免与 NMT3 脚本抢总线 */
uint8_t can_service_suppress_co_master_tick(void);

/** 目标一汇总：goal1 读 + 0x1017 写读回 + NMT 第三步 均通过 */
uint8_t can_service_target1_all_ok(void);

#endif
