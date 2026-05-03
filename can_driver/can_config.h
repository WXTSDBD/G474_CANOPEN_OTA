/*
 * 板级 CAN 配置说明（无 HAL 符号）：
 * - 逻辑路数由 can_types.h 中 CAN_PORT_COUNT / can_port_t 定义。
 * - 与 CubeMX 的对应关系在 board_can.c 的句柄表中维护：下标 0=FDCAN1, 1=FDCAN2, 2=FDCAN3。
 * - 改 ioc 后若增删外设，请同步：CAN_PORT_COUNT、句柄表、MX_FDCANx_Init 调用顺序。
 *
 * CANopen OTA 控制面仍为 SDO/字典（例如 0x2000 / 0x2002 / 0x2003）；OTA_FD_* 仅供后续
 * 「私有 CAN FD 数据面」选用：帧载荷 layout 约定为：
 *   - Byte [0..3] : image offset，uint32_t little-endian
 *   - Byte [4..]  : 固件连续字节；本帧有效长度 = (CAN FD DLC 字节数) - 4，满 DLC=64 时最多 60 字节数据
 * 标准帧 ID：OTA_FD_RX_STD_ID，须避开 0x600+node … 0x67F（SDO 请求）、0x580+node … 0x5FF（SDO 应答）、
 * 0x700+node … 0x77F（心跳）等 CiA301 常用范围。默认使用 0x6E0+NODE（高于 0x67F、低于 0x700）。
 */
#ifndef CAN_CONFIG_H
#define CAN_CONFIG_H

#include "can_types.h"

/** 编译期开关：私有 CAN FD OTA 数据通路（driver/协议栈后续步骤消费；默认关闭不改变行为）。 */
#ifndef OTA_FD_PROTOCOL_ENABLE
/** 默认打开：MCU 接收 `OTA_FD_RX_STD_ID` + CAN FD（offset+payload）；PC send-file-fd 可后续接上。仅用 SDO/0x2010 时用 product_config `-DOTA_FD_PROTOCOL_ENABLE=0` 或在此处改为 0。 */
#define OTA_FD_PROTOCOL_ENABLE  1U
#endif

/**
 * OTA FD 帧监听的逻辑 CAN 端口，须与 board_can.c 中 s_hfdcan_table[] 一致。
 * 当前工程：CAN_PORT_1 = FDCAN1（与 CANopenNode 从站同口常见）；若改用 FDCAN2/3，只改编译宏与滤波。
 */
#ifndef OTA_FD_CAN_PORT
#define OTA_FD_CAN_PORT  CAN_PORT_1
#endif

/**
 * OTA FD 下行（主机 → 本机）使用的 11-bit 标准 ID。
 * OTA_FD_BIND_NODE_ID 应与 CANOPEN_NODE_ID（见 canopen_stage1.c）一致，便于按节点分段地址空间。
 */
#ifndef OTA_FD_BIND_NODE_ID
#define OTA_FD_BIND_NODE_ID  10U
#endif

#ifndef OTA_FD_RX_STD_ID
#define OTA_FD_RX_STD_ID  (0x6E0U + (uint32_t)(OTA_FD_BIND_NODE_ID))
#endif

/**
 * FD OTA：主机每发一帧 FD 下行后（见 OTA_FD_RX_STD_ID），本机在一帧经典 8 字节应答上可选回复（MCU→主机）。
 * 须避让 SDO/NMT/heartbeat 等同 OTA_FD_RX_STD_ID。
 */
#ifndef OTA_FD_ACK_ENABLE
#define OTA_FD_ACK_ENABLE  1U
#endif

#ifndef OTA_FD_ACK_STD_ID
#define OTA_FD_ACK_STD_ID  (0x6F0U + (uint32_t)(OTA_FD_BIND_NODE_ID))
#endif

#endif
