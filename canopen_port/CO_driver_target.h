/*
 * CANopenNode v4 目标层类型与宏（供 301/CO_driver.h 包含）；阶段 0 对接 can_service。
 */
#ifndef CO_DRIVER_TARGET_H
#define CO_DRIVER_TARGET_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef CO_DRIVER_CUSTOM
#include "CO_driver_custom.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define CO_LITTLE_ENDIAN       // 协议栈要求：小端
#define CO_SWAP_16(x) (x)      // 小端下无需交换
#define CO_SWAP_32(x) (x)
#define CO_SWAP_64(x) (x)

typedef uint_fast8_t bool_t;   // CANopen bool_t
typedef float float32_t;
typedef double float64_t;

typedef struct {
    uint16_t ident;            // 11 位标准 ID
    uint8_t dlc;               // 数据长度
    uint8_t data[8];           // 载荷
} CO_CANrxMsg_t;

#define CO_CANrxMsg_readIdent(msg)   (((const CO_CANrxMsg_t *)(msg))->ident)   // 从 RX 镜像读 ID
#define CO_CANrxMsg_readDLC(msg)     (((const CO_CANrxMsg_t *)(msg))->dlc)
#define CO_CANrxMsg_readData(msg)    (((const CO_CANrxMsg_t *)(msg))->data)

typedef struct {
    uint16_t ident;            // 过滤用 ID (+ RTR 位约定，见栈文档)
    uint16_t mask;
    void *object;
    void (*CANrx_callback)(void *object, void *message);
} CO_CANrx_t;

typedef struct {
    uint32_t ident;            // 打包：低 11 位 ID，11–14 DLC，15 RTR
    uint8_t DLC;               // 字节数 0–8
    uint8_t data[8];
    volatile bool_t bufferFull; // 发送队列占位（后续阶段）
    volatile bool_t syncFlag;   // 同步 PDO 窗口相关
} CO_CANtx_t;

typedef struct {
    void *CANptr;               // 指向 co_hw_handle_t 等板级上下文
    CO_CANrx_t *rxArray;
    uint16_t rxSize;
    CO_CANtx_t *txArray;
    uint16_t txSize;
    uint16_t CANerrorStatus;    // CO_CAN_ERR_* 位
    volatile bool_t CANnormal;
    volatile bool_t useCANrxFilters; // true 时优先硬件滤波（此处仍可能软件匹配）
    volatile bool_t bufferInhibitFlag;
    volatile bool_t firstCANtxMessage;
    volatile uint16_t CANtxCount;
    uint32_t errOld;
} CO_CANmodule_t;

typedef struct {
    void *addr;
    size_t len;
    uint8_t subIndexOD;
    uint8_t attr;
    void *addrNV;               // 非易失后端指针（后续存储功能）
} CO_storage_entry_t;

#define CO_LOCK_CAN_SEND(CAN_MODULE)     // 阶段 0：单线程主循环，空实现
#define CO_UNLOCK_CAN_SEND(CAN_MODULE)
#define CO_LOCK_EMCY(CAN_MODULE)
#define CO_UNLOCK_EMCY(CAN_MODULE)
#define CO_LOCK_OD(CAN_MODULE)
#define CO_UNLOCK_OD(CAN_MODULE)

#define CO_MemoryBarrier() ((void)0)   // Keil ARMCC5；阶段 2+ 可换编译器屏障

#define CO_FLAG_READ(rxNew)   ((rxNew) != NULL)
#define CO_FLAG_SET(rxNew)    do { CO_MemoryBarrier(); (rxNew) = (void *)1L; } while (0)
#define CO_FLAG_CLEAR(rxNew)  do { CO_MemoryBarrier(); (rxNew) = NULL; } while (0)

#ifdef __cplusplus
}
#endif

#endif /* CO_DRIVER_TARGET_H */
