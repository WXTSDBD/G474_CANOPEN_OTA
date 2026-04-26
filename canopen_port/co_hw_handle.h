#ifndef CO_HW_HANDLE_H
#define CO_HW_HANDLE_H

#include "can_types.h"

typedef struct {
    can_port_t port;   // 与 can_service_send / can_driver 一致的逻辑端口
} co_hw_handle_t;

#endif
