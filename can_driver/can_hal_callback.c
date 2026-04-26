/*
 * HAL 回调粘合层：放在 can_driver 侧，避免业务模块包含 HAL FDCAN 头文件。
 * 与 CubeMX 生成的 HAL_FDCAN_IRQHandler 调用链衔接。
 */
#include "can_driver.h"
#include "fdcan.h"

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    (void)RxFifo0ITs;
    can_driver_t *drv = can_driver_from_handle(hfdcan);
    if (drv != NULL) {
        can_driver_irq_handler(drv);
    }
}
