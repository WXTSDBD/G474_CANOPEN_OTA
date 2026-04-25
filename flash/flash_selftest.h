/*
 * flash_selftest.h — 外部 W25Q 功能测试（擦、写、读比对 + 扇区压力循环）。
 * 须在 W25QXX_Init_Device() 成功后调用；日志经 boot_log（UART）。
 */
#ifndef FLASH_SELFTEST_H
#define FLASH_SELFTEST_H

#include "w25qxx.h"

/* hflash：已初始化的全局外部 Flash 句柄 */
void FlashSelfTest_Run(W25QXX_Handle *hflash);

#endif /* FLASH_SELFTEST_H */
