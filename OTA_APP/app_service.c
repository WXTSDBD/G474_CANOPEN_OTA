#include "app_service.h"
#include "app_config.h"
#include "uart_log.h"
#include "app_meta.h"
#include "app_uart_trigger.h"
#include "app_uart_dispatch_service.h"
#include "od_ext_registry.h"
#include "board_led.h"
#include "product_config.h"
#include "w25qxx.h"
#include "cmsis_os.h"
#include "stm32g4xx.h"

static UART_HandleTypeDef *s_app_ota_uart = NULL;

/* Mutual exclusion mode: CLI and OTA are dispatched from a single RX ring consumer. */

/**
 * HAL_Init 之后尽早调用：把向量表指到 APP 区（与链接脚本 Slot A 一致），并开总中断。
 */
void app_service_early_init(void)
{
    SCB->VTOR = APP_SLOT_FLASH_BASE;  // 向量表重定位，与 APP 起始地址一致
    __enable_irq();
}

/**
 * SystemClock_Config 之后、外设初始化之前：若 meta 页无效则写入默认 meta，供 bootloader 识别。
 */
void app_service_sysinit_hook(void)
{
    app_meta_commit_defaults_if_invalid();
}

/**
 * 外设（尤其 USART）初始化完成后调用：日志、UART OTA 行触发、LED、启动横幅、时间基自检、
 * A/B 晋升与健康标记，并启动串口接收中断。
 */
void app_service_init(UART_HandleTypeDef *huart)
{
    s_app_ota_uart = huart;
    uart_log_init(huart);

    {
        uint8_t rc = W25QXX_Init_Device();
        if (rc == 0U) {
            LOGI("[app_ota] w25 init OK id=0x%04X\r\n", (unsigned)hflash.flash_id);
        } else {
            LOGI("[app_ota] w25 init FAIL rc=%u\r\n", (unsigned)rc);
        }
    }

    app_uart_trigger_init(huart);
    BoardLed_Init();
    BoardLed_SetMode(BOARD_LED_MODE_APP_RUN);
    /* [app] 前缀与上位机约定见 ../../py_scrip/UART_HOST_PARSE.md（勿改前缀） */
    LOGI("[app] %s\r\n", PRODUCT_APP_VERSION_STRING);
    LOGI("APP1: ENTER_OTA or #OTA / OTA / U + Enter -> Boot OTA (host tool sends ENTER_OTA)\r\n");
    LOGI("Bootloader Success\r\n");
    uint32_t t0 = HAL_GetTick();  // 延时前时间戳，用于检测 SysTick/时间基是否正常
    HAL_Delay(5);
    uint32_t dt = HAL_GetTick() - t0;  // 期望约 5ms，异常则 HAL 时间基可能未工作
    if (dt >= 4U && dt <= 20U) {
        LOGI("HAL timebase OK (dt=%lu ms)\r\n", (unsigned long)dt);
    } else {
        LOGI("HAL timebase FAIL (dt=%lu ms)\r\n", (unsigned long)dt);
    }
    app_meta_promote_pending_if_running();
    app_meta_mark_healthy_goal4();
    app_uart_trigger_rx_it_start();
    app_uart_dispatch_service_init();
}

/**
 * 周期性调用：处理 UART 环形缓冲与 OTA 行命令；LED 轮询默认关闭，需要时取消 BoardLed_Poll 前注释。
 */
void app_service_poll(void)
{
//    BoardLed_Poll();  // 需要板载运行灯闪烁时取消注释
    app_uart_dispatch_service_poll();
}

int cnt;  // OTA 任务内分频计数，用于 PC15 调试闪烁

/**
 * FreeRTOS 中 OTA 相关任务入口：循环内调用 app_service_poll 并 osDelay 让出 CPU。
 * app_service_init 已在 main 的 osKernelStart 之前调用，此处不再重复初始化。
 */
void OTA_Task_Entry(void const * argument)
{
  (void)argument;  // CMSIS-RTOS 任务参数，当前未用

  for (;;)
  {
	  cnt++;  // 每周期递增，用于粗略分频闪烁
	  if (cnt > 500)
	  {
	  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);  // 调试：PC15 电平翻转
	  cnt = 0;  // 计数复位

	  }
	od_ext_registry_ota_flash_poll();
	app_service_poll();
    osDelay(1);  // 任务延时 1 tick，避免空转占满 CPU
  }
}
