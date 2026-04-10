/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fdcan.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stddef.h>

#include "stm32g4xx_hal_flash.h"
#include "stm32g4xx_hal_flash_ex.h"
#include "stm32g4xx_hal_cortex.h"
#include "stm32g4xx.h"
#include "board_led.h"
#include "product_config.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
void dma_print(const char* format, ...) {
    char buffer[128];
    va_list args;
    va_start(args, format);
    int len = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (len > 0) {
        HAL_UART_Transmit(&huart3, (uint8_t*)buffer, len, 1000);
    }
}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* --- Must match G4_OTA_BOOTLOADER bootloader_ota/boot_layout.h / boot_meta.h --- */
#define APP_SLOT_FLASH_BASE      0x08010000U /* Slot A link base (G4_OTA_APP.sct) */
#define APP_METADATA_PAGE_START  0x0800FC00U
#define APP_META_MAGIC             0xB007A51EU
#define APP_META_VERSION           2U
/** Same as bootloader boot_config.h BOOT_UPDATE_FLAG */
#define APP_BOOT_UPDATE_FLAG       (0xAA55AAAAU)
#define APP_META_SLOT_A            (0U)
#define APP_META_SLOT_B            (1U)
#define APP_META_SLOT_NONE         (0xFFU)
/** Match bootloader BOOT_OTA_TARGET_USE_INACTIVE */
#define APP_OTA_TARGET_USE_INACTIVE (0xFFU)

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t version;
    uint8_t active_slot;
    uint8_t pending_slot;
    uint8_t boot_attempts;
    uint8_t health_ok;
    uint32_t upgrade_state;
    uint8_t ota_target_slot;
    uint32_t ext_staged_len;          /**< Full .ota length on external SPI; 0 if none. */
    uint8_t ext_staged_slot;          /**< External SPI slot for pending install. */
    uint8_t ext_ota_staging_cursor;   /**< Next external SPI slot for paged UART (round-robin). */
    uint8_t ext_ota_pad[3];
    uint32_t ext_slot_image_len[3];   /**< Last successful paged .ota length per external SPI slot. */
    uint8_t reserved[214];
    uint32_t update_flag;
} app_boot_meta_t;

typedef char app_meta_size_chk[(sizeof(app_boot_meta_t) == 256U) ? 1 : -1];
typedef char app_meta_off_chk[(offsetof(app_boot_meta_t, update_flag) == 0xFCU) ? 1 : -1];

static void app_meta_fill_defaults(app_boot_meta_t *m)
{
    memset(m, 0, sizeof(*m));
    m->magic = APP_META_MAGIC;
    m->version = APP_META_VERSION;
    m->active_slot = 0U;
    m->pending_slot = 0xFFU;
    m->boot_attempts = 0U;
    m->health_ok = 0U;
    m->upgrade_state = 0U;
    m->ota_target_slot = APP_OTA_TARGET_USE_INACTIVE;
    m->ext_staged_len = 0U;
    m->ext_staged_slot = 0U;
    m->ext_ota_staging_cursor = 0U;
    m->ext_ota_pad[0] = 0U;
    m->ext_ota_pad[1] = 0U;
    m->ext_ota_pad[2] = 0U;
    m->ext_slot_image_len[0] = 0U;
    m->ext_slot_image_len[1] = 0U;
    m->ext_slot_image_len[2] = 0U;
    memset(m->reserved, 0, sizeof(m->reserved));
    m->update_flag = 0xFFFFFFFFU;
}

/** Erase metadata page and program full @a meta (Goal 3/4; same rules as bootloader boot_meta.c). */
static int app_meta_flash_program_page(const app_boot_meta_t *meta)
{
    FLASH_EraseInitTypeDef erase_init = {0};
    uint32_t page_error = 0xFFFFFFFFU;
    uint32_t page_index = (APP_METADATA_PAGE_START - FLASH_BASE) / FLASH_PAGE_SIZE;

    HAL_FLASH_Unlock();
    erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_init.Banks = FLASH_BANK_1;
    erase_init.Page = page_index;
    erase_init.NbPages = 1U;
    if (HAL_FLASHEx_Erase(&erase_init, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return -1;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_BSY | FLASH_FLAG_PROGERR | FLASH_SR_WRPERR | FLASH_FLAG_EOP);

    for (uint32_t off = 0U; off < sizeof(app_boot_meta_t); off += 8U) {
        uint64_t w = 0U;
        uint8_t copy_len = (uint8_t)((off + 8U > sizeof(app_boot_meta_t)) ? (sizeof(app_boot_meta_t) - off) : 8U);
        memcpy(&w, (const uint8_t *)meta + off, copy_len);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, APP_METADATA_PAGE_START + off, w) != HAL_OK) {
            HAL_FLASH_Lock();
            return -1;
        }
        (void)FLASH_WaitForLastOperation(500U);
    }
    HAL_FLASH_Lock();
    return 0;
}

static uint32_t app_meta_slot_flash_base(uint8_t slot_id)
{
    if (slot_id == APP_META_SLOT_A) {
        return 0x08010000U; /* BOOT_SLOT_A_START */
    }
    if (slot_id == APP_META_SLOT_B) {
        return 0x08020000U; /* BOOT_SLOT_B_START */
    }
    return 0U;
}

/** Set update_flag and reset into bootloader UART OTA (host: send .ota or raw bin after reset). */
static void app_request_bootloader_ota(void)
{
    app_boot_meta_t meta;
    memcpy(&meta, (const void *)APP_METADATA_PAGE_START, sizeof(meta));
    if (meta.magic != APP_META_MAGIC || meta.version != APP_META_VERSION) {
        app_meta_fill_defaults(&meta);
    }
    /* 0xFF: .ota header selects slot; raw bin uses bootloader inactive/meta rules */
    meta.ota_target_slot = APP_OTA_TARGET_USE_INACTIVE;
    meta.update_flag = APP_BOOT_UPDATE_FLAG;
    if (app_meta_flash_program_page(&meta) != 0) {
        dma_print("[ota] set update_flag FAILED\r\n");
        return;
    }
    dma_print("[ota] update_flag set, ota_target=inactive (use .ota header), resetting...\r\n");
    HAL_NVIC_SystemReset();
    while (1) {
    }
}

#define APP_OTA_LINE_MAX 48U

#define APP_UART_RING_SIZE 256U

static char s_app_ota_line[APP_OTA_LINE_MAX];
static uint8_t s_app_ota_line_len;

static uint8_t s_app_uart_ring[APP_UART_RING_SIZE];
static volatile uint16_t s_app_uart_ring_w;
static volatile uint16_t s_app_uart_ring_r;

static uint8_t s_uart1_rx_it_byte;

static void app_uart_ring_push_isr(uint8_t b)
{
    uint16_t w = s_app_uart_ring_w;
    uint16_t r = s_app_uart_ring_r;
    uint16_t next = (uint16_t)((w + 1U) % APP_UART_RING_SIZE);
    if (next == r) {
        s_app_uart_ring_r = (uint16_t)((r + 1U) % APP_UART_RING_SIZE);
    }
    s_app_uart_ring[w] = b;
    s_app_uart_ring_w = next;
}

static uint8_t app_uart_ring_pop(uint8_t *b)
{
    __disable_irq();
    uint16_t r = s_app_uart_ring_r;
    uint16_t w = s_app_uart_ring_w;
    if (r == w) {
        __enable_irq();
        return 0U;
    }
    *b = s_app_uart_ring[r];
    s_app_uart_ring_r = (uint16_t)((r + 1U) % APP_UART_RING_SIZE);
    __enable_irq();
    return 1U;
}

static void app_uart_feed_ota_line_byte(uint8_t rx, void (*request_ota)(void))
{
    if (rx == (uint8_t)'\r' || rx == (uint8_t)'\n') {
        if (s_app_ota_line_len >= APP_OTA_LINE_MAX) {
            s_app_ota_line_len = 0U;
            return;
        }
        s_app_ota_line[s_app_ota_line_len] = '\0';
        char *p = s_app_ota_line;
        while (*p == ' ' || *p == '\t') {
            p++;
        }
        size_t n = strlen(p);
        while (n > 0U && (p[n - 1U] == ' ' || p[n - 1U] == '\t')) {
            p[--n] = '\0';
        }
        if (*p != '\0') {
            if (strcmp(p, "#OTA") == 0 || strcmp(p, "OTA") == 0 || strcmp(p, "U") == 0
                || strcmp(p, "ENTER_OTA") == 0) {
                request_ota();
            }
        }
        s_app_ota_line_len = 0U;
        return;
    }
    /* LE32 size from host often contains 0x00; keeping it lets a later ENTER_OTA sit after NUL in the
     * same "line", and strlen() then never reaches ENTER_OTA (second OTA chain breaks). */
    if (rx < 0x20U && rx != (uint8_t)'\t') {
        s_app_ota_line_len = 0U;
        return;
    }
    if (s_app_ota_line_len + 1U >= APP_OTA_LINE_MAX) {
        s_app_ota_line_len = 0U;
        return;
    }
    s_app_ota_line[s_app_ota_line_len++] = (char)rx;
}

/** Drain IRQ ring and run line-based OTA trigger (`ENTER_OTA` / `#OTA` / `OTA` / `U` + CR/LF). */
static void app_uart_drain_ota_from_ring(void (*request_ota)(void))
{
    uint8_t rx;
    while (app_uart_ring_pop(&rx)) {
        app_uart_feed_ota_line_byte(rx, request_ota);
    }
}

static void app_uart_rx_it_start(void)
{
    if (HAL_UART_Receive_IT(&huart3, &s_uart1_rx_it_byte, 1U) != HAL_OK) {
        Error_Handler();
    }
}

/**
 * If we are the pending trial image, promote pending -> active so next OTA targets the other slot.
 */
static void app_meta_promote_pending_if_running(void)
{
    app_boot_meta_t meta;
    memcpy(&meta, (const void *)APP_METADATA_PAGE_START, sizeof(meta));
    if (meta.magic != APP_META_MAGIC || meta.version != APP_META_VERSION) {
        return;
    }
    if (meta.pending_slot != APP_META_SLOT_A && meta.pending_slot != APP_META_SLOT_B) {
        return;
    }
    if (app_meta_slot_flash_base(meta.pending_slot) != APP_SLOT_FLASH_BASE) {
        return;
    }
    meta.active_slot = meta.pending_slot;
    meta.pending_slot = APP_META_SLOT_NONE;
    if (app_meta_flash_program_page(&meta) == 0) {
        dma_print("[ab] pending -> active committed (running slot == pending)\r\n");
    } else {
        dma_print("[ab] pending -> active commit FAILED\r\n");
    }
}

/**
 * Step 2: if metadata page has no valid magic/version, erase page and write defaults
 * so bootloader sees meta=flash (refactor to shared header later).
 */
static void app_meta_commit_defaults_if_invalid(void)
{
    const uint32_t *w = (const uint32_t *)APP_METADATA_PAGE_START;
    if (w[0] == APP_META_MAGIC && w[1] == APP_META_VERSION) {
        return;
    }

    app_boot_meta_t meta;
    app_meta_fill_defaults(&meta);
    (void)app_meta_flash_program_page(&meta);
}

/**
 * Goal 4: after minimal init, tell bootloader this boot reached healthy APP (attempts=0, health_ok=1).
 * Call once after UART (and clock) are up so dma_print works.
 */
static void app_meta_mark_healthy_goal4(void)
{
    app_boot_meta_t meta;
    memcpy(&meta, (const void *)APP_METADATA_PAGE_START, sizeof(meta));
    if (meta.magic != APP_META_MAGIC || meta.version != APP_META_VERSION) {
        app_meta_fill_defaults(&meta);
    }
    if (meta.health_ok == 1U && meta.boot_attempts == 0U && meta.magic == APP_META_MAGIC
        && meta.version == APP_META_VERSION) {
        dma_print("[goal4] meta already healthy (attempts=0 health=1), skip flash write\r\n");
        return;
    }
    meta.boot_attempts = 0U;
    meta.health_ok = 1U;
    if (app_meta_flash_program_page(&meta) == 0) {
        dma_print("[goal4] APP marked healthy: boot_attempts=0 health_ok=1 meta commit ok\r\n");
    } else {
        dma_print("[goal4] APP mark healthy: meta program FAILED\r\n");
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
    SCB->VTOR = APP_SLOT_FLASH_BASE;
	__enable_irq();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  app_meta_commit_defaults_if_invalid();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_FDCAN3_Init();
  MX_SPI1_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  BoardLed_Init();
  BoardLed_SetMode(BOARD_LED_MODE_APP_RUN);
  dma_print("[app] %s\r\n", PRODUCT_APP_VERSION_STRING);
  dma_print("APP1: ENTER_OTA or #OTA / OTA / U + Enter -> Boot OTA (host tool sends ENTER_OTA)\r\n");
  dma_print("Bootloader Success\r\n");
  uint32_t t0 = HAL_GetTick();
  HAL_Delay(5);
  uint32_t dt = HAL_GetTick() - t0;
  if (dt >= 4U && dt <= 20U) {
      dma_print("HAL timebase OK (dt=%lu ms)\r\n", (unsigned long)dt);
  } else {
      dma_print("HAL timebase FAIL (dt=%lu ms)\r\n", (unsigned long)dt);
  }
  app_meta_promote_pending_if_running();
  app_meta_mark_healthy_goal4();
  app_uart_rx_it_start();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    BoardLed_Poll();
    app_uart_drain_ota_from_ring(app_request_bootloader_ota);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 20;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3) {
        return;
    }
    app_uart_ring_push_isr(s_uart1_rx_it_byte);
    (void)HAL_UART_Receive_IT(huart, &s_uart1_rx_it_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3) {
        return;
    }
    __HAL_UNLOCK(huart);
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(huart);
    }
    (void)HAL_UART_Receive_IT(huart, &s_uart1_rx_it_byte, 1U);
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
