#include "app_uart_trigger.h"
#include "app_config.h"

#include <string.h>

#include "stm32g4xx_hal.h"

extern void Error_Handler(void);

static UART_HandleTypeDef *s_uart;              // 本模块绑定的 UART，用于 Receive_IT
static USART_TypeDef *s_uart_instance;          // 与 s_uart->Instance 相同，回调里过滤非本口
static uint8_t s_uart_rx_it_byte;               // 单字节 IT 接收缓冲
static char s_app_ota_line[APP_OTA_LINE_MAX];   // 行解析缓冲
static uint8_t s_app_ota_line_len;              // 当前行已收集长度
static uint8_t s_app_uart_ring[APP_UART_RING_SIZE];  // ISR→任务环形队列数据区
static volatile uint16_t s_app_uart_ring_w;     // 环写指针（ISR 写）
static volatile uint16_t s_app_uart_ring_r;     // 环读指针（任务读）
static uint8_t s_rx_paused;                    // 1=RX IT paused (paged OTA owns UART)
static volatile uint32_t s_ring_drop_cnt;       // ring overflow drop counter (bytes)

/**
 * ISR 内调用：写入一字节到环形缓冲；满时丢弃最旧数据，避免阻塞 ISR。
 */
static void app_uart_ring_push_isr(uint8_t b)
{
    uint16_t w = s_app_uart_ring_w;  // 快照写指针
    uint16_t r = s_app_uart_ring_r;  // 快照读指针
    uint16_t next = (uint16_t)((w + 1U) % APP_UART_RING_SIZE);  // 写入后的写位置
    if (next == r) {
        s_ring_drop_cnt++;
        s_app_uart_ring_r = (uint16_t)((r + 1U) % APP_UART_RING_SIZE);  // 满则丢最旧一字节
    }
    s_app_uart_ring[w] = b;
    s_app_uart_ring_w = next;
}

/**
 * 任务上下文弹出环形缓冲一字节；空则返回 0。内部关中断保证与 ISR 的并发安全。
 */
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

uint8_t app_uart_trigger_pop_byte(uint8_t *b)
{
    if (b == NULL) {
        return 0U;
    }
    return app_uart_ring_pop(b);
}

uint32_t app_uart_trigger_drop_count_take(void)
{
    __disable_irq();
    uint32_t c = s_ring_drop_cnt;
    s_ring_drop_cnt = 0U;
    __enable_irq();
    return c;
}

/**
 * 将一字节送入行解析状态机；遇换行则去空白后比对 OTA 关键词并可选调用 request_ota。
 */
static void app_uart_feed_ota_line_byte(uint8_t rx, void (*request_ota)(void))
{
    if (rx == (uint8_t)'\r' || rx == (uint8_t)'\n') {
        if (s_app_ota_line_len >= APP_OTA_LINE_MAX) {
            s_app_ota_line_len = 0U;
            return;
        }
        s_app_ota_line[s_app_ota_line_len] = '\0';
        char *p = s_app_ota_line;  // 跳过前导空白后的命令起点
        while (*p == ' ' || *p == '\t') {
            p++;
        }
        size_t n = strlen(p);  // 去尾部空白用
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
    /* 主机侧 LE32 长度里常含 0x00，保留行内 NUL 以便后续仍能收到 ENTER_OTA */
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

/**
 * 绑定用于 OTA 行命令的 UART；后续回调仅处理该 Instance。
 */
void app_uart_trigger_init(UART_HandleTypeDef *huart)
{
    s_uart = huart;
    s_uart_instance = (huart != NULL) ? huart->Instance : NULL;
}

/**
 * 启动首字节中断接收；失败进入 Error_Handler。需在 MX_USARTx_UART_Init 之后调用。
 */
void app_uart_trigger_rx_it_start(void)
{
    if (s_uart == NULL) {
        return;
    }
    if (s_rx_paused != 0U) {
        return;
    }
    if (HAL_UART_Receive_IT(s_uart, &s_uart_rx_it_byte, 1U) != HAL_OK) {
        Error_Handler();
    }
}

void app_uart_trigger_pause_and_flush(void)
{
    s_rx_paused = 1U;
    if (s_uart != NULL) {
        (void)HAL_UART_AbortReceive_IT(s_uart);
    }
    __disable_irq();
    s_app_uart_ring_w = 0U;
    s_app_uart_ring_r = 0U;
    s_app_ota_line_len = 0U;
    __enable_irq();
}

void app_uart_trigger_resume_rx_it(void)
{
    s_rx_paused = 0U;
    app_uart_trigger_rx_it_start();
}

/**
 * 在任务或主循环中调用：排空环形缓冲并完成行解析；request_ota 一般为 app_request_bootloader_ota。
 */
void app_uart_trigger_poll(void (*request_ota)(void))
{
    uint8_t rx;  // 从环中取出的单字节
    while (app_uart_ring_pop(&rx)) {
        app_uart_feed_ota_line_byte(rx, request_ota);
    }
}

/**
 * HAL 接收完成回调：字节入环并再次启动 1 字节接收。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (s_uart_instance == NULL || huart->Instance != s_uart_instance) {
        return;
    }
    if (s_rx_paused != 0U) {
        return;
    }
    app_uart_ring_push_isr(s_uart_rx_it_byte);
    (void)HAL_UART_Receive_IT(huart, &s_uart_rx_it_byte, 1U);
}

/**
 * HAL 错误回调：解锁句柄、清 ORE、恢复接收，避免卡死在错误态。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (s_uart_instance == NULL || huart->Instance != s_uart_instance) {
        return;
    }
    if (s_rx_paused != 0U) {
        return;
    }
    __HAL_UNLOCK(huart);
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(huart);
    }
    (void)HAL_UART_Receive_IT(huart, &s_uart_rx_it_byte, 1U);
}
