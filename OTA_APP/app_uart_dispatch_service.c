/*
 * app_uart_dispatch_service.c — mutual exclusion RX dispatcher.
 *
 * Mode CLI: parse text lines and trigger ENTER_OTA/#OTA/OTA/U.
 * Mode OTA: feed raw bytes into ota_paged_service (binary), CLI paused.
 */
#include "app_uart_dispatch_service.h"

#include "app_uart_trigger.h"
#include "ota_paged_service.h"
#include "uart_log.h"
#include "uart_out.h"
#include "stm32g4xx_hal.h"

#include <string.h>

typedef enum {
    UART_MODE_CLI = 0,
    UART_MODE_OTA_PAGED = 1,
} uart_mode_t;

static uart_mode_t s_mode = UART_MODE_CLI;

/* Simple CLI line buffer (reuses APP_OTA_LINE_MAX limits from app_config via app_uart_trigger.c). */
static char s_line[48];
static uint8_t s_line_len;

static void set_mode(uart_mode_t m)
{
    if (s_mode == m) {
        return;
    }
    s_mode = m;
    if (m == UART_MODE_CLI) {
        uart_out_set_mode(UART_OUT_MODE_NORMAL);
        LOGI("[app_uart] mode=CLI\r\n");
    } else {
        uart_out_set_mode(UART_OUT_MODE_OTA_ACTIVE);
        LOGI("[app_uart] mode=OTA_PAGED\r\n");
    }
}

static void cli_feed_byte(uint8_t rx)
{
    if (rx == (uint8_t)'\r' || rx == (uint8_t)'\n') {
        if (s_line_len >= sizeof(s_line)) {
            s_line_len = 0U;
            return;
        }
        s_line[s_line_len] = '\0';

        char *p = s_line;
        while (*p == ' ' || *p == '\t') {
            p++;
        }
        size_t n = strlen(p);
        while (n > 0U && (p[n - 1U] == ' ' || p[n - 1U] == '\t')) {
            p[--n] = '\0';
        }

        if (*p != '\0') {
            if (strcmp(p, "#OTA") == 0 || strcmp(p, "OTA") == 0 || strcmp(p, "U") == 0 || strcmp(p, "ENTER_OTA") == 0) {
                LOGI("[app_ota] enter paged (dispatcher)\r\n");
                /* IMPORTANT: emit the paged probe line while still in CLI mode,
                 * so host auto-probe can see "wait for image size" before logs are muted. */
                ota_paged_service_begin();
                set_mode(UART_MODE_OTA_PAGED);
            }
        }
        s_line_len = 0U;
        return;
    }

    /* Drop other control chars in CLI mode. */
    if (rx < 0x20U && rx != (uint8_t)'\t') {
        s_line_len = 0U;
        return;
    }

    if (s_line_len + 1U >= sizeof(s_line)) {
        s_line_len = 0U;
        return;
    }
    s_line[s_line_len++] = (char)rx;
}

void app_uart_dispatch_service_init(void)
{
    set_mode(UART_MODE_CLI);
    s_line_len = 0U;
}

void app_uart_dispatch_service_poll(void)
{
    uint8_t b;
    /* Limit work per poll to keep RTOS timing stable. */
    uint32_t n = 0U;
    const uint32_t max_per_poll = 256U;
    while (n < max_per_poll && app_uart_trigger_pop_byte(&b)) {
        n++;
        if (s_mode == UART_MODE_CLI) {
            cli_feed_byte(b);
        } else {
            ota_paged_service_feed_byte(b);
        }
    }

    /* Periodic RX diagnostics: ring overflow means bytes were dropped. */
    static uint32_t s_diag_t0 = 0U;
    uint32_t now = HAL_GetTick();
    if (s_diag_t0 == 0U) {
        s_diag_t0 = now;
    }
    if ((now - s_diag_t0) >= 1000U) {
        s_diag_t0 = now;
        uint32_t d = app_uart_trigger_drop_count_take();
        if (d != 0U) {
            LOGI("[app_uart] ring overflow drops=%lu B/s\r\n", (unsigned long)d);
        }
    }

    if (s_mode == UART_MODE_OTA_PAGED) {
        ota_paged_service_poll();
        ota_paged_state_t st = ota_paged_service_state();
        if (st == OTA_PAGED_DONE) {
            LOGI("[app_ota] paged: DONE -> back to CLI\r\n");
            set_mode(UART_MODE_CLI);
        } else if (st == OTA_PAGED_FAIL) {
            LOGI("[app_ota] paged: FAIL -> back to CLI\r\n");
            set_mode(UART_MODE_CLI);
        }
    }
}

