#include "board_led.h"

void BoardLed_On(uint16_t pin_mask)
{
    HAL_GPIO_WritePin(BOARD_LED_PORT, pin_mask, GPIO_PIN_RESET);
}

void BoardLed_Off(uint16_t pin_mask)
{
    HAL_GPIO_WritePin(BOARD_LED_PORT, pin_mask, GPIO_PIN_SET);
}

void BoardLed_Toggle(uint16_t pin_mask)
{
    HAL_GPIO_TogglePin(BOARD_LED_PORT, pin_mask);
}

void BoardLed_Blink(uint16_t pin_mask, uint8_t times, uint16_t period_ms)
{
    for (uint8_t i = 0; i < times; i++) {
        BoardLed_On(pin_mask);
        HAL_Delay(period_ms / 2);
        BoardLed_Off(pin_mask);
        HAL_Delay(period_ms / 2);
    }
}

void BoardLed_Panic_Chase_Forever(void)
{
    for (;;) {
        BoardLed_On(BOARD_LED_PIN_13);
        HAL_Delay(100);
        BoardLed_Off(BOARD_LED_PIN_13);
        BoardLed_On(BOARD_LED_PIN_14);
        HAL_Delay(100);
        BoardLed_Off(BOARD_LED_PIN_14);
        BoardLed_On(BOARD_LED_PIN_15);
        HAL_Delay(100);
        BoardLed_Off(BOARD_LED_PIN_15);
    }
}

void BoardLed_Success_All_Blink(uint8_t repeats, uint16_t on_ms, uint16_t off_ms)
{
    for (uint8_t i = 0; i < repeats; i++) {
        BoardLed_On(BOARD_LED_MASK_ALL);
        HAL_Delay(on_ms);
        BoardLed_Off(BOARD_LED_MASK_ALL);
        HAL_Delay(off_ms);
    }
}

void BoardLed_FlashInitFail_Forever(void)
{
    for (;;) {
        BoardLed_Blink(BOARD_LED_PIN_14, 1, 200);
    }
}

/* ---------- Non-blocking pattern engine ---------- */

static BoardLedMode_t s_mode = BOARD_LED_MODE_OFF;
static uint32_t s_last_ms;
static uint8_t s_step;
static uint8_t s_subphase;

static const uint16_t k_pins[3] = { BOARD_LED_PIN_13, BOARD_LED_PIN_14, BOARD_LED_PIN_15 };

static void led_all_off(void)
{
    BoardLed_Off(BOARD_LED_MASK_ALL);
}

void BoardLed_Init(void)
{
    s_mode = BOARD_LED_MODE_OFF;
    s_last_ms = 0U;
    s_step = 0U;
    s_subphase = 0U;
    led_all_off();
}

void BoardLed_SetMode(BoardLedMode_t mode)
{
    s_mode = mode;
    s_last_ms = HAL_GetTick();
    s_step = 0U;
    s_subphase = 0U;
    led_all_off();
}

BoardLedMode_t BoardLed_GetMode(void)
{
    return s_mode;
}

void BoardLed_Poll(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = (uint32_t)(now - s_last_ms);

    switch (s_mode) {
    case BOARD_LED_MODE_OFF:
    case BOARD_LED_MODE_IDLE:
        led_all_off();
        return;

    case BOARD_LED_MODE_BOOTLOADER_WAIT:
        if (elapsed < 180U) {
            return;
        }
        s_last_ms = now;
        led_all_off();
        BoardLed_On(k_pins[s_step % 3U]);
        s_step = (uint8_t)((s_step + 1U) % 3U);
        return;

    case BOARD_LED_MODE_OTA_RECEIVING:
        if (elapsed < 100U) {
            return;
        }
        s_last_ms = now;
        if ((s_step & 1U) == 0U) {
            led_all_off();
            BoardLed_On(BOARD_LED_PIN_13);
        } else {
            BoardLed_Off(BOARD_LED_PIN_13);
        }
        s_step++;
        return;

    case BOARD_LED_MODE_OTA_FLASHING:
        if (elapsed < 120U) {
            return;
        }
        s_last_ms = now;
        led_all_off();
        if ((s_step & 1U) == 0U) {
            BoardLed_On(BOARD_LED_PIN_14);
        } else {
            BoardLed_On(BOARD_LED_PIN_15);
        }
        s_step++;
        return;

    case BOARD_LED_MODE_OTA_SUCCESS:
        if (s_subphase < 3U) {
            if (elapsed < 150U) {
                return;
            }
            s_last_ms = now;
            if ((s_step & 1U) == 0U) {
                BoardLed_On(BOARD_LED_MASK_ALL);
            } else {
                led_all_off();
                s_subphase++;
            }
            s_step++;
        } else {
            if (elapsed < 200U) {
                return;
            }
            s_last_ms = now;
            led_all_off();
            BoardLed_On(k_pins[s_step % 3U]);
            s_step = (uint8_t)((s_step + 1U) % 3U);
        }
        return;

    case BOARD_LED_MODE_APP_RUN:
        if (elapsed < 250U) {
            return;
        }
        s_last_ms = now;
        led_all_off();
        BoardLed_On(k_pins[s_step % 3U]);
        s_step = (uint8_t)((s_step + 1U) % 3U);
        return;

    case BOARD_LED_MODE_ERROR:
        if (elapsed < 80U) {
            return;
        }
        s_last_ms = now;
        if ((s_step & 1U) == 0U) {
            BoardLed_On(BOARD_LED_MASK_ALL);
        } else {
            led_all_off();
        }
        s_step++;
        return;

    case BOARD_LED_MODE_FATAL:
        if (elapsed < 60U) {
            return;
        }
        s_last_ms = now;
        led_all_off();
        BoardLed_On(k_pins[s_step % 3U]);
        s_step = (uint8_t)((s_step + 1U) % 3U);
        return;

    default:
        led_all_off();
        return;
    }
}
