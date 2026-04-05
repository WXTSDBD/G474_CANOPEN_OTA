/**
 * @file board_led.h
 * @brief G4 board LEDs: GPIOC PC13/PC14/PC15, active low.
 *
 * - Low-level: BoardLed_On/Off/Blink (blocking) for self-test.
 * - Non-blocking patterns: BoardLed_Init / BoardLed_SetMode / BoardLed_Poll.
 *
 * Keep this file copy-identical in G4_OTA_BOOTLOADER and G4_OTA_APP.
 */
#ifndef BOARD_LED_H
#define BOARD_LED_H

#include "stm32g4xx_hal.h"
#include <stdint.h>

#define BOARD_LED_PORT          GPIOC
#define BOARD_LED_PIN_13        GPIO_PIN_13
#define BOARD_LED_PIN_14        GPIO_PIN_14
#define BOARD_LED_PIN_15        GPIO_PIN_15
#define BOARD_LED_MASK_ALL      (GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15)

void BoardLed_On(uint16_t pin_mask);
void BoardLed_Off(uint16_t pin_mask);
void BoardLed_Toggle(uint16_t pin_mask);

void BoardLed_Blink(uint16_t pin_mask, uint8_t times, uint16_t period_ms);
void BoardLed_Panic_Chase_Forever(void);
void BoardLed_Success_All_Blink(uint8_t repeats, uint16_t on_ms, uint16_t off_ms);
void BoardLed_FlashInitFail_Forever(void);

/** Non-blocking LED patterns (call BoardLed_Poll from main loop). */
typedef enum {
    BOARD_LED_MODE_OFF = 0,
    BOARD_LED_MODE_IDLE,
    /** Slow chase — bootloader waiting for UART / probe */
    BOARD_LED_MODE_BOOTLOADER_WAIT,
    /** Host sending image bytes */
    BOARD_LED_MODE_OTA_RECEIVING,
    /** Erasing / programming flash */
    BOARD_LED_MODE_OTA_FLASHING,
    /** OTA finished (shown briefly before reset) */
    BOARD_LED_MODE_OTA_SUCCESS,
    /** Application main-loop heartbeat */
    BOARD_LED_MODE_APP_RUN,
    /** Recoverable error (e.g. UART timeout) */
    BOARD_LED_MODE_ERROR,
    /** Fatal — use Poll in tight loop */
    BOARD_LED_MODE_FATAL,
} BoardLedMode_t;

void BoardLed_Init(void);
void BoardLed_SetMode(BoardLedMode_t mode);
BoardLedMode_t BoardLed_GetMode(void);
void BoardLed_Poll(void);

#endif /* BOARD_LED_H */
