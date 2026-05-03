/*
 * flash_selftest.c — 固定地址 Hello 串测试 + 指定扇区反复擦写校验，LED 指示阶段。
 */
#include "flash_selftest.h"

#include "board_led.h"
#include "spi_flash_bus.h"
#include "uart_log.h"

#include <string.h>

#define STRESS_SECTOR   1
#define STRESS_ADDR     (STRESS_SECTOR * 4096)
#define TEST_SIZE       256
#define TEST_LOOPS      20
#define LOG_HEX8_N      (8U)

static uint8_t s_stress_write[TEST_SIZE];
static uint8_t s_stress_read[TEST_SIZE];

static void flash_self_log_hex8(const char *tag, const uint8_t *p)
{
    LOGI("%s %02X%02X%02X%02X %02X%02X%02X%02X\r\n", tag, p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]);
}

void FlashSelfTest_Run(W25QXX_Handle *hflash)
{
    HAL_GPIO_TogglePin(BOARD_LED_PORT, BOARD_LED_PIN_14);
    HAL_GPIO_TogglePin(BOARD_LED_PORT, BOARD_LED_PIN_13);
    HAL_GPIO_TogglePin(BOARD_LED_PORT, BOARD_LED_PIN_15);
    HAL_Delay(1000);
    BoardLed_On(BOARD_LED_PIN_13);

    uint8_t write_buf[] = "Hello W25Q128!";
    uint8_t read_buf[64] = {0};
    uint8_t sample8[LOG_HEX8_N];
    uint32_t test_addr = 0x000000; // 绝对地址 0 扇区开头

    spi_flash_bus_lock();
    LOGI("[flash_self] start abs=0x%08lX SR=0x%02X id=0x%04X\r\n", (unsigned long)test_addr,
         (unsigned)W25QXX_ReadSR(hflash), (unsigned)hflash->flash_id);

    BoardLed_On(BOARD_LED_PIN_14);
    if (W25QXX_Erase_Sector(hflash, test_addr / 4096) != W25QXX_OK) {
        LOGI("[flash_self] FAIL erase hello SR=0x%02X\r\n", (unsigned)W25QXX_ReadSR(hflash));
        spi_flash_bus_unlock();
        BoardLed_Panic_Chase_Forever();
    }
    BoardLed_Off(BOARD_LED_PIN_14);
    BoardLed_Blink(BOARD_LED_PIN_14, 2, 200);

    W25QXX_Read(hflash, sample8, test_addr, (uint16_t)LOG_HEX8_N);
    flash_self_log_hex8("[flash_self] post_erase0:", sample8);

    BoardLed_On(BOARD_LED_PIN_15);
    if (W25QXX_Write(hflash, write_buf, test_addr, sizeof(write_buf)) != W25QXX_OK) {
        LOGI("[flash_self] FAIL write hello SR=0x%02X\r\n", (unsigned)W25QXX_ReadSR(hflash));
        spi_flash_bus_unlock();
        BoardLed_Panic_Chase_Forever();
    }
    BoardLed_Off(BOARD_LED_PIN_15);
    BoardLed_Blink(BOARD_LED_PIN_15, 2, 200);

    BoardLed_On(BOARD_LED_PIN_13 | BOARD_LED_PIN_14);
    W25QXX_Read(hflash, read_buf, test_addr, sizeof(write_buf));
    BoardLed_Off(BOARD_LED_PIN_13 | BOARD_LED_PIN_14);

    if (memcmp(write_buf, read_buf, sizeof(write_buf)) == 0) {
        LOGI("[flash_self] hello OK (%u B)\r\n", (unsigned)sizeof(write_buf));
        BoardLed_Success_All_Blink(3, 200, 200);
        BoardLed_On(BOARD_LED_PIN_13);
        BoardLed_Off(BOARD_LED_PIN_14);
        BoardLed_Off(BOARD_LED_PIN_15);
    } else {
        LOGI("[flash_self] FAIL hello cmp SR=0x%02X\r\n", (unsigned)W25QXX_ReadSR(hflash));
        flash_self_log_hex8("[flash_self] exp:", write_buf);
        flash_self_log_hex8("[flash_self] got:", read_buf);
        spi_flash_bus_unlock();
        BoardLed_Panic_Chase_Forever();
    }

    for (uint16_t i = 0; i < TEST_SIZE; i++) {
        s_stress_write[i] = (uint8_t)i;
    }

    BoardLed_Blink(BOARD_LED_PIN_15, 3, 150);
    HAL_Delay(500);

    LOGI("[flash_self] stress sec=%u addr=0x%08X loops=%u\r\n", (unsigned)STRESS_SECTOR, (unsigned)STRESS_ADDR,
         (unsigned)TEST_LOOPS);

    uint32_t loop_cnt = 0;
    while (loop_cnt < TEST_LOOPS) {
        loop_cnt++;

        BoardLed_On(BOARD_LED_PIN_14);
        if (W25QXX_Erase_Sector(hflash, STRESS_SECTOR) != W25QXX_OK) {
            LOGI("[flash_self] FAIL erase stress loop=%lu SR=0x%02X\r\n", (unsigned long)loop_cnt,
                 (unsigned)W25QXX_ReadSR(hflash));
            spi_flash_bus_unlock();
            BoardLed_Panic_Chase_Forever();
        }
        BoardLed_Off(BOARD_LED_PIN_14);

        W25QXX_Read(hflash, s_stress_read, STRESS_ADDR, 16);
        for (int i = 0; i < 16; i++) {
            if (s_stress_read[i] != 0xFF) {
                LOGI("[flash_self] FAIL post_erase stress loop=%lu i=%d SR=0x%02X\r\n", (unsigned long)loop_cnt, i,
                     (unsigned)W25QXX_ReadSR(hflash));
                flash_self_log_hex8("[flash_self] head16 as 8:", s_stress_read);
                spi_flash_bus_unlock();
                BoardLed_Panic_Chase_Forever();
            }
        }
        BoardLed_Blink(BOARD_LED_PIN_14, 1, 100);

        BoardLed_On(BOARD_LED_PIN_15);
        if (W25QXX_Write(hflash, s_stress_write, STRESS_ADDR, TEST_SIZE) != W25QXX_OK) {
            LOGI("[flash_self] FAIL write stress loop=%lu SR=0x%02X\r\n", (unsigned long)loop_cnt,
                 (unsigned)W25QXX_ReadSR(hflash));
            spi_flash_bus_unlock();
            BoardLed_Panic_Chase_Forever();
        }
        BoardLed_Off(BOARD_LED_PIN_15);

        BoardLed_On(BOARD_LED_PIN_13 | BOARD_LED_PIN_15);
        W25QXX_Read(hflash, s_stress_read, STRESS_ADDR, TEST_SIZE);
        BoardLed_Off(BOARD_LED_PIN_13 | BOARD_LED_PIN_15);

        if (memcmp(s_stress_write, s_stress_read, TEST_SIZE) != 0) {
            LOGI("[flash_self] FAIL stress cmp loop=%lu SR=0x%02X\r\n", (unsigned long)loop_cnt,
                 (unsigned)W25QXX_ReadSR(hflash));
            flash_self_log_hex8("[flash_self] exp:", s_stress_write);
            flash_self_log_hex8("[flash_self] got:", s_stress_read);
            spi_flash_bus_unlock();
            BoardLed_Panic_Chase_Forever();
        }

        BoardLed_Blink(BOARD_LED_PIN_13, 1, 100);

        if (loop_cnt % 5 == 0) {
            BoardLed_Blink(BOARD_LED_PIN_15, 2, 200);
        }

        HAL_Delay(500);
    }

    LOGI("[flash_self] stress done OK\r\n");

    spi_flash_bus_unlock();

    BoardLed_On(BOARD_LED_MASK_ALL);
    HAL_Delay(2000);
    BoardLed_Off(BOARD_LED_MASK_ALL);
    BoardLed_On(BOARD_LED_PIN_13);
}
