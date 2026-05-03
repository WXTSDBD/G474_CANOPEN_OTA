#include "spi_flash_bus.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

static SemaphoreHandle_t s_recursive_mx;

static void spi_flash_bus_ensure(void)
{
    if (s_recursive_mx != NULL) {
        return;
    }
    taskENTER_CRITICAL();
    if (s_recursive_mx == NULL) {
        s_recursive_mx = xSemaphoreCreateRecursiveMutex();
    }
    taskEXIT_CRITICAL();
}

void spi_flash_bus_lock(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        return;
    }
    spi_flash_bus_ensure();
    if (s_recursive_mx != NULL) {
        (void)xSemaphoreTakeRecursive(s_recursive_mx, portMAX_DELAY);
    }
}

void spi_flash_bus_unlock(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        return;
    }
    if (s_recursive_mx != NULL) {
        (void)xSemaphoreGiveRecursive(s_recursive_mx);
    }
}
