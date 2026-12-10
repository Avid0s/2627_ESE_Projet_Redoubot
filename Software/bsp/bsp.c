#include "bsp.h"
#include "bsp_io.h"
#include "bsp_motion.h"
#include "bsp_power.h"
#include "bsp_sensors.h"
#include "main.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

static SemaphoreHandle_t i2c3_mutex = NULL;
static SemaphoreHandle_t log_mutex  = NULL;

bool bsp_init(void)
{
    if (i2c3_mutex == NULL) {
        i2c3_mutex = xSemaphoreCreateMutex();
    }
    if (log_mutex == NULL) {
        log_mutex = xSemaphoreCreateMutex();
    }

    bool ok = true;
    ok &= bsp_io_init();
    ok &= bsp_motion_init();
    ok &= bsp_power_init();
    ok &= bsp_sensors_init();
    return ok;
}

void bsp_process(void)
{
    bsp_io_process();
    bsp_motion_process();
    bsp_power_process();
    bsp_sensors_process();
}

uint32_t bsp_get_tick(void)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        return (uint32_t)xTaskGetTickCount();
    }
    return HAL_GetTick();
}

void bsp_delay_ms(uint32_t ms)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        vTaskDelay(pdMS_TO_TICKS(ms));
    } else {
        HAL_Delay(ms);
    }
}

bool bsp_i2c3_lock(uint32_t timeout_ms)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING || i2c3_mutex == NULL) {
        return true;
    }
    return (xSemaphoreTake(i2c3_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE);
}

void bsp_i2c3_unlock(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && i2c3_mutex != NULL) {
        xSemaphoreGive(i2c3_mutex);
    }
}

bool bsp_log_lock(uint32_t timeout_ms)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING || log_mutex == NULL) {
        return true;
    }
    return (xSemaphoreTake(log_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE);
}

void bsp_log_unlock(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && log_mutex != NULL) {
        xSemaphoreGive(log_mutex);
    }
}
