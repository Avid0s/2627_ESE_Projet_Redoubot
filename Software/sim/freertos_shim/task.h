#ifndef TASK_H
#define TASK_H

#include "FreeRTOS.h"

#include <stdbool.h>

/* Standard FreeRTOS task APIs used by app/ */
TickType_t xTaskGetTickCount(void);
void       vTaskDelayUntil(TickType_t *pxPreviousWakeTime, TickType_t xTimeIncrement);
BaseType_t xTaskCreate(TaskFunction_t pxTaskCode,
                       const char * const pcName,
                       const uint32_t usStackDepth,
                       void * const pvParameters,
                       UBaseType_t uxPriority,
                       TaskHandle_t * const pxCreatedTask);
void       vTaskStartScheduler(void);

#define taskENTER_CRITICAL()     sim_rtos_enter_critical()
#define taskEXIT_CRITICAL()      sim_rtos_exit_critical()
#define taskDISABLE_INTERRUPTS() ((void)0)

/* Host simulator control APIs */
void sim_rtos_enter_critical(void);
void sim_rtos_exit_critical(void);
void sim_rtos_reset(void);
void sim_rtos_step_to(uint32_t target_ms);
void sim_rtos_advance_ms(uint32_t delta_ms);
void sim_rtos_set_tick_hook(void (*hook)(uint32_t now_ms, uint32_t dt_ms));
uint32_t sim_rtos_get_tick_ms(void);
int  sim_rtos_get_task_count(void);
void sim_rtos_stop_all(void);

#endif /* TASK_H */
