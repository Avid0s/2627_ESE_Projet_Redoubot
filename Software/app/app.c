#include "app.h"
#include "app_io.h"
#include "app_motion.h"
#include "app_power.h"
#include "app_sensors.h"
#include "app_test.h"
#include "bsp.h"
#include "bsp_io.h"
#include "bsp_motion.h"
#include "FreeRTOS.h"
#include "task.h"

#define APP_SCAN_TURN_SPEED         300

#define APP_TASK_PRIO_MAIN          1
#define APP_TASK_PRIO_SENSORS       2
#define APP_TASK_PRIO_POWER         2
#define APP_TASK_PRIO_IO            3
#define APP_TASK_PRIO_MOTION        4

#define APP_TASK_STACK_IO           256u
#define APP_TASK_STACK_POWER        256u
#define APP_TASK_STACK_MOTION       384u
#define APP_TASK_STACK_SENSORS      384u
#define APP_TASK_STACK_MAIN         512u

#define APP_PERIOD_IO_MS            10u
#define APP_PERIOD_MOTION_MS        10u
#define APP_PERIOD_SENSORS_MS       50u
#define APP_PERIOD_POWER_MS         200u
#define APP_PERIOD_MAIN_MS          50u

static volatile app_state_t current_state = APP_STATE_INIT;

static void app_scan_start_turn(void)
{
    app_motion_drive(-APP_SCAN_TURN_SPEED, APP_SCAN_TURN_SPEED);
}

static void app_scan_stop_turn(void)
{
    app_motion_stop(true);
}

static void app_update_led_for_state(app_state_t state)
{
    switch (state) {
        case APP_STATE_INIT:
            app_io_set_led_mode(APP_IO_LED_MODE_OFF);
            break;

        case APP_STATE_IDLE:
            app_io_set_led_color(0u, 0u, 255u);
            app_io_set_led_period(1000u);
            app_io_set_led_mode(APP_IO_LED_MODE_BLINK);
            break;

        case APP_STATE_ACTIVE:
            app_io_set_led_mode(APP_IO_LED_MODE_RAINBOW);
            break;

        case APP_STATE_LOW_BATTERY:
            app_io_set_led_color(255u, 128u, 0u);
            app_io_set_led_period(500u);
            app_io_set_led_mode(APP_IO_LED_MODE_BLINK);
            break;

        case APP_STATE_ERROR:
            app_io_set_led_color(255u, 0u, 0u);
            app_io_set_led_period(250u);
            app_io_set_led_mode(APP_IO_LED_MODE_BLINK);
            break;

        default:
            app_io_set_led_mode(APP_IO_LED_MODE_OFF);
            break;
    }
}

static void app_io_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        bsp_io_process();
        app_io_process();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_IO_MS));
    }
}

static void app_motion_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        bsp_motion_process();
        app_motion_process();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_MOTION_MS));
    }
}

static void app_sensors_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        bsp_sensors_process();
        app_sensors_process();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_SENSORS_MS));
    }
}

static void app_power_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        bsp_power_process();
        app_power_process();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_POWER_MS));
    }
}

static void app_main_task(void *argument)
{
    (void)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        app_state_t st = app_get_state();
        if (st != APP_STATE_ERROR) {
            if (app_power_is_usb_connected()) {
                if (st == APP_STATE_LOW_BATTERY) {
                    app_set_state(APP_STATE_IDLE);
                }
            } else if (app_power_is_low_battery()) {
                app_set_state(APP_STATE_LOW_BATTERY);
            }
        }

        app_test_process();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_MAIN_MS));
    }
}

void app_init(void)
{
    bool bsp_ok = bsp_init();

    app_io_init();
    app_motion_init();
    app_sensors_init();
    app_power_init();
    app_test_init();

    const app_scan_hooks_t scan_hooks = {
        .start_turn  = app_scan_start_turn,
        .stop_turn   = app_scan_stop_turn,
        .heading_deg = app_motion_get_heading_deg
    };
    app_sensors_set_scan_hooks(&scan_hooks);

    if (!bsp_ok) {
        app_set_state(APP_STATE_ERROR);
    } else {
        app_set_state(APP_STATE_IDLE);
        app_test_start();
    }

    configASSERT(xTaskCreate(app_io_task,      "IO",      APP_TASK_STACK_IO,      NULL, APP_TASK_PRIO_IO,      NULL) == pdPASS);
    configASSERT(xTaskCreate(app_motion_task,  "Motion",  APP_TASK_STACK_MOTION,  NULL, APP_TASK_PRIO_MOTION,  NULL) == pdPASS);
    configASSERT(xTaskCreate(app_sensors_task, "Sensors", APP_TASK_STACK_SENSORS, NULL, APP_TASK_PRIO_SENSORS, NULL) == pdPASS);
    configASSERT(xTaskCreate(app_power_task,   "Power",   APP_TASK_STACK_POWER,   NULL, APP_TASK_PRIO_POWER,   NULL) == pdPASS);
    configASSERT(xTaskCreate(app_main_task,    "Main",    APP_TASK_STACK_MAIN,    NULL, APP_TASK_PRIO_MAIN,    NULL) == pdPASS);
}

void app_start(void)
{
    vTaskStartScheduler();
}

void app_set_state(app_state_t state)
{
    bool changed = false;

    taskENTER_CRITICAL();
    if (current_state != state) {
        current_state = state;
        changed = true;
    }
    taskEXIT_CRITICAL();

    if (changed) {
        app_update_led_for_state(state);
    }
}

app_state_t app_get_state(void)
{
    taskENTER_CRITICAL();
    app_state_t st = current_state;
    taskEXIT_CRITICAL();
    return st;
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}
