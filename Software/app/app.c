#include "app.h"
#include "app_io.h"
#include "app_motion.h"
#include "app_power.h"
#include "app_sensors.h"
#include "app_test.h"
#include "bsp.h"

#define APP_SCAN_TURN_SPEED 300

static app_state_t current_state = APP_STATE_INIT;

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
        return;
    }

    app_set_state(APP_STATE_IDLE);
    app_test_start();
}

void app_process(void)
{
    bsp_process();
    app_io_process();
    app_motion_process();
    app_sensors_process();
    app_power_process();
    app_test_process();

    if (current_state != APP_STATE_ERROR) {
        if (app_power_is_usb_connected()) {
            if (current_state == APP_STATE_LOW_BATTERY) {
                app_set_state(APP_STATE_IDLE);
            }
        } else if (app_power_is_low_battery()) {
            app_set_state(APP_STATE_LOW_BATTERY);
        }
    }
}

void app_set_state(app_state_t state)
{
    if (current_state != state) {
        current_state = state;
        app_update_led_for_state(current_state);
    }
}

app_state_t app_get_state(void)
{
    return current_state;
}
