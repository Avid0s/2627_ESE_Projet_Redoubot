#include "app.h"
#include "app_io.h"
#include "bsp.h"

static app_state_t current_state = APP_STATE_INIT;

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
    if (!bsp_init()) {
        app_io_init();
        app_set_state(APP_STATE_ERROR);
        return;
    }

    app_io_init();
    /* Future subsystems:
     * app_motion_init();
     * app_sensors_init();
     * app_power_init();
     */

    app_set_state(APP_STATE_IDLE);
}

void app_process(void)
{
    bsp_process();
    app_io_process();
    /* Future subsystems:
     * app_motion_process();
     * app_sensors_process();
     * app_power_process();
     */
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
