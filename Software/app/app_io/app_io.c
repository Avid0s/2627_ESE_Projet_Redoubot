#include "app_io.h"
#include "bsp.h"
#include "bsp_io.h"
#include <stdbool.h>

#define APP_IO_DEFAULT_PERIOD_MS    1000u
#define APP_IO_RAINBOW_STEP_MS      20u
#define APP_IO_RAINBOW_BRIGHTNESS   64u

static app_io_led_mode_t current_mode   = APP_IO_LED_MODE_OFF;
static uint8_t           color_r        = 0u;
static uint8_t           color_g        = 0u;
static uint8_t           color_b        = 255u;
static uint32_t          blink_period   = APP_IO_DEFAULT_PERIOD_MS;
static uint32_t          last_tick_ms   = 0u;
static bool              blink_on       = false;
static uint16_t          rainbow_pos    = 0u;
static bool              needs_refresh  = true;

void app_io_init(void)
{
    current_mode  = APP_IO_LED_MODE_OFF;
    last_tick_ms  = bsp_get_tick();
    blink_on      = false;
    rainbow_pos   = 0u;
    needs_refresh = true;
}

void app_io_set_led_mode(app_io_led_mode_t mode)
{
    if (current_mode != mode) {
        current_mode  = mode;
        last_tick_ms  = bsp_get_tick();
        blink_on      = true;
        needs_refresh = true;
    }
}

void app_io_set_led_color(uint8_t r, uint8_t g, uint8_t b)
{
    color_r       = r;
    color_g       = g;
    color_b       = b;
    needs_refresh = true;
}

void app_io_set_led_period(uint32_t period_ms)
{
    if (period_ms > 0u) {
        blink_period = period_ms;
    }
}

void app_io_process(void)
{
    if (bsp_io_neo_is_busy()) {
        return;
    }

    uint32_t now = bsp_get_tick();

    switch (current_mode) {
        case APP_IO_LED_MODE_OFF:
            if (needs_refresh) {
                bsp_io_neo_set_all(0u, 0u, 0u);
                bsp_io_neo_show();
                needs_refresh = false;
            }
            break;

        case APP_IO_LED_MODE_SOLID:
            if (needs_refresh) {
                bsp_io_neo_set_all(color_r, color_g, color_b);
                bsp_io_neo_show();
                needs_refresh = false;
            }
            break;

        case APP_IO_LED_MODE_BLINK:
            if (needs_refresh || (now - last_tick_ms) >= blink_period) {
                last_tick_ms = now;
                if (!needs_refresh) {
                    blink_on = !blink_on;
                }
                needs_refresh = false;
                if (blink_on) {
                    bsp_io_neo_set_all(color_r, color_g, color_b);
                } else {
                    bsp_io_neo_set_all(0u, 0u, 0u);
                }
                bsp_io_neo_show();
            }
            break;

        case APP_IO_LED_MODE_RAINBOW:
            if (needs_refresh || (now - last_tick_ms) >= APP_IO_RAINBOW_STEP_MS) {
                last_tick_ms  = now;
                needs_refresh = false;
                for (uint16_t i = 0u; i < BSP_NEO_NUM_LEDS; i++) {
                    uint8_t r, g, b;
                    uint16_t led_pos = (uint16_t)(rainbow_pos + (i * (768u / BSP_NEO_NUM_LEDS)));
                    app_io_wheel(led_pos, APP_IO_RAINBOW_BRIGHTNESS, &r, &g, &b);
                    bsp_io_neo_set_pixel(i, r, g, b);
                }
                rainbow_pos = (uint16_t)((rainbow_pos + 4u) % 768u);
                bsp_io_neo_show();
            }
            break;

        default:
            break;
    }
}

/* pos 0..767 -> smooth RGB colour wheel, scaled by brightness (0..255) */
void app_io_wheel(uint16_t pos, uint8_t brightness, uint8_t *r, uint8_t *g, uint8_t *b)
{
    pos %= 768u;
    uint8_t seg = (uint8_t)(pos >> 8);
    uint8_t x   = (uint8_t)(pos & 0xFFu);
    uint8_t rr, gg, bb;

    switch (seg) {
        case 0:  rr = 255u - x; gg = x;        bb = 0u;       break;
        case 1:  rr = 0u;       gg = 255u - x; bb = x;        break;
        default: rr = x;        gg = 0u;       bb = 255u - x; break;
    }
    *r = (uint8_t)((rr * brightness) >> 8);
    *g = (uint8_t)((gg * brightness) >> 8);
    *b = (uint8_t)((bb * brightness) >> 8);
}
