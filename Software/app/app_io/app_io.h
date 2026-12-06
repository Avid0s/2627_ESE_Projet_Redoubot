#ifndef APP_IO_H
#define APP_IO_H

#include <stdint.h>

typedef enum {
    APP_IO_LED_MODE_OFF = 0,
    APP_IO_LED_MODE_SOLID,
    APP_IO_LED_MODE_BLINK,
    APP_IO_LED_MODE_RAINBOW
} app_io_led_mode_t;

void app_io_init(void);
void app_io_process(void);

void app_io_set_led_mode(app_io_led_mode_t mode);
void app_io_set_led_color(uint8_t r, uint8_t g, uint8_t b);
void app_io_set_led_period(uint32_t period_ms);
void app_io_wheel(uint16_t pos, uint8_t brightness, uint8_t *r, uint8_t *g, uint8_t *b);

#endif /* APP_IO_H */
