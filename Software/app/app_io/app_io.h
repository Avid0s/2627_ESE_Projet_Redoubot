#ifndef APP_IO_H
#define APP_IO_H

#include <stdbool.h>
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

void app_io_audio_set_volume(uint8_t volume);
void app_io_audio_play_track(uint16_t track);
void app_io_audio_play_folder(uint8_t folder, uint8_t track);
void app_io_audio_stop(void);
bool app_io_audio_is_playing(void);
bool app_io_audio_is_ready(void);

#endif /* APP_IO_H */
