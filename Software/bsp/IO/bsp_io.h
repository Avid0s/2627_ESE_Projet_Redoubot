#ifndef BSP_IO_H
#define BSP_IO_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_NEO_NUM_LEDS  12

bool bsp_io_init(void);
void bsp_io_process(void);

void bsp_io_neo_set_pixel(uint16_t idx, uint8_t r, uint8_t g, uint8_t b);
void bsp_io_neo_set_all(uint8_t r, uint8_t g, uint8_t b);
void bsp_io_neo_clear(void);
bool bsp_io_neo_show(void);
bool bsp_io_neo_is_busy(void);

void bsp_io_audio_reset(void);
void bsp_io_audio_set_volume(uint8_t volume);
void bsp_io_audio_play_track(uint16_t track);
void bsp_io_audio_play_folder(uint8_t folder, uint8_t track);
void bsp_io_audio_stop(void);
bool bsp_io_audio_is_playing(void);

#endif /* BSP_IO_H */
