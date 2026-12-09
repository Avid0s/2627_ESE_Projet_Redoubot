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

#endif /* BSP_IO_H */
