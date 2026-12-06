#ifndef BSP_H
#define BSP_H

#include <stdbool.h>
#include <stdint.h>

bool     bsp_init(void);
void     bsp_process(void);
uint32_t bsp_get_tick(void);

#endif /* BSP_H */
