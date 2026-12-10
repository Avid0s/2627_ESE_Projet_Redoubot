#ifndef BSP_H
#define BSP_H

#include <stdbool.h>
#include <stdint.h>

bool     bsp_init(void);
void     bsp_process(void);
uint32_t bsp_get_tick(void);
void     bsp_delay_ms(uint32_t ms);

bool     bsp_i2c3_lock(uint32_t timeout_ms);
void     bsp_i2c3_unlock(void);
bool     bsp_log_lock(uint32_t timeout_ms);
void     bsp_log_unlock(void);

#endif /* BSP_H */
