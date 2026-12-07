#include "bsp.h"
#include "bsp_io.h"
#include "main.h"

bool bsp_init(void)
{
    bool ok = true;
    ok &= bsp_io_init();
    /* Future subsystems:
     * ok &= bsp_motion_init();
     * ok &= bsp_power_init();
     * ok &= bsp_sensors_init();
     */
    return ok;
}

void bsp_process(void)
{
    bsp_io_process();
    /* Future subsystems:
     * bsp_motion_process();
     * bsp_power_process();
     * bsp_sensors_process();
     */
}

uint32_t bsp_get_tick(void)
{
    return HAL_GetTick();
}
