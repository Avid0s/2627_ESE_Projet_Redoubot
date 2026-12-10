#include "bsp_sensors.h"
#include "APDS9960.h"
#include "bsp.h"
#include "tof.h"
#include "tof_scan.h"
#include <stddef.h>

extern I2C_HandleTypeDef hi2c3; /* Shared I2C3 bus (PC8 / PC9) */

bool tof_bus_lock(void)        { return bsp_i2c3_lock(50u); }
void tof_bus_unlock(void)      { bsp_i2c3_unlock(); }
void tof_delay_ms(uint32_t ms) { bsp_delay_ms(ms); }

#define BSP_TOF_LONG_RANGE   0
#define BSP_TOF_BUDGET_US    20000u
#define BSP_SCAN_MAX_PTS     200

static bool      apds_ready = false;
static bool      tof_ready  = false;
static ScanPoint scan_buf[BSP_SCAN_MAX_PTS];

bool bsp_sensors_init(void)
{
    if (bsp_i2c3_lock(100u)) {
        apds_ready = APDS9960_Init(&hi2c3);
        bsp_i2c3_unlock();
    } else {
        apds_ready = false;
    }

    tof_ready = (tofInit(&hi2c3, BSP_TOF_LONG_RANGE) != 0);
    if (tof_ready) {
        tofSetTimingBudget(BSP_TOF_BUDGET_US);
    }

    return apds_ready && tof_ready;
}

void bsp_sensors_process(void)
{
    /* Polling cadence is controlled by app_sensors */
}

bool bsp_sensors_apds_is_ready(void)
{
    return apds_ready;
}

bool bsp_sensors_apds_read(bsp_apds_data_t *out)
{
    if (out == NULL) {
        return false;
    }
    out->valid = false;

    if (!apds_ready) {
        return false;
    }

    uint8_t  prox = 0u;
    uint16_t clear = 0u, r = 0u, g = 0u, b = 0u;

    if (!bsp_i2c3_lock(20u)) {
        return false;
    }

    bool ok = APDS9960_ReadProximity(&prox)
           && APDS9960_ReadAmbientLight(&clear)
           && APDS9960_ReadRedLight(&r)
           && APDS9960_ReadGreenLight(&g)
           && APDS9960_ReadBlueLight(&b);

    bsp_i2c3_unlock();

    if (!ok) {
        return false;
    }

    out->proximity = prox;
    out->clear     = clear;
    out->red       = r;
    out->green     = g;
    out->blue      = b;
    out->valid     = true;
    return true;
}

bool bsp_sensors_tof_is_ready(void)
{
    return tof_ready;
}

int bsp_sensors_tof_read_mm(void)
{
    if (!tof_ready) {
        return -1;
    }
    return tofReadDistance();
}

int bsp_sensors_tof_scan(const bsp_scan_hooks_t *hooks,
                         bsp_scan_object_t *objs,
                         int max_obj,
                         float sweep_deg,
                         int max_range_mm,
                         int jump_mm,
                         int min_pts,
                         uint32_t timeout_ms)
{
    if (!tof_ready || hooks == NULL || objs == NULL || max_obj <= 0) {
        return -1;
    }
    if (!hooks->start_turn || !hooks->stop_turn || !hooks->heading_deg) {
        return -1;
    }

    hooks->start_turn();
    int n = scanRun(scan_buf, BSP_SCAN_MAX_PTS, sweep_deg, hooks->heading_deg, timeout_ms);
    hooks->stop_turn();

    ScanObject raw_objs[16];
    int cap = (max_obj > 16) ? 16 : max_obj;
    int k = scanFindObjects(scan_buf, n, raw_objs, cap, max_range_mm, jump_mm, min_pts);

    for (int i = 0; i < k; i++) {
        objs[i].angle_deg = raw_objs[i].angle_deg;
        objs[i].dist_mm   = raw_objs[i].dist_mm;
        objs[i].width_mm  = raw_objs[i].width_mm;
        objs[i].x_mm      = raw_objs[i].x_mm;
        objs[i].y_mm      = raw_objs[i].y_mm;
        objs[i].n_points  = raw_objs[i].n_points;
    }
    return k;
}
