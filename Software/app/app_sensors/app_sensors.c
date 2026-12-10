#include "app_sensors.h"
#include "bsp.h"
#include <stddef.h>

#define APP_SENSORS_POLL_PERIOD_MS  150u
#define APP_SCAN_SWEEP_DEG          360.0f
#define APP_SCAN_TIMEOUT_MS         10000u
#define APP_OBJ_MAX_RANGE_MM        600
#define APP_OBJ_JUMP_MM             80
#define APP_OBJ_MIN_PTS             2

static uint32_t         last_poll_ms  = 0u;
static app_apds_data_t  cached_apds   = {0};
static int              cached_tof_mm = -1;
static app_scan_hooks_t scan_hooks    = {0};

void app_sensors_init(void)
{
    last_poll_ms  = bsp_get_tick();
    cached_apds   = (app_apds_data_t){0};
    cached_tof_mm = -1;
}

void app_sensors_process(void)
{
    uint32_t now = bsp_get_tick();
    if ((now - last_poll_ms) < APP_SENSORS_POLL_PERIOD_MS) {
        return;
    }
    last_poll_ms = now;

    if (bsp_sensors_apds_is_ready()) {
        bsp_sensors_apds_read(&cached_apds);
    }
    if (bsp_sensors_tof_is_ready()) {
        cached_tof_mm = bsp_sensors_tof_read_mm();
    }
}

void app_sensors_get_apds(app_apds_data_t *out)
{
    if (out != NULL) {
        *out = cached_apds;
    }
}

bool app_sensors_is_object_close(uint8_t proximity_threshold)
{
    return cached_apds.valid && (cached_apds.proximity >= proximity_threshold);
}

int app_sensors_get_distance_mm(void)
{
    return cached_tof_mm;
}

int app_sensors_read_distance_now_mm(void)
{
    cached_tof_mm = bsp_sensors_tof_read_mm();
    return cached_tof_mm;
}

void app_sensors_set_scan_hooks(const app_scan_hooks_t *hooks)
{
    if (hooks != NULL) {
        scan_hooks = *hooks;
    }
}

int app_sensors_scan(app_scan_object_t *objs, int max_obj)
{
    int k = bsp_sensors_tof_scan(&scan_hooks,
                                 objs,
                                 max_obj,
                                 APP_SCAN_SWEEP_DEG,
                                 APP_OBJ_MAX_RANGE_MM,
                                 APP_OBJ_JUMP_MM,
                                 APP_OBJ_MIN_PTS,
                                 APP_SCAN_TIMEOUT_MS);
    if (k <= 1) {
        return k;
    }

    /* Sort nearest first */
    for (int i = 1; i < k; i++) {
        app_scan_object_t t = objs[i];
        int j = i - 1;
        while (j >= 0 && objs[j].dist_mm > t.dist_mm) {
            objs[j + 1] = objs[j];
            j--;
        }
        objs[j + 1] = t;
    }
    return k;
}

bool app_sensors_find_nearest(app_scan_object_t *obj)
{
    if (obj == NULL) {
        return false;
    }
    app_scan_object_t list[8];
    int k = app_sensors_scan(list, 8);
    if (k <= 0) {
        return false;
    }
    *obj = list[0];
    return true;
}
