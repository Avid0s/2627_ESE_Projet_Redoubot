#include "app_sensors.h"
#include "bsp.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>

#define APP_SENSORS_POLL_PERIOD_MS  20u
#define APP_SCAN_SWEEP_DEG          360.0f
#define APP_SCAN_TIMEOUT_MS         10000u
#define APP_OBJ_MAX_RANGE_MM        600
#define APP_OBJ_JUMP_MM             80
#define APP_OBJ_MIN_PTS             2
#define APP_COLOR_MIN_CLEAR         30u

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
        app_apds_data_t tmp_apds;
        if (bsp_sensors_apds_read(&tmp_apds)) {
            taskENTER_CRITICAL();
            cached_apds = tmp_apds;
            taskEXIT_CRITICAL();
        }
    }
    if (bsp_sensors_tof_is_ready()) {
        int dist = bsp_sensors_tof_read_mm();
        taskENTER_CRITICAL();
        cached_tof_mm = dist;
        taskEXIT_CRITICAL();
    }
}

void app_sensors_get_apds(app_apds_data_t *out)
{
    if (out != NULL) {
        taskENTER_CRITICAL();
        *out = cached_apds;
        taskEXIT_CRITICAL();
    }
}

bool app_sensors_read_apds_now(app_apds_data_t *out)
{
    if (!bsp_sensors_apds_is_ready()) {
        return false;
    }
    app_apds_data_t tmp;
    bool ok = bsp_sensors_apds_read(&tmp);
    if (ok) {
        taskENTER_CRITICAL();
        cached_apds = tmp;
        taskEXIT_CRITICAL();
    }
    if (out != NULL) {
        *out = tmp;
    }
    return ok;
}

bool app_sensors_is_object_close(uint8_t proximity_threshold)
{
    taskENTER_CRITICAL();
    bool close = cached_apds.valid && (cached_apds.proximity >= proximity_threshold);
    taskEXIT_CRITICAL();
    return close;
}

app_color_t app_sensors_classify_color(const app_apds_data_t *data)
{
    if (data == NULL || !data->valid || data->clear < APP_COLOR_MIN_CLEAR) {
        return APP_COLOR_UNKNOWN;
    }

    uint16_t r = data->red;
    uint16_t g = data->green;
    uint16_t b = data->blue;

    /* Yellow has high red and green relative to blue */
    if (((uint32_t)r > (uint32_t)b * 2u) && ((uint32_t)g > (uint32_t)b * 2u) &&
        ((r > g) ? (r - g) : (g - r)) < (uint16_t)(((uint32_t)r + (uint32_t)g) / 3u)) {
        return APP_COLOR_YELLOW;
    }

    if ((r > g) && (r > b) && ((uint32_t)r * 10u >= (uint32_t)g * 13u) && ((uint32_t)r * 10u >= (uint32_t)b * 13u)) {
        return APP_COLOR_RED;
    }
    if ((g > r) && (g > b) && ((uint32_t)g * 10u >= (uint32_t)r * 12u) && ((uint32_t)g * 10u >= (uint32_t)b * 12u)) {
        return APP_COLOR_GREEN;
    }
    if ((b > r) && (b > g) && ((uint32_t)b * 10u >= (uint32_t)r * 12u) && ((uint32_t)b * 10u >= (uint32_t)g * 12u)) {
        return APP_COLOR_BLUE;
    }

    return APP_COLOR_UNKNOWN;
}

bool app_sensors_are_ready(void)
{
    return bsp_sensors_apds_is_ready() && bsp_sensors_tof_is_ready();
}

int app_sensors_get_distance_mm(void)
{
    taskENTER_CRITICAL();
    int dist = cached_tof_mm;
    taskEXIT_CRITICAL();
    return dist;
}

int app_sensors_read_distance_now_mm(void)
{
    int dist = bsp_sensors_tof_read_mm();
    taskENTER_CRITICAL();
    cached_tof_mm = dist;
    taskEXIT_CRITICAL();
    return dist;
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
