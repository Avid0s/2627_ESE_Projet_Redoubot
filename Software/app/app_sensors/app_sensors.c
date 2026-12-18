#include "app_sensors.h"
#include "bsp.h"
#include "FreeRTOS.h"
#include "task.h"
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
    /* Step any active non-blocking ToF scan at the full Sensors task rate */
    if (bsp_sensors_tof_scan_is_active()) {
        taskENTER_CRITICAL();
        float (*heading_fn)(void) = scan_hooks.heading_deg;
        taskEXIT_CRITICAL();

        if (heading_fn != NULL) {
            bsp_sensors_tof_scan_step(heading_fn());
            int last_mm = bsp_sensors_tof_scan_get_last_dist_mm();
            if (last_mm > 0) {
                taskENTER_CRITICAL();
                cached_tof_mm = last_mm;
                taskEXIT_CRITICAL();
            }
        }
    }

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
    if (bsp_sensors_tof_is_ready() && !bsp_sensors_tof_scan_is_active()) {
        int dist = bsp_sensors_tof_read_mm();
        if (!bsp_sensors_tof_scan_is_active()) {
            taskENTER_CRITICAL();
            cached_tof_mm = dist;
            taskEXIT_CRITICAL();
        }
    }
}

bool app_sensors_is_tof_ready(void)
{
    return bsp_sensors_tof_is_ready();
}

void app_sensors_get_apds(app_apds_data_t *out)
{
    if (out != NULL) {
        taskENTER_CRITICAL();
        *out = cached_apds;
        taskEXIT_CRITICAL();
    }
}

bool app_sensors_is_object_close(uint8_t proximity_threshold)
{
    taskENTER_CRITICAL();
    bool close = cached_apds.valid && (cached_apds.proximity >= proximity_threshold);
    taskEXIT_CRITICAL();
    return close;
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
    if (!bsp_sensors_tof_scan_is_active()) {
        taskENTER_CRITICAL();
        cached_tof_mm = dist;
        taskEXIT_CRITICAL();
    }
    return dist;
}

void app_sensors_set_scan_hooks(const app_scan_hooks_t *hooks)
{
    if (hooks != NULL) {
        taskENTER_CRITICAL();
        scan_hooks = *hooks;
        taskEXIT_CRITICAL();
    }
}

static void app_sensors_sort_objects(app_scan_object_t *objs, int k)
{
    for (int i = 1; i < k; i++) {
        app_scan_object_t t = objs[i];
        int j = i - 1;
        while (j >= 0 && objs[j].dist_mm > t.dist_mm) {
            objs[j + 1] = objs[j];
            j--;
        }
        objs[j + 1] = t;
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

    app_sensors_sort_objects(objs, k);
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

bool app_sensors_scan_start(float initial_heading_deg)
{
    taskENTER_CRITICAL();
    float (*heading_fn)(void) = scan_hooks.heading_deg;
    taskEXIT_CRITICAL();

    if (heading_fn == NULL) {
        return false;
    }

    return bsp_sensors_tof_scan_start(initial_heading_deg,
                                      APP_SCAN_SWEEP_DEG,
                                      APP_SCAN_TIMEOUT_MS);
}

void app_sensors_scan_abort(void)
{
    bsp_sensors_tof_scan_abort();
}

bool app_sensors_scan_is_active(void)
{
    return bsp_sensors_tof_scan_is_active();
}

app_scan_state_t app_sensors_scan_get_state(void)
{
    return bsp_sensors_tof_scan_get_state();
}

int app_sensors_scan_get_objects(app_scan_object_t *objs, int max_obj)
{
    int k = bsp_sensors_tof_scan_extract(objs,
                                         max_obj,
                                         APP_OBJ_MAX_RANGE_MM,
                                         APP_OBJ_JUMP_MM,
                                         APP_OBJ_MIN_PTS);
    if (k > 1) {
        app_sensors_sort_objects(objs, k);
    }
    return k;
}

bool app_sensors_scan_find_target(float min_width_mm,
                                  float max_width_mm,
                                  app_scan_object_t *out)
{
    if (out == NULL || min_width_mm > max_width_mm) {
        return false;
    }

    app_scan_object_t list[16];
    int k = app_sensors_scan_get_objects(list, 16);
    for (int i = 0; i < k; i++) {
        if (list[i].width_mm >= min_width_mm && list[i].width_mm <= max_width_mm) {
            *out = list[i];
            return true;
        }
    }
    return false;
}

bool app_sensors_scan_find_open_angle(int clear_dist_mm,
                                      float *out_angle_deg,
                                      int *out_dist_mm)
{
    return bsp_sensors_tof_scan_find_open_angle(clear_dist_mm, out_angle_deg, out_dist_mm);
}

float app_sensors_scan_get_start_heading_deg(void)
{
    return bsp_sensors_tof_scan_get_start_heading_deg();
}

float app_sensors_scan_get_progress_deg(void)
{
    return bsp_sensors_tof_scan_get_progress_deg();
}

int app_sensors_scan_get_sample_count(void)
{
    return bsp_sensors_tof_scan_get_sample_count();
}
