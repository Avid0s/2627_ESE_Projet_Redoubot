#include "bsp_sensors.h"
#include "APDS9960.h"
#include "bsp.h"
#include "tof.h"
#include "tof_scan.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <math.h>
#include <stddef.h>

extern I2C_HandleTypeDef hi2c3; /* Shared I2C3 bus (PC8 / PC9) */

bool tof_bus_lock(void)        { return bsp_i2c3_lock(50u); }
void tof_bus_unlock(void)      { bsp_i2c3_unlock(); }
void tof_delay_ms(uint32_t ms) { bsp_delay_ms(ms); }

#define BSP_TOF_LONG_RANGE   0
#define BSP_TOF_BUDGET_US    20000u
#define BSP_SCAN_MAX_PTS     280

static bool                      apds_ready = false;
static bool                      tof_ready  = false;
static ScanPoint                 scan_buf[BSP_SCAN_MAX_PTS];
static ScanContext               scan_ctx   = {0};
static volatile bsp_scan_state_t scan_state = BSP_SCAN_IDLE;
static SemaphoreHandle_t         tof_mutex  = NULL;

static bool bsp_tof_lock(uint32_t timeout_ms)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING || tof_mutex == NULL) {
        return true;
    }
    return (xSemaphoreTake(tof_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE);
}

static void bsp_tof_unlock(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && tof_mutex != NULL) {
        xSemaphoreGive(tof_mutex);
    }
}

bool bsp_sensors_init(void)
{
    if (tof_mutex == NULL) {
        tof_mutex = xSemaphoreCreateMutex();
    }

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
    if (!bsp_tof_lock(50u)) {
        return -1;
    }
    if (scan_state == BSP_SCAN_RUNNING) {
        bsp_tof_unlock();
        return -1;
    }
    int dist = tofReadDistance();
    bsp_tof_unlock();
    return dist;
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
    if (!bsp_tof_lock(100u)) {
        return -1;
    }

    scan_state = BSP_SCAN_RUNNING;
    hooks->start_turn();
    int n = scanRun(scan_buf, BSP_SCAN_MAX_PTS, sweep_deg, hooks->heading_deg, timeout_ms);
    hooks->stop_turn();
    scan_state = BSP_SCAN_DONE;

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
    bsp_tof_unlock();
    return k;
}

bool bsp_sensors_tof_scan_start(float initial_heading_deg,
                                float sweep_deg,
                                uint32_t timeout_ms)
{
    if (!tof_ready || sweep_deg <= 0.0f || timeout_ms == 0u) {
        scan_state = BSP_SCAN_ERROR;
        return false;
    }
    if (!bsp_tof_lock(50u)) {
        return false;
    }

    scanStart(&scan_ctx,
              scan_buf,
              BSP_SCAN_MAX_PTS,
              sweep_deg,
              initial_heading_deg,
              timeout_ms,
              bsp_get_tick());
    scan_state = BSP_SCAN_RUNNING;
    bsp_tof_unlock();
    return true;
}

bsp_scan_state_t bsp_sensors_tof_scan_step(float current_heading_deg)
{
    if (!bsp_tof_lock(20u)) {
        return scan_state;
    }

    if (scan_state != BSP_SCAN_RUNNING) {
        bsp_scan_state_t cur = scan_state;
        bsp_tof_unlock();
        return cur;
    }

    ScanStepStatus st = scanStep(&scan_ctx, current_heading_deg, bsp_get_tick());
    switch (st) {
        case SCAN_STEP_RUNNING:
            scan_state = BSP_SCAN_RUNNING;
            break;
        case SCAN_STEP_DONE:
            scan_state = BSP_SCAN_DONE;
            break;
        case SCAN_STEP_TIMEOUT:
            scan_state = BSP_SCAN_TIMEOUT;
            break;
        case SCAN_STEP_ERROR:
        default:
            scan_state = BSP_SCAN_ERROR;
            break;
    }
    bsp_scan_state_t out = scan_state;
    bsp_tof_unlock();
    return out;
}

void bsp_sensors_tof_scan_abort(void)
{
    if (!bsp_tof_lock(50u)) {
        scan_state = BSP_SCAN_IDLE;
        return;
    }
    scan_ctx.active    = 0u;
    scan_ctx.measuring = 0u;
    scan_state         = BSP_SCAN_IDLE;
    bsp_tof_unlock();
}

bool bsp_sensors_tof_scan_is_active(void)
{
    return (scan_state == BSP_SCAN_RUNNING);
}

bsp_scan_state_t bsp_sensors_tof_scan_get_state(void)
{
    return scan_state;
}

int bsp_sensors_tof_scan_extract(bsp_scan_object_t *objs,
                                 int max_obj,
                                 int max_range_mm,
                                 int jump_mm,
                                 int min_pts)
{
    if (objs == NULL || max_obj <= 0) {
        return 0;
    }
    if (!bsp_tof_lock(50u)) {
        return 0;
    }
    if (scan_ctx.n <= 0) {
        bsp_tof_unlock();
        return 0;
    }

    ScanObject raw_objs[16];
    int cap = (max_obj > 16) ? 16 : max_obj;
    int k   = scanFindObjects(scan_buf, scan_ctx.n, raw_objs, cap, max_range_mm, jump_mm, min_pts);

    for (int i = 0; i < k; i++) {
        objs[i].angle_deg = raw_objs[i].angle_deg;
        objs[i].dist_mm   = raw_objs[i].dist_mm;
        objs[i].width_mm  = raw_objs[i].width_mm;
        objs[i].x_mm      = raw_objs[i].x_mm;
        objs[i].y_mm      = raw_objs[i].y_mm;
        objs[i].n_points  = raw_objs[i].n_points;
    }
    bsp_tof_unlock();
    return k;
}

bool bsp_sensors_tof_scan_find_open_angle(int clear_dist_mm,
                                          float *out_angle_deg,
                                          int *out_dist_mm)
{
    if (out_angle_deg == NULL) {
        return false;
    }
    if (!bsp_tof_lock(50u)) {
        return false;
    }
    bool ok = (scan_ctx.n > 0)
           && (scanFindOpenAngle(scan_buf, scan_ctx.n, clear_dist_mm, out_angle_deg, out_dist_mm) != 0);
    bsp_tof_unlock();
    return ok;
}

float bsp_sensors_tof_scan_get_start_heading_deg(void)
{
    if (!bsp_tof_lock(20u)) {
        return 0.0f;
    }
    float h = scan_ctx.start_heading_deg;
    bsp_tof_unlock();
    return h;
}

float bsp_sensors_tof_scan_get_progress_deg(void)
{
    if (!bsp_tof_lock(20u)) {
        return 0.0f;
    }
    float p = fabsf(scan_ctx.rel_angle_deg);
    bsp_tof_unlock();
    return p;
}

int bsp_sensors_tof_scan_get_sample_count(void)
{
    if (!bsp_tof_lock(20u)) {
        return 0;
    }
    int n = scan_ctx.n;
    bsp_tof_unlock();
    return n;
}

int bsp_sensors_tof_scan_get_last_dist_mm(void)
{
    if (!bsp_tof_lock(20u)) {
        return -1;
    }
    int dist = (scan_ctx.n > 0) ? (int)scan_buf[scan_ctx.n - 1].dist_mm : -1;
    bsp_tof_unlock();
    return dist;
}
