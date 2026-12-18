#ifndef BSP_SENSORS_H
#define BSP_SENSORS_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_TOF_NO_TARGET_MM 8000

typedef struct {
    uint8_t  proximity;
    uint16_t clear;
    uint16_t red;
    uint16_t green;
    uint16_t blue;
    bool     valid;
} bsp_apds_data_t;

typedef struct {
    float angle_deg;
    float dist_mm;
    float width_mm;
    float x_mm;
    float y_mm;
    int   n_points;
} bsp_scan_object_t;

typedef struct {
    void  (*start_turn)(void);
    void  (*stop_turn)(void);
    float (*heading_deg)(void);
} bsp_scan_hooks_t;

typedef enum {
    BSP_SCAN_IDLE = 0,
    BSP_SCAN_RUNNING,
    BSP_SCAN_DONE,
    BSP_SCAN_TIMEOUT,
    BSP_SCAN_ERROR
} bsp_scan_state_t;

bool bsp_sensors_init(void);
void bsp_sensors_process(void);

/* APDS9960 */
bool bsp_sensors_apds_is_ready(void);
bool bsp_sensors_apds_read(bsp_apds_data_t *out);

/* VL53L0X ToF */
bool bsp_sensors_tof_is_ready(void);
int  bsp_sensors_tof_read_mm(void);
int  bsp_sensors_tof_scan(const bsp_scan_hooks_t *hooks,
                          bsp_scan_object_t *objs,
                          int max_obj,
                          float sweep_deg,
                          int max_range_mm,
                          int jump_mm,
                          int min_pts,
                          uint32_t timeout_ms);

/* Non-blocking VL53L0X scan API */
bool             bsp_sensors_tof_scan_start(float initial_heading_deg,
                                            float sweep_deg,
                                            uint32_t timeout_ms);
bsp_scan_state_t bsp_sensors_tof_scan_step(float current_heading_deg);
void             bsp_sensors_tof_scan_abort(void);
bool             bsp_sensors_tof_scan_is_active(void);
bsp_scan_state_t bsp_sensors_tof_scan_get_state(void);
int              bsp_sensors_tof_scan_extract(bsp_scan_object_t *objs,
                                              int max_obj,
                                              int max_range_mm,
                                              int jump_mm,
                                              int min_pts);
bool             bsp_sensors_tof_scan_find_open_angle(int clear_dist_mm,
                                                      float *out_angle_deg,
                                                      int *out_dist_mm);
float            bsp_sensors_tof_scan_get_start_heading_deg(void);
float            bsp_sensors_tof_scan_get_progress_deg(void);
int              bsp_sensors_tof_scan_get_sample_count(void);
int              bsp_sensors_tof_scan_get_last_dist_mm(void);

#endif /* BSP_SENSORS_H */
