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

#endif /* BSP_SENSORS_H */
