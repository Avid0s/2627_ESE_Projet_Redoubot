#ifndef APP_SENSORS_H
#define APP_SENSORS_H

#include "bsp_sensors.h"
#include <stdbool.h>
#include <stdint.h>

typedef bsp_apds_data_t   app_apds_data_t;
typedef bsp_scan_object_t app_scan_object_t;
typedef bsp_scan_hooks_t  app_scan_hooks_t;
typedef bsp_scan_state_t  app_scan_state_t;

void app_sensors_init(void);
void app_sensors_process(void);

/* APDS9960 */
void            app_sensors_get_apds(app_apds_data_t *out);
bool            app_sensors_is_object_close(uint8_t proximity_threshold);

/* ToF */
bool            app_sensors_is_tof_ready(void);
int             app_sensors_get_distance_mm(void);
int             app_sensors_read_distance_now_mm(void);
void            app_sensors_set_scan_hooks(const app_scan_hooks_t *hooks);
int             app_sensors_scan(app_scan_object_t *objs, int max_obj);
bool            app_sensors_find_nearest(app_scan_object_t *obj);

/* Default chord-width bounds (mm) to distinguish a soda can from walls/noise */
#define APP_CAN_MIN_WIDTH_MM 20.0f
#define APP_CAN_MAX_WIDTH_MM 160.0f

/* Non-blocking ToF scan (stepped automatically by app_sensors_process() using scan_hooks.heading_deg) */
bool             app_sensors_scan_start(float initial_heading_deg);
void             app_sensors_scan_abort(void);
bool             app_sensors_scan_is_active(void);
app_scan_state_t app_sensors_scan_get_state(void);
int              app_sensors_scan_get_objects(app_scan_object_t *objs, int max_obj);
bool             app_sensors_scan_find_target(float min_width_mm,
                                              float max_width_mm,
                                              app_scan_object_t *out);
bool             app_sensors_scan_find_open_angle(int clear_dist_mm,
                                                  float *out_angle_deg,
                                                  int *out_dist_mm);
float            app_sensors_scan_get_start_heading_deg(void);
float            app_sensors_scan_get_progress_deg(void);
int              app_sensors_scan_get_sample_count(void);

#endif /* APP_SENSORS_H */
