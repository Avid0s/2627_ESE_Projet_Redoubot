#ifndef APP_SENSORS_H
#define APP_SENSORS_H

#include "bsp_sensors.h"
#include <stdbool.h>
#include <stdint.h>

typedef bsp_apds_data_t   app_apds_data_t;
typedef bsp_scan_object_t app_scan_object_t;
typedef bsp_scan_hooks_t  app_scan_hooks_t;

typedef enum {
    APP_COLOR_UNKNOWN = 0,
    APP_COLOR_RED,
    APP_COLOR_GREEN,
    APP_COLOR_BLUE,
    APP_COLOR_YELLOW
} app_color_t;

void app_sensors_init(void);
void app_sensors_process(void);

/* APDS9960 */
void            app_sensors_get_apds(app_apds_data_t *out);
bool            app_sensors_read_apds_now(app_apds_data_t *out);
bool            app_sensors_is_object_close(uint8_t proximity_threshold);
app_color_t     app_sensors_classify_color(const app_apds_data_t *data);
bool            app_sensors_are_ready(void);

/* ToF */
int             app_sensors_get_distance_mm(void);
int             app_sensors_read_distance_now_mm(void);
void            app_sensors_set_scan_hooks(const app_scan_hooks_t *hooks);
int             app_sensors_scan(app_scan_object_t *objs, int max_obj);
bool            app_sensors_find_nearest(app_scan_object_t *obj);

#endif /* APP_SENSORS_H */
