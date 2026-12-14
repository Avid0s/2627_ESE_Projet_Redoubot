#ifndef MAPPING_H
#define MAPPING_H

#include <stdbool.h>
#include <stdint.h>

#define MAP_WIDTH_CM 200
#define MAP_LENGTH_CM 300
#define MAP_ORIGIN_X_CM 100
#define MAP_ORIGIN_Y_CM 150

void mapping_init(void);
void clear_map(void);
void generate_map(uint16_t tof_distance_mm, float tof_angle_rad);
bool mapping_is_point_set(int x_cm, int y_cm);
uint32_t mapping_get_point_count(void);
void print_map(void);
void update_map(uint16_t tof_distance_mm, float tof_angle_rad);

#endif