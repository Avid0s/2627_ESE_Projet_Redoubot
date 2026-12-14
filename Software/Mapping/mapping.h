#ifndef MAPPING_H
#define MAPPING_H

#include <stdbool.h>
#include <stdint.h>

#define MAP_WIDTH_CM 200
#define MAP_LENGTH_CM 300

void mapping_init(void);
void clear_map(void);
void generate_map(uint16_t tof_distance_mm, float tof_angle_rad);
void print_map(void);
void update_map(uint16_t tof_distance_mm, float tof_angle_rad);

#endif