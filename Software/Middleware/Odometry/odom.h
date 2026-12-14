#ifndef ODOM_H
#define ODOM_H

#include <stdint.h>

typedef struct {
    float x;       /* metres */
    float y;       /* metres */
    float theta;   /* radians */
} OdomPose;

void odom_init(void);
void odom_update(float delta_left_m, float delta_right_m, float theta_rad);
OdomPose odom_get_pose(void);
float odom_get_x(void);
float odom_get_y(void);
float odom_get_theta(void);

#endif