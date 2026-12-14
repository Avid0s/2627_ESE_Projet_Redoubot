////////////////////////////////////////////////////////////////////////////////////////////////////
// Fichier : odom.c
// Auteur : G Vid

// Boucle d'odometrie a 5 ms (osDelayUntil) : calculer le deplacement lineaire d
// via la moyenne des deux roues, et l'angle par integration du gyroscope Z
// (ou filtre complementaire encodeurs/gyro). Mettre a jour X=X+d() et Y=Y+d().

#include "odom.h"

#include <math.h>

static volatile OdomPose odom_pose = {0.0f, 0.0f, 0.0f};

void odom_init(void)
{
    odom_pose.x = 0.0f;
    odom_pose.y = 0.0f;
    odom_pose.theta = 0.0f;
}

void odom_update(float delta_left_m, float delta_right_m, float theta_rad)
{
    float distance_m = (delta_left_m + delta_right_m) * 0.5f;

    odom_pose.x += distance_m * cosf(theta_rad);
    odom_pose.y += distance_m * sinf(theta_rad);
    odom_pose.theta = theta_rad;
}

OdomPose odom_get_pose(void)
{
    return (OdomPose){
        odom_pose.x,
        odom_pose.y,
        odom_pose.theta
    };
}

float odom_get_x(void)
{
    return odom_pose.x;
}

float odom_get_y(void)
{
    return odom_pose.y;
}

float odom_get_theta(void)
{
    return odom_pose.theta;
}