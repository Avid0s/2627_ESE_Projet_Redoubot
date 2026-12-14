
#include "mapping.h"

#include "../Middleware/Odometry/odom.h"

#include <math.h>
#include <stdio.h>

static bool point_map[MAP_WIDTH_CM][MAP_LENGTH_CM];

void mapping_init(void)
{
    // La table represente 2 metres par 3 metres.
    // Chaque pixel represente environ un carre de 1 cm.
    clear_map();
}

void clear_map(void)
{
    for (int x = 0; x < MAP_WIDTH_CM; ++x) {
        for (int y = 0; y < MAP_LENGTH_CM; ++y) {
            point_map[x][y] = false;
        }
    }
}

void generate_map(uint16_t tof_distance_mm, float tof_angle_rad)
{
    // Recuperer les coordonnees du robot depuis l'odometrie.
    OdomPose robot = odom_get_pose();

    // Commande pour faire tourner le robot.
    // Recuperer la valeur du ToF et de l'accelerometre toutes les 5 ms.
    float distance_m = tof_distance_mm * 0.001f;
    float detection_angle = robot.theta + tof_angle_rad;

    // Calculer les coordonnees absolues de la detection.
    float x_m = robot.x + distance_m * cosf(detection_angle);
    float y_m = robot.y + distance_m * sinf(detection_angle);

    // Calculer les coordonnees du point detecte a partir du ToF.
    // Le robot fournit un angle, le ToF fournit une distance hypoteneuse.
    int x_cm = (int)lroundf(x_m * 100.0f);
    int y_cm = (int)lroundf(y_m * 100.0f);

    if (x_cm >= 0 && x_cm < MAP_WIDTH_CM &&
        y_cm >= 0 && y_cm < MAP_LENGTH_CM) {
        point_map[x_cm][y_cm] = true;
        // Filtrer les murs :
        // verifier si une detection a des voisins ayant eux-memes des voisins.
        // Si c'est le cas, elle fait partie d'un mur.
    }
}

void print_map(void)
{
    for (int x = 0; x < MAP_WIDTH_CM; ++x) {
        for (int y = 0; y < MAP_LENGTH_CM; ++y) {
            printf("%c", point_map[x][y] ? '1' : '0');
        }
        printf("\n");
    }
}

void update_map(uint16_t tof_distance_mm, float tof_angle_rad)
{
    // Meme fonctionnement que generate_map, sans effacer la carte.
    // Les anciennes detections doivent etre retirees si elles ne sont plus presentes.
    generate_map(tof_distance_mm, tof_angle_rad);
}