
#include "mapping.h"

#include "../Middleware/Odometry/odom.h"

#include <math.h>
#include <stdio.h>

#define MAP_POINT_COUNT (MAP_WIDTH_CM * MAP_LENGTH_CM)
#define MAP_STORAGE_BYTES ((MAP_POINT_COUNT + 7) / 8)

static uint8_t point_map[MAP_STORAGE_BYTES];

static size_t mapping_point_index(int x_cm, int y_cm)
{
    return (size_t)x_cm * MAP_LENGTH_CM + (size_t)y_cm;
}

static bool mapping_point_is_valid(int x_cm, int y_cm)
{
    return x_cm >= 0 && x_cm < MAP_WIDTH_CM &&
           y_cm >= 0 && y_cm < MAP_LENGTH_CM;
}

static void mapping_set_point(int x_cm, int y_cm, bool occupied)
{
    if (!mapping_point_is_valid(x_cm, y_cm)) {
        return;
    }

    size_t index = mapping_point_index(x_cm, y_cm);
    uint8_t *byte = &point_map[index / 8];
    uint8_t mask = (uint8_t)(1u << (index % 8));

    if (occupied) {
        *byte |= mask;
    } else {
        *byte &= (uint8_t)~mask;
    }
}

static bool mapping_get_point(int x_cm, int y_cm)
{
    if (!mapping_point_is_valid(x_cm, y_cm)) {
        return false;
    }

    size_t index = mapping_point_index(x_cm, y_cm);
    return (point_map[index / 8] & (uint8_t)(1u << (index % 8))) != 0u;
}

void mapping_init(void)
{
    // La table represente 2 metres par 3 metres.
    // Chaque pixel represente environ un carre de 1 cm.
    clear_map();
}

void clear_map(void)
{
    for (size_t i = 0; i < MAP_STORAGE_BYTES; ++i) {
        point_map[i] = 0u;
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
    int x_cm = MAP_ORIGIN_X_CM + (int)lroundf(x_m * 100.0f);
    int y_cm = MAP_ORIGIN_Y_CM + (int)lroundf(y_m * 100.0f);

    if (mapping_point_is_valid(x_cm, y_cm)) {
        mapping_set_point(x_cm, y_cm, true);
        // Filtrer les murs :
        // verifier si une detection a des voisins ayant eux-memes des voisins.
        // Si c'est le cas, elle fait partie d'un mur.
    }
}

bool mapping_is_point_set(int x_cm, int y_cm)
{
    return mapping_get_point(x_cm, y_cm);
}

uint32_t mapping_get_point_count(void)
{
    uint32_t count = 0u;
    for (int x = 0; x < MAP_WIDTH_CM; ++x) {
        for (int y = 0; y < MAP_LENGTH_CM; ++y) {
            if (mapping_get_point(x, y)) {
                ++count;
            }
        }
    }
    return count;
}

void print_map(void)
{
    for (int x = 0; x < MAP_WIDTH_CM; ++x) {
        for (int y = 0; y < MAP_LENGTH_CM; ++y) {
            printf("%c", mapping_get_point(x, y) ? '1' : '0');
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