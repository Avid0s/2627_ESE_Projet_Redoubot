#ifndef BSP_SIM_H
#define BSP_SIM_H

#include "bsp.h"
#include "bsp_io.h"
#include "bsp_motion.h"
#include "bsp_power.h"
#include "bsp_sensors.h"

#include <stdbool.h>
#include <stdint.h>

#define SIM_MAX_OBSTACLES 16

typedef struct {
    float x_mm;
    float y_mm;
    float radius_mm;
} sim_obstacle_t;

typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} sim_rgb_t;

typedef struct {
    /* Pose & kinematics */
    float   x_mm;
    float   y_mm;
    float   heading_deg;
    float   omega_deg_s;
    int16_t motor_cmd[2];
    bool    motor_brake[2];
    bool    motor_sleep;
    float   enc_accum[2];
    int32_t enc_total[2];
    int32_t enc_delta[2];
    int16_t servo_angle;

    /* Sensors */
    bool           imu_ready;
    bool           apds_ready;
    bool           tof_ready;
    bsp_apds_data_t apds;
    sim_obstacle_t obstacles[SIM_MAX_OBSTACLES];
    int            num_obstacles;

    /* Power */
    bsp_charger_status_t charger;
    bsp_battery_data_t   battery;
    float                soc_float;
    bool                 charge_enabled;

    /* IO */
    sim_rgb_t neo_pixels[BSP_NEO_NUM_LEDS];
    uint32_t  neo_show_count;
    bool      neo_busy;
    uint8_t   audio_volume;
    bool      audio_playing;
    uint16_t  audio_last_track;
    uint8_t   audio_last_folder;
    uint32_t  audio_reset_count;
    uint32_t  audio_play_count;
} sim_robot_state_t;

void sim_bsp_reset(void);
void sim_bsp_set_verbose(bool verbose);
void sim_bsp_set_init_ok(bool ok);
void sim_bsp_step_physics(uint32_t now_ms, uint32_t dt_ms);

/* Direct inspection & fault/environment injection */
const sim_robot_state_t *sim_bsp_get_state(void);
void sim_bsp_clear_obstacles(void);
bool sim_bsp_add_obstacle(float x_mm, float y_mm, float radius_mm);
void sim_bsp_set_apds(const bsp_apds_data_t *data);
void sim_bsp_set_usb(bool connected);
void sim_bsp_set_soc(uint16_t soc_pct);
void sim_bsp_set_voltage_mv(uint16_t mv);
void sim_bsp_set_charger_fault(uint8_t fault_reg);
void sim_bsp_print_leds(void);
void sim_bsp_print_status(void);

#endif /* BSP_SIM_H */
