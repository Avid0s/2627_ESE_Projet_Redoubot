#include "bsp_sim.h"
#include "task.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SIM_MAX_WHEEL_MM_S   400.0f
#define SIM_WHEELBASE_MM     120.0f
#define SIM_TICKS_PER_MM     10.0f
#define SIM_TOF_MAX_RANGE_MM 2000.0f
#define SIM_DEG_TO_RAD       ((float)(M_PI / 180.0))
#define SIM_RAD_TO_DEG       ((float)(180.0 / M_PI))

static sim_robot_state_t sim_state;
static bool sim_verbose = true;
static bool sim_init_ok = true;
static uint32_t sim_last_phys_ms = 0u;

static float wrap_deg_360(float deg)
{
    while (deg >= 360.0f) {
        deg -= 360.0f;
    }
    while (deg < 0.0f) {
        deg += 360.0f;
    }
    return deg;
}

static float angle_diff_deg(float a, float b)
{
    float d = a - b;
    while (d > 180.0f) {
        d -= 360.0f;
    }
    while (d < -180.0f) {
        d += 360.0f;
    }
    return d;
}

static int16_t clamp_speed(int16_t s)
{
    if (s > BSP_MOTOR_SPEED_MAX) {
        return BSP_MOTOR_SPEED_MAX;
    }
    if (s < -BSP_MOTOR_SPEED_MAX) {
        return -BSP_MOTOR_SPEED_MAX;
    }
    return s;
}

static void sim_update_battery_voltage(void)
{
    uint16_t mv = (uint16_t)(3200.0f + (sim_state.soc_float * 10.0f));
    sim_state.battery.soc_percent       = (uint16_t)(sim_state.soc_float + 0.5f);
    sim_state.battery.voltage_mv        = mv;
    sim_state.battery.remaining_cap_mah = (uint16_t)((sim_state.battery.full_charge_cap_mah * sim_state.soc_float) / 100.0f);
    sim_state.charger.vbat_mv           = mv;
}

void sim_bsp_reset(void)
{
    memset(&sim_state, 0, sizeof(sim_state));
    sim_last_phys_ms = 0u;

    sim_state.imu_ready  = true;
    sim_state.apds_ready = true;
    sim_state.tof_ready  = true;

    sim_state.apds.valid     = true;
    sim_state.apds.proximity = 12u;
    sim_state.apds.clear     = 1200u;
    sim_state.apds.red       = 420u;
    sim_state.apds.green     = 390u;
    sim_state.apds.blue      = 350u;

    /* Default obstacle arena */
    sim_state.num_obstacles = 2;
    sim_state.obstacles[0] = (sim_obstacle_t){ .x_mm = 350.0f, .y_mm = 0.0f,   .radius_mm = 40.0f };
    sim_state.obstacles[1] = (sim_obstacle_t){ .x_mm = 0.0f,   .y_mm = 420.0f, .radius_mm = 50.0f };

    sim_state.charger.is_present     = true;
    sim_state.charger.vbus_connected = false;
    sim_state.charger.otg_active     = false;
    sim_state.charger.charge_state   = BSP_CHRG_NOT_CHARGING;
    sim_state.charger.fault_reg      = 0u;
    sim_state.charger.vbus_mv        = 0u;

    sim_state.battery.is_present          = true;
    sim_state.battery.full_charge_cap_mah = 2000u;
    sim_state.battery.design_cap_mah      = 2000u;
    sim_state.battery.temp_celsius        = 27.5f;
    sim_state.soc_float                   = 85.0f;
    sim_state.charge_enabled              = true;
    sim_update_battery_voltage();

    sim_state.audio_volume = 20u;
}

void sim_bsp_set_verbose(bool verbose)
{
    sim_verbose = verbose;
}

void sim_bsp_set_init_ok(bool ok)
{
    sim_init_ok = ok;
}

const sim_robot_state_t *sim_bsp_get_state(void)
{
    return &sim_state;
}

void sim_bsp_clear_obstacles(void)
{
    sim_state.num_obstacles = 0;
}

bool sim_bsp_add_obstacle(float x_mm, float y_mm, float radius_mm)
{
    if (sim_state.num_obstacles >= SIM_MAX_OBSTACLES) {
        return false;
    }
    sim_state.obstacles[sim_state.num_obstacles++] = (sim_obstacle_t){
        .x_mm = x_mm,
        .y_mm = y_mm,
        .radius_mm = radius_mm
    };
    return true;
}

void sim_bsp_set_apds(const bsp_apds_data_t *data)
{
    if (data != NULL) {
        sim_state.apds = *data;
    }
}

void sim_bsp_set_usb(bool connected)
{
    sim_state.charger.vbus_connected = connected;
    sim_state.charger.vbus_mv        = connected ? 5050u : 0u;
    if (connected && sim_state.charge_enabled && sim_state.soc_float < 99.5f) {
        sim_state.charger.charge_state = (sim_state.soc_float < 10.0f) ? BSP_CHRG_PRE_CHARGE : BSP_CHRG_FAST_CHARGE;
    } else if (connected && sim_state.soc_float >= 99.5f) {
        sim_state.charger.charge_state = BSP_CHRG_DONE;
    } else {
        sim_state.charger.charge_state = BSP_CHRG_NOT_CHARGING;
    }
}

void sim_bsp_set_soc(uint16_t soc_pct)
{
    if (soc_pct > 100u) {
        soc_pct = 100u;
    }
    sim_state.soc_float = (float)soc_pct;
    sim_update_battery_voltage();
}

void sim_bsp_set_voltage_mv(uint16_t mv)
{
    sim_state.battery.voltage_mv = mv;
    sim_state.charger.vbat_mv    = mv;
}

void sim_bsp_set_charger_fault(uint8_t fault_reg)
{
    sim_state.charger.fault_reg = fault_reg;
}

void sim_bsp_step_physics(uint32_t now_ms, uint32_t dt_ms)
{
    if (dt_ms == 0u) {
        return;
    }
    sim_last_phys_ms = now_ms;
    float dt_s = (float)dt_ms / 1000.0f;

    float v_left = 0.0f;
    float v_right = 0.0f;
    if (!sim_state.motor_sleep) {
        if (!sim_state.motor_brake[BSP_MOTOR_LEFT]) {
            v_left = ((float)sim_state.motor_cmd[BSP_MOTOR_LEFT] / (float)BSP_MOTOR_SPEED_MAX) * SIM_MAX_WHEEL_MM_S;
        }
        if (!sim_state.motor_brake[BSP_MOTOR_RIGHT]) {
            v_right = ((float)sim_state.motor_cmd[BSP_MOTOR_RIGHT] / (float)BSP_MOTOR_SPEED_MAX) * SIM_MAX_WHEEL_MM_S;
        }
    }

    float d_left  = v_left * dt_s;
    float d_right = v_right * dt_s;

    sim_state.enc_accum[BSP_MOTOR_LEFT]  += d_left * SIM_TICKS_PER_MM;
    sim_state.enc_accum[BSP_MOTOR_RIGHT] += d_right * SIM_TICKS_PER_MM;

    for (int i = 0; i < 2; i++) {
        int32_t ticks = (int32_t)sim_state.enc_accum[i];
        sim_state.enc_accum[i] -= (float)ticks;
        sim_state.enc_total[i] += ticks;
        sim_state.enc_delta[i] += ticks;
    }

    float v_lin = 0.5f * (v_left + v_right);
    float omega_rad_s = (v_right - v_left) / SIM_WHEELBASE_MM;
    float d_theta_rad = omega_rad_s * dt_s;
    float mid_rad     = (sim_state.heading_deg * SIM_DEG_TO_RAD) + (0.5f * d_theta_rad);

    sim_state.x_mm        += v_lin * dt_s * cosf(mid_rad);
    sim_state.y_mm        += v_lin * dt_s * sinf(mid_rad);
    sim_state.omega_deg_s  = omega_rad_s * SIM_RAD_TO_DEG;
    sim_state.heading_deg  = wrap_deg_360(sim_state.heading_deg + (d_theta_rad * SIM_RAD_TO_DEG));

    /* Power model: ~120 mA idle + up to ~600 mA per motor */
    float load_ma = 120.0f
                  + (0.6f * fabsf((float)sim_state.motor_cmd[BSP_MOTOR_LEFT]))
                  + (0.6f * fabsf((float)sim_state.motor_cmd[BSP_MOTOR_RIGHT]));

    if (sim_state.charger.vbus_connected && !sim_state.charger.otg_active && sim_state.charge_enabled) {
        if (sim_state.soc_float < 99.5f) {
            float chg_ma = 1000.0f - load_ma;
            if (chg_ma < 100.0f) {
                chg_ma = 100.0f;
            }
            sim_state.battery.current_ma = (int16_t)chg_ma;
            sim_state.soc_float += (chg_ma * (dt_s / 3600.0f) / (float)sim_state.battery.full_charge_cap_mah) * 100.0f;
            if (sim_state.soc_float >= 100.0f) {
                sim_state.soc_float = 100.0f;
                sim_state.charger.charge_state = BSP_CHRG_DONE;
            } else {
                sim_state.charger.charge_state = (sim_state.soc_float < 10.0f) ? BSP_CHRG_PRE_CHARGE : BSP_CHRG_FAST_CHARGE;
            }
        } else {
            sim_state.battery.current_ma   = 0;
            sim_state.charger.charge_state = BSP_CHRG_DONE;
        }
    } else {
        sim_state.battery.current_ma   = (int16_t)(-load_ma);
        sim_state.charger.charge_state = BSP_CHRG_NOT_CHARGING;
        sim_state.soc_float -= (load_ma * (dt_s / 3600.0f) / (float)sim_state.battery.full_charge_cap_mah) * 100.0f;
        if (sim_state.soc_float < 0.0f) {
            sim_state.soc_float = 0.0f;
        }
    }

    sim_state.battery.soc_percent       = (uint16_t)(sim_state.soc_float + 0.5f);
    sim_state.battery.remaining_cap_mah = (uint16_t)((sim_state.battery.full_charge_cap_mah * sim_state.soc_float) / 100.0f);
    if (sim_state.battery.voltage_mv == 0u || (sim_last_phys_ms % 200u) == 0u) {
        uint16_t mv = (uint16_t)(3200.0f + (sim_state.soc_float * 10.0f));
        sim_state.battery.voltage_mv = mv;
        sim_state.charger.vbat_mv    = mv;
    }
}

/* ---- bsp.h ---- */

bool bsp_init(void)
{
    sim_rtos_set_tick_hook(sim_bsp_step_physics);
    if (sim_verbose) {
        printf("[SIM t=%6ums] bsp_init() -> %s\n", bsp_get_tick(), sim_init_ok ? "OK" : "ERROR");
    }
    return sim_init_ok;
}

void bsp_process(void)
{
}

uint32_t bsp_get_tick(void)
{
    return sim_rtos_get_tick_ms();
}

void bsp_delay_ms(uint32_t ms)
{
    sim_rtos_advance_ms(ms);
}

bool bsp_i2c3_lock(uint32_t timeout_ms)
{
    (void)timeout_ms;
    return true;
}

void bsp_i2c3_unlock(void)
{
}

bool bsp_log_lock(uint32_t timeout_ms)
{
    (void)timeout_ms;
    return true;
}

void bsp_log_unlock(void)
{
}

/* ---- bsp_io.h ---- */

bool bsp_io_init(void)
{
    return true;
}

void bsp_io_process(void)
{
}

void bsp_io_neo_set_pixel(uint16_t idx, uint8_t r, uint8_t g, uint8_t b)
{
    if (idx < BSP_NEO_NUM_LEDS) {
        sim_state.neo_pixels[idx].r = r;
        sim_state.neo_pixels[idx].g = g;
        sim_state.neo_pixels[idx].b = b;
    }
}

void bsp_io_neo_set_all(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint16_t i = 0u; i < BSP_NEO_NUM_LEDS; i++) {
        sim_state.neo_pixels[i].r = r;
        sim_state.neo_pixels[i].g = g;
        sim_state.neo_pixels[i].b = b;
    }
}

void bsp_io_neo_clear(void)
{
    bsp_io_neo_set_all(0u, 0u, 0u);
}

bool bsp_io_neo_show(void)
{
    sim_state.neo_show_count++;
    return true;
}

bool bsp_io_neo_is_busy(void)
{
    return sim_state.neo_busy;
}

void bsp_io_audio_reset(void)
{
    sim_state.audio_reset_count++;
    sim_state.audio_playing = false;
    if (sim_verbose) {
        printf("[SIM t=%6ums] DFPlayer reset\n", bsp_get_tick());
    }
}

void bsp_io_audio_set_volume(uint8_t volume)
{
    sim_state.audio_volume = (volume > 30u) ? 30u : volume;
    if (sim_verbose) {
        printf("[SIM t=%6ums] DFPlayer volume=%u\n", bsp_get_tick(), sim_state.audio_volume);
    }
}

void bsp_io_audio_play_track(uint16_t track)
{
    sim_state.audio_last_track = track;
    sim_state.audio_playing    = true;
    sim_state.audio_play_count++;
    if (sim_verbose) {
        printf("[SIM t=%6ums] DFPlayer play track %u\n", bsp_get_tick(), track);
    }
}

void bsp_io_audio_play_folder(uint8_t folder, uint8_t track)
{
    sim_state.audio_last_folder = folder;
    sim_state.audio_last_track  = track;
    sim_state.audio_playing     = true;
    sim_state.audio_play_count++;
    if (sim_verbose) {
        printf("[SIM t=%6ums] DFPlayer play folder %u track %u\n", bsp_get_tick(), folder, track);
    }
}

void bsp_io_audio_stop(void)
{
    sim_state.audio_playing = false;
    if (sim_verbose) {
        printf("[SIM t=%6ums] DFPlayer stop\n", bsp_get_tick());
    }
}

bool bsp_io_audio_is_playing(void)
{
    return sim_state.audio_playing;
}

/* ---- bsp_motion.h ---- */

bool bsp_motion_init(void)
{
    return true;
}

void bsp_motion_process(void)
{
}

void bsp_motion_motor_set_speed(bsp_motor_id_t motor, int16_t speed)
{
    if (motor != BSP_MOTOR_LEFT && motor != BSP_MOTOR_RIGHT) {
        return;
    }
    int16_t clamped = clamp_speed(speed);
    bool changed = (sim_state.motor_cmd[motor] != clamped) || sim_state.motor_brake[motor];
    sim_state.motor_cmd[motor]   = clamped;
    sim_state.motor_brake[motor] = false;
    if (sim_verbose && changed) {
        printf("[SIM t=%6ums] Motor %s speed=%d\n",
               bsp_get_tick(), (motor == BSP_MOTOR_LEFT) ? "LEFT" : "RIGHT", clamped);
    }
}

void bsp_motion_motor_coast(bsp_motor_id_t motor)
{
    if (motor != BSP_MOTOR_LEFT && motor != BSP_MOTOR_RIGHT) {
        return;
    }
    sim_state.motor_cmd[motor]   = 0;
    sim_state.motor_brake[motor] = false;
    if (sim_verbose) {
        printf("[SIM t=%6ums] Motor %s COAST\n",
               bsp_get_tick(), (motor == BSP_MOTOR_LEFT) ? "LEFT" : "RIGHT");
    }
}

void bsp_motion_motor_brake(bsp_motor_id_t motor)
{
    if (motor != BSP_MOTOR_LEFT && motor != BSP_MOTOR_RIGHT) {
        return;
    }
    sim_state.motor_cmd[motor]   = 0;
    sim_state.motor_brake[motor] = true;
    if (sim_verbose) {
        printf("[SIM t=%6ums] Motor %s BRAKE\n",
               bsp_get_tick(), (motor == BSP_MOTOR_LEFT) ? "LEFT" : "RIGHT");
    }
}

void bsp_motion_motor_sleep(bool sleep)
{
    sim_state.motor_sleep = sleep;
}

int32_t bsp_motion_encoder_get_total(bsp_motor_id_t motor)
{
    if (motor != BSP_MOTOR_LEFT && motor != BSP_MOTOR_RIGHT) {
        return 0;
    }
    return sim_state.enc_total[motor];
}

int32_t bsp_motion_encoder_get_delta(bsp_motor_id_t motor)
{
    if (motor != BSP_MOTOR_LEFT && motor != BSP_MOTOR_RIGHT) {
        return 0;
    }
    int32_t d = sim_state.enc_delta[motor];
    sim_state.enc_delta[motor] = 0;
    return d;
}

void bsp_motion_encoder_reset(bsp_motor_id_t motor)
{
    if (motor != BSP_MOTOR_LEFT && motor != BSP_MOTOR_RIGHT) {
        return;
    }
    sim_state.enc_total[motor] = 0;
    sim_state.enc_delta[motor] = 0;
    sim_state.enc_accum[motor] = 0.0f;
}

void bsp_motion_servo_set_angle(int16_t angle)
{
    if (angle < 0) {
        angle = 0;
    }
    if (angle > 180) {
        angle = 180;
    }
    if (sim_verbose && sim_state.servo_angle != angle) {
        printf("[SIM t=%6ums] Servo angle=%d deg\n", bsp_get_tick(), angle);
    }
    sim_state.servo_angle = angle;
}

int16_t bsp_motion_servo_get_angle(void)
{
    return sim_state.servo_angle;
}

bool bsp_motion_imu_is_ready(void)
{
    return sim_state.imu_ready;
}

void bsp_motion_imu_calibrate(void)
{
    sim_state.imu_ready = true;
}

void bsp_motion_imu_get_angles_deg(float *roll, float *pitch, float *yaw)
{
    if (roll != NULL) {
        *roll = 0.0f;
    }
    if (pitch != NULL) {
        *pitch = 0.0f;
    }
    if (yaw != NULL) {
        *yaw = sim_state.heading_deg;
    }
}

void bsp_motion_imu_get_raw(int16_t accel[3], int16_t gyro[3])
{
    if (accel != NULL) {
        accel[0] = 0;
        accel[1] = 0;
        accel[2] = 16384; /* 1g on Z axis */
    }
    if (gyro != NULL) {
        gyro[0] = 0;
        gyro[1] = 0;
        gyro[2] = (int16_t)(sim_state.omega_deg_s * 131.0f);
    }
}

/* ---- bsp_power.h ---- */

bool bsp_power_init(void)
{
    return true;
}

void bsp_power_process(void)
{
}

bool bsp_power_set_otg(bool enable)
{
    sim_state.charger.otg_active = enable;
    if (enable) {
        sim_state.charger.charge_state = BSP_CHRG_NOT_CHARGING;
    }
    return true;
}

bool bsp_power_set_charge(bool enable)
{
    sim_state.charge_enabled = enable;
    sim_bsp_set_usb(sim_state.charger.vbus_connected);
    return true;
}

void bsp_power_get_charger(bsp_charger_status_t *out)
{
    if (out != NULL) {
        *out = sim_state.charger;
    }
}

void bsp_power_get_battery(bsp_battery_data_t *out)
{
    if (out != NULL) {
        *out = sim_state.battery;
    }
}

/* ---- bsp_sensors.h ---- */

bool bsp_sensors_init(void)
{
    return true;
}

void bsp_sensors_process(void)
{
}

bool bsp_sensors_apds_is_ready(void)
{
    return sim_state.apds_ready;
}

bool bsp_sensors_apds_read(bsp_apds_data_t *out)
{
    if (out == NULL || !sim_state.apds_ready) {
        return false;
    }
    *out = sim_state.apds;
    return true;
}

bool bsp_sensors_tof_is_ready(void)
{
    return sim_state.tof_ready;
}

int bsp_sensors_tof_read_mm(void)
{
    if (!sim_state.tof_ready) {
        return -1;
    }

    float rad = sim_state.heading_deg * SIM_DEG_TO_RAD;
    float dx  = cosf(rad);
    float dy  = sinf(rad);

    float best_t = SIM_TOF_MAX_RANGE_MM + 1.0f;
    for (int i = 0; i < sim_state.num_obstacles; i++) {
        float oc_x = sim_state.x_mm - sim_state.obstacles[i].x_mm;
        float oc_y = sim_state.y_mm - sim_state.obstacles[i].y_mm;
        float b = oc_x * dx + oc_y * dy;
        float c = (oc_x * oc_x + oc_y * oc_y) - (sim_state.obstacles[i].radius_mm * sim_state.obstacles[i].radius_mm);
        float disc = b * b - c;
        if (disc < 0.0f) {
            continue;
        }
        float t = -b - sqrtf(disc);
        if (t >= 0.0f && t < best_t) {
            best_t = t;
        }
    }

    if (best_t <= SIM_TOF_MAX_RANGE_MM) {
        return (int)(best_t + 0.5f);
    }
    return BSP_TOF_NO_TARGET_MM;
}

int bsp_sensors_tof_scan(const bsp_scan_hooks_t *hooks,
                         bsp_scan_object_t *objs,
                         int max_obj,
                         float sweep_deg,
                         int max_range_mm,
                         int jump_mm,
                         int min_pts,
                         uint32_t timeout_ms)
{
    if (hooks == NULL || objs == NULL || max_obj <= 0 ||
        hooks->start_turn == NULL || hooks->stop_turn == NULL || hooks->heading_deg == NULL) {
        return 0;
    }

    uint32_t t0 = bsp_get_tick();
    float prev_h = hooks->heading_deg();
    float swept = 0.0f;

    bool in_obj = false;
    int  count  = 0;
    int  pts    = 0;
    float sum_a = 0.0f, sum_d = 0.0f;
    float min_a = 0.0f, max_a = 0.0f;
    int   last_d = 0;

    hooks->start_turn();

    while (swept < sweep_deg && (bsp_get_tick() - t0) < timeout_ms) {
        sim_rtos_advance_ms(20u);
        float cur_h = hooks->heading_deg();
        float dh = fabsf(angle_diff_deg(cur_h, prev_h));
        prev_h = cur_h;
        swept += dh;

        int d = bsp_sensors_tof_read_mm();
        bool valid = (d >= 0 && d <= max_range_mm);

        if (valid) {
            if (!in_obj) {
                in_obj = true;
                pts = 1;
                sum_a = cur_h;
                sum_d = (float)d;
                min_a = cur_h;
                max_a = cur_h;
                last_d = d;
            } else if (abs(d - last_d) <= jump_mm) {
                pts++;
                sum_a += cur_h;
                sum_d += (float)d;
                max_a = cur_h;
                last_d = d;
            } else {
                if (pts >= min_pts && count < max_obj) {
                    float a = sum_a / (float)pts;
                    float dist = sum_d / (float)pts;
                    float rad = a * SIM_DEG_TO_RAD;
                    objs[count++] = (bsp_scan_object_t){
                        .angle_deg = wrap_deg_360(a),
                        .dist_mm   = dist,
                        .width_mm  = dist * fabsf(angle_diff_deg(max_a, min_a)) * SIM_DEG_TO_RAD,
                        .x_mm      = sim_state.x_mm + dist * cosf(rad),
                        .y_mm      = sim_state.y_mm + dist * sinf(rad),
                        .n_points  = pts
                    };
                }
                pts = 1;
                sum_a = cur_h;
                sum_d = (float)d;
                min_a = cur_h;
                max_a = cur_h;
                last_d = d;
            }
        } else if (in_obj) {
            if (pts >= min_pts && count < max_obj) {
                float a = sum_a / (float)pts;
                float dist = sum_d / (float)pts;
                float rad = a * SIM_DEG_TO_RAD;
                objs[count++] = (bsp_scan_object_t){
                    .angle_deg = wrap_deg_360(a),
                    .dist_mm   = dist,
                    .width_mm  = dist * fabsf(angle_diff_deg(max_a, min_a)) * SIM_DEG_TO_RAD,
                    .x_mm      = sim_state.x_mm + dist * cosf(rad),
                    .y_mm      = sim_state.y_mm + dist * sinf(rad),
                    .n_points  = pts
                };
            }
            in_obj = false;
        }
    }

    if (in_obj && pts >= min_pts && count < max_obj) {
        float a = sum_a / (float)pts;
        float dist = sum_d / (float)pts;
        float rad = a * SIM_DEG_TO_RAD;
        objs[count++] = (bsp_scan_object_t){
            .angle_deg = wrap_deg_360(a),
            .dist_mm   = dist,
            .width_mm  = dist * fabsf(angle_diff_deg(max_a, min_a)) * SIM_DEG_TO_RAD,
            .x_mm      = sim_state.x_mm + dist * cosf(rad),
            .y_mm      = sim_state.y_mm + dist * sinf(rad),
            .n_points  = pts
        };
    }

    hooks->stop_turn();
    return count;
}

void sim_bsp_print_leds(void)
{
    printf("LEDs[12]: ");
    for (int i = 0; i < BSP_NEO_NUM_LEDS; i++) {
        sim_rgb_t c = sim_state.neo_pixels[i];
        printf("\x1b[48;2;%u;%u;%um  \x1b[0m", c.r, c.g, c.b);
    }
    printf(" (shows=%u)\n", sim_state.neo_show_count);
}

void sim_bsp_print_status(void)
{
    printf("t=%ums | pose=(%.1f, %.1f) mm, heading=%.1f deg | "
           "motors=[%d,%d] | enc=[%d,%d] | servo=%d deg | "
           "tof=%d mm | bat=%u%% (%umV, %dmA, usb=%d)\n",
           bsp_get_tick(),
           sim_state.x_mm, sim_state.y_mm, sim_state.heading_deg,
           sim_state.motor_cmd[BSP_MOTOR_LEFT], sim_state.motor_cmd[BSP_MOTOR_RIGHT],
           sim_state.enc_total[BSP_MOTOR_LEFT], sim_state.enc_total[BSP_MOTOR_RIGHT],
           sim_state.servo_angle,
           bsp_sensors_tof_read_mm(),
           sim_state.battery.soc_percent, sim_state.battery.voltage_mv,
           sim_state.battery.current_ma, sim_state.charger.vbus_connected);
    sim_bsp_print_leds();
}
