#include "app_test.h"
#include "app_io.h"
#include "app_motion.h"
#include "app_power.h"
#include "app_sensors.h"
#include "bsp.h"
#include <stdio.h>

/* 0 = original bringup test
 * 1 = Stage 1: ToF 360-deg scan test (hand-spin, motors OFF)
 * 2 = Stage 2: ToF 360-deg scan test (motor-spin, motors ON) */
#define APP_TEST_SCAN_MODE           1

#if APP_TEST_SCAN_MODE > 0

#define APP_TEST_SCAN_START_DELAY_MS 1500u
#define APP_TEST_SCAN_TURN_SPEED     300
#define APP_TEST_SCAN_CLEAR_DIST_MM  600
#define APP_TEST_SCAN_LOG_PERIOD_MS  500u
#define APP_TEST_SCAN_ABORT_MS       0u /* Set e.g. 1500u to test abort + recovery */

typedef enum {
    SCAN_TEST_WAIT_START = 0,
    SCAN_TEST_RUNNING,
    SCAN_TEST_DONE
} scan_test_phase_t;

static scan_test_phase_t scan_phase    = SCAN_TEST_DONE;
static uint32_t          scan_phase_t0 = 0u;
static uint32_t          scan_last_log = 0u;

static const char *scan_state_name(app_scan_state_t st)
{
    switch (st) {
        case BSP_SCAN_IDLE:    return "IDLE";
        case BSP_SCAN_RUNNING: return "RUNNING";
        case BSP_SCAN_DONE:    return "DONE";
        case BSP_SCAN_TIMEOUT: return "TIMEOUT";
        case BSP_SCAN_ERROR:   return "ERROR";
        default:               return "UNKNOWN";
    }
}

static void scan_test_print_results(app_scan_state_t final_state, uint32_t elapsed_ms)
{
    app_scan_object_t objs[8];
    int n_obj = app_sensors_scan_get_objects(objs, 8);

    app_scan_object_t target = {0};
    bool has_target = app_sensors_scan_find_target(APP_CAN_MIN_WIDTH_MM,
                                                   APP_CAN_MAX_WIDTH_MM,
                                                   &target);

    float open_angle_deg = 0.0f;
    int   open_dist_mm   = 0;
    bool  has_open = app_sensors_scan_find_open_angle(APP_TEST_SCAN_CLEAR_DIST_MM,
                                                      &open_angle_deg,
                                                      &open_dist_mm);

    if (!bsp_log_lock(100u)) {
        return;
    }

    printf("\r\n[SCAN] Finished: state=%s | elapsed=%lu ms | sweep=%d deg | samples=%d | start_yaw=%d deg\r\n",
           scan_state_name(final_state),
           (unsigned long)elapsed_ms,
           (int)app_sensors_scan_get_progress_deg(),
           app_sensors_scan_get_sample_count(),
           (int)app_sensors_scan_get_start_heading_deg());

    printf("[SCAN] Detected objects: %d\r\n", n_obj);
    for (int i = 0; i < n_obj; i++) {
        printf("  #%d: angle=%d deg | dist=%d mm | width=%d mm | xy=(%d,%d) mm | pts=%d\r\n",
               i,
               (int)objs[i].angle_deg,
               (int)objs[i].dist_mm,
               (int)objs[i].width_mm,
               (int)objs[i].x_mm,
               (int)objs[i].y_mm,
               objs[i].n_points);
    }

    if (has_target) {
        printf("[SCAN] Best can target: angle=%d deg | dist=%d mm | width=%d mm | pts=%d\r\n",
               (int)target.angle_deg,
               (int)target.dist_mm,
               (int)target.width_mm,
               target.n_points);
    } else {
        printf("[SCAN] Best can target: none within %d..%d mm width\r\n",
               (int)APP_CAN_MIN_WIDTH_MM,
               (int)APP_CAN_MAX_WIDTH_MM);
    }

    if (has_open) {
        printf("[SCAN] Open angle: %d deg (dist=%d mm)\r\n\r\n",
               (int)open_angle_deg, open_dist_mm);
    } else {
        printf("[SCAN] Open angle: none found\r\n\r\n");
    }

    bsp_log_unlock();
}

void app_test_init(void)
{
    scan_phase    = SCAN_TEST_DONE;
    scan_phase_t0 = bsp_get_tick();
    scan_last_log = scan_phase_t0;
}

void app_test_start(void)
{
    app_motion_stop(false);
    scan_phase    = SCAN_TEST_WAIT_START;
    scan_phase_t0 = bsp_get_tick();
    scan_last_log = scan_phase_t0;

    if (bsp_log_lock(50u)) {
        printf("[SCAN] Starting %s 360-deg test in %u ms (ToF=%d, IMU=%d)...\r\n",
               (APP_TEST_SCAN_MODE == 2) ? "MOTOR-SPIN" : "HAND-SPIN",
               (unsigned)APP_TEST_SCAN_START_DELAY_MS,
               app_sensors_is_tof_ready() ? 1 : 0,
               app_motion_is_imu_ready() ? 1 : 0);
        bsp_log_unlock();
    }
}

void app_test_process(void)
{
    uint32_t now = bsp_get_tick();

    switch (scan_phase) {
        case SCAN_TEST_WAIT_START:
            if ((now - scan_phase_t0) < APP_TEST_SCAN_START_DELAY_MS) {
                return;
            }
            if (!app_sensors_is_tof_ready() || !app_motion_is_imu_ready()) {
                if (bsp_log_lock(50u)) {
                    printf("[SCAN] ABORT: sensor not ready (ToF=%d, IMU=%d)\r\n",
                           app_sensors_is_tof_ready() ? 1 : 0,
                           app_motion_is_imu_ready() ? 1 : 0);
                    bsp_log_unlock();
                }
                scan_phase = SCAN_TEST_DONE;
                return;
            }

            if (!app_sensors_scan_start(app_motion_get_heading_deg())) {
                if (bsp_log_lock(50u)) {
                    printf("[SCAN] app_sensors_scan_start() failed!\r\n");
                    bsp_log_unlock();
                }
                scan_phase = SCAN_TEST_DONE;
                return;
            }

#if APP_TEST_SCAN_MODE == 2
            app_motion_drive(-APP_TEST_SCAN_TURN_SPEED, APP_TEST_SCAN_TURN_SPEED);
#endif
            scan_phase    = SCAN_TEST_RUNNING;
            scan_phase_t0 = now;
            scan_last_log = now;

            if (bsp_log_lock(50u)) {
                printf("[SCAN] Running... %s\r\n",
                       (APP_TEST_SCAN_MODE == 2) ? "(spinning motors)" : "(rotate robot 360 deg by hand)");
                bsp_log_unlock();
            }
            break;

        case SCAN_TEST_RUNNING: {
            uint32_t elapsed = now - scan_phase_t0;

#if APP_TEST_SCAN_ABORT_MS > 0u
            if (elapsed >= APP_TEST_SCAN_ABORT_MS) {
                app_sensors_scan_abort();
                app_motion_stop(true);
                scan_phase    = SCAN_TEST_DONE;
                scan_last_log = now;
                if (bsp_log_lock(50u)) {
                    printf("[SCAN] Forced abort at %lu ms (samples=%d, sweep=%d deg)\r\n",
                           (unsigned long)elapsed,
                           app_sensors_scan_get_sample_count(),
                           (int)app_sensors_scan_get_progress_deg());
                    bsp_log_unlock();
                }
                return;
            }
#endif

            app_scan_state_t st = app_sensors_scan_get_state();
            if (st != BSP_SCAN_RUNNING) {
#if APP_TEST_SCAN_MODE == 2
                app_motion_stop(true);
#endif
                scan_phase    = SCAN_TEST_DONE;
                scan_last_log = now;
                scan_test_print_results(st, elapsed);
                return;
            }

            if ((now - scan_last_log) >= APP_TEST_SCAN_LOG_PERIOD_MS) {
                scan_last_log = now;
                if (bsp_log_lock(20u)) {
                    printf("[SCAN] t=%lu ms | sweep=%d deg | samples=%d | yaw=%d deg | tof=%d mm\r\n",
                           (unsigned long)elapsed,
                           (int)app_sensors_scan_get_progress_deg(),
                           app_sensors_scan_get_sample_count(),
                           (int)app_motion_get_heading_deg(),
                           app_sensors_get_distance_mm());
                    bsp_log_unlock();
                }
            }
            break;
        }

        case SCAN_TEST_DONE:
        default:
            /* Post-scan health check: verify normal ToF / IMU / APDS polling resumed */
            if ((now - scan_last_log) >= 1000u) {
                scan_last_log = now;
                app_apds_data_t apds;
                app_sensors_get_apds(&apds);
                if (bsp_log_lock(20u)) {
                    printf("[POST] ToF=%d mm | Yaw=%d deg | APDS_ok=%d prox=%u\r\n",
                           app_sensors_get_distance_mm(),
                           (int)app_motion_get_heading_deg(),
                           apds.valid ? 1 : 0,
                           (unsigned)apds.proximity);
                    bsp_log_unlock();
                }
            }
            break;
    }
}

bool app_test_is_running(void)
{
    return (scan_phase != SCAN_TEST_DONE);
}

#else

#define APP_TEST_MOTOR_SPEED       500
#define APP_TEST_MOTOR_RUN_MS      1000u
#define APP_TEST_MOTOR_PAUSE_MS    300u
#define APP_TEST_SERVO_STEP_MS     1000u
#define APP_TEST_LOG_PERIOD_MS     1000u
#define APP_TEST_AUDIO_VOLUME      20u

typedef enum {
    STEP_MOTOR_SPEED = 0,
    STEP_MOTOR_BRAKE,
    STEP_MOTOR_COAST,
    STEP_SERVO_ANGLE
} test_step_kind_t;

typedef struct {
    test_step_kind_t kind;
    bool             right;
    int16_t          value;
    uint32_t         duration_ms;
} test_step_t;

static const test_step_t test_steps[] = {
    { STEP_MOTOR_SPEED, false,  APP_TEST_MOTOR_SPEED, APP_TEST_MOTOR_RUN_MS   },
    { STEP_MOTOR_BRAKE, false,  0,                    APP_TEST_MOTOR_PAUSE_MS },
    { STEP_MOTOR_SPEED, false, -APP_TEST_MOTOR_SPEED, APP_TEST_MOTOR_RUN_MS   },
    { STEP_MOTOR_COAST, false,  0,                    APP_TEST_MOTOR_PAUSE_MS },
    { STEP_MOTOR_SPEED, true,   APP_TEST_MOTOR_SPEED, APP_TEST_MOTOR_RUN_MS   },
    { STEP_MOTOR_BRAKE, true,   0,                    APP_TEST_MOTOR_PAUSE_MS },
    { STEP_MOTOR_SPEED, true,  -APP_TEST_MOTOR_SPEED, APP_TEST_MOTOR_RUN_MS   },
    { STEP_MOTOR_COAST, true,   0,                    APP_TEST_MOTOR_PAUSE_MS },
    { STEP_SERVO_ANGLE, false,  0,                    APP_TEST_SERVO_STEP_MS  },
    { STEP_SERVO_ANGLE, false,  180,                  APP_TEST_SERVO_STEP_MS  },
    { STEP_SERVO_ANGLE, false,  0,                    APP_TEST_SERVO_STEP_MS  },
};

#define APP_TEST_NUM_STEPS (sizeof(test_steps) / sizeof(test_steps[0]))

static size_t   step_idx     = APP_TEST_NUM_STEPS;
static uint32_t step_tick_ms = 0u;
static uint32_t log_tick_ms  = 0u;
static bool     telemetry_on = false;

static void app_test_apply_step(const test_step_t *step)
{
    switch (step->kind) {
        case STEP_MOTOR_SPEED:
            app_motion_motor_set(step->right, step->value);
            break;
        case STEP_MOTOR_BRAKE:
            app_motion_motor_brake(step->right);
            break;
        case STEP_MOTOR_COAST:
            app_motion_motor_coast(step->right);
            break;
        case STEP_SERVO_ANGLE:
            app_motion_servo_set_angle(step->value);
            break;
    }
}

static void app_test_print_telemetry(void)
{
    if (!bsp_log_lock(20u)) {
        return;
    }

    app_apds_data_t apds;
    app_sensors_get_apds(&apds);
    if (apds.valid) {
        printf("[APDS] Prox:%3u Clear:%5u R:%5u G:%5u B:%5u\r\n",
               apds.proximity, apds.clear, apds.red, apds.green, apds.blue);
    } else {
        printf("[APDS] not ready\r\n");
    }

    int dist = app_sensors_get_distance_mm();
    if (dist < 0) {
        printf("[ToF] error / not ready\r\n");
    } else if (dist >= BSP_TOF_NO_TARGET_MM) {
        printf("[ToF] no target\r\n");
    } else {
        printf("[ToF] %d mm\r\n", dist);
    }

    if (app_motion_is_imu_ready()) {
        int16_t accel[3], gyro[3];
        float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
        app_motion_get_imu_raw(accel, gyro);
        app_motion_get_imu_angles_deg(&roll, &pitch, &yaw);
        printf("[IMU] Acc:[%d,%d,%d] Gyro:[%d,%d,%d] R/P/Y:[%d,%d,%d] deg | Enc:[%ld,%ld]\r\n",
               accel[0], accel[1], accel[2],
               gyro[0], gyro[1], gyro[2],
               (int)roll, (int)pitch, (int)yaw,
               (long)app_motion_get_encoder_total(false),
               (long)app_motion_get_encoder_total(true));
    } else {
        printf("[IMU] not ready | Enc:[%ld,%ld]\r\n",
               (long)app_motion_get_encoder_total(false),
               (long)app_motion_get_encoder_total(true));
    }

    bsp_charger_status_t charger;
    bsp_battery_data_t   battery;
    app_power_get_charger(&charger);
    app_power_get_battery(&battery);

    printf("[BMS] OK=%d | USB=%d | OTG=%d | VBUS=%umV | VBAT=%umV | State=%d | Fault=0x%02X\r\n",
           charger.is_present, charger.vbus_connected, charger.otg_active,
           charger.vbus_mv, charger.vbat_mv, charger.charge_state, charger.fault_reg);

    printf("[GAUGE] OK=%d | V=%umV | I=%dmA | SOC=%u%% | Rem=%umAh\r\n\r\n",
           battery.is_present, battery.voltage_mv, battery.current_ma,
           battery.soc_percent, battery.remaining_cap_mah);

    bsp_log_unlock();
}

void app_test_init(void)
{
    step_idx     = APP_TEST_NUM_STEPS;
    step_tick_ms = bsp_get_tick();
    log_tick_ms  = step_tick_ms;
    telemetry_on = false;
}

void app_test_start(void)
{
    uint32_t now = bsp_get_tick();

    printf("[TEST] Init complete, starting hardware tests...\r\n");

    app_io_audio_set_volume(APP_TEST_AUDIO_VOLUME);
    app_io_audio_play_track(1u);

    step_idx     = 0u;
    step_tick_ms = now;
    log_tick_ms  = now;
    telemetry_on = true;
    app_test_apply_step(&test_steps[0]);
}

void app_test_process(void)
{
    uint32_t now = bsp_get_tick();

    if (step_idx < APP_TEST_NUM_STEPS) {
        if ((now - step_tick_ms) >= test_steps[step_idx].duration_ms) {
            step_idx++;
            step_tick_ms = now;
            if (step_idx < APP_TEST_NUM_STEPS) {
                app_test_apply_step(&test_steps[step_idx]);
            } else {
                app_motion_gripper_open();
                printf("[TEST] Actuator test sequence complete.\r\n");
            }
        }
    }

    if (telemetry_on && (now - log_tick_ms) >= APP_TEST_LOG_PERIOD_MS) {
        log_tick_ms = now;
        app_test_print_telemetry();
    }
}

bool app_test_is_running(void)
{
    return (step_idx < APP_TEST_NUM_STEPS);
}

#endif /* APP_TEST_SCAN_MODE */
