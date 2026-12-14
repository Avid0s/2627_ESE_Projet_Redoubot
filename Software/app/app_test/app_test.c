#include "app_test.h"
#include "app_io.h"
#include "app_motion.h"
#include "app_power.h"
#include "app_sensors.h"
#include "bsp.h"
#include <stdio.h>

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
