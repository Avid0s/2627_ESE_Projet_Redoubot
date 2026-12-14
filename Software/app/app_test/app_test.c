#include "app_test.h"
#include "app_motion.h"
#include "app_sensors.h"
#include "bsp.h"
#include "mapping.h"
#include "odom.h"
#include <stdio.h>
#include <math.h>
static bool     navigation_test_running = false;
static uint32_t navigation_test_start_ms = 0u;

#define APP_TEST_ENCODER_CPR 2800.0f
#define APP_TEST_WHEEL_DIAMETER_M 0.043f
#define APP_TEST_WHEEL_CIRCUMFERENCE_M (APP_TEST_WHEEL_DIAMETER_M * 3.14159265359f)
#define APP_TEST_SPIN_SPEED 500
#define APP_TEST_SPIN_TIMEOUT_MS 30000u
#define APP_TEST_TOF_PERIOD_MS 100u

static float navigation_previous_heading_deg = 0.0f;
static float navigation_rotated_deg = 0.0f;
static uint32_t navigation_tof_last_ms = 0u;

static void app_test_run_navigation_test(void)
{
    odom_init();
    mapping_init();
    app_motion_reset_encoders();

    navigation_previous_heading_deg = app_motion_is_imu_ready()
                                    ? app_motion_get_heading_deg()
                                    : 0.0f;
    navigation_rotated_deg = 0.0f;
    navigation_tof_last_ms = bsp_get_tick();
    navigation_test_running = true;
    navigation_test_start_ms = bsp_get_tick();

    printf("[TEST][360] Starting 360 degree turn (motor/actuator sequences paused).\r\n");
    app_motion_drive(-APP_TEST_SPIN_SPEED, APP_TEST_SPIN_SPEED);
}

static void app_test_process_navigation(void)
{
    uint32_t now = bsp_get_tick();
    if (!navigation_test_running) {
        return;
    }

    int32_t left_delta = app_motion_get_encoder_delta(false);
    int32_t right_delta = app_motion_get_encoder_delta(true);
    float left_m = (float)left_delta / APP_TEST_ENCODER_CPR * APP_TEST_WHEEL_CIRCUMFERENCE_M;
    float right_m = (float)right_delta / APP_TEST_ENCODER_CPR * APP_TEST_WHEEL_CIRCUMFERENCE_M;

    float theta_rad = 0.0f;
    if (app_motion_is_imu_ready()) {
        float heading_deg = app_motion_get_heading_deg();
        float heading_delta = heading_deg - navigation_previous_heading_deg;
        if (heading_delta > 180.0f) {
            heading_delta -= 360.0f;
        } else if (heading_delta < -180.0f) {
            heading_delta += 360.0f;
        }
        navigation_previous_heading_deg = heading_deg;
        navigation_rotated_deg += fabsf(heading_delta);
        theta_rad = heading_deg * 3.14159265359f / 180.0f;
    }
    odom_update(left_m, right_m, theta_rad);

    if ((now - navigation_tof_last_ms) >= APP_TEST_TOF_PERIOD_MS) {
        navigation_tof_last_ms = now;
        int tof_mm = app_sensors_read_distance_now_mm();
        if (tof_mm > 0 && tof_mm < BSP_TOF_NO_TARGET_MM) {
            generate_map((uint16_t)tof_mm, 0.0f);
        }

        OdomPose pose = odom_get_pose();
        int16_t accel[3], gyro[3];
        app_motion_get_imu_raw(accel, gyro);
        printf("[TEST][360] Rotation=%.1f deg | Enc delta L=%ld R=%ld\r\n",
               navigation_rotated_deg,
               (long)left_delta, (long)right_delta);
        printf("[TEST][360] ToF=%d mm | Acc=[%d,%d,%d] Gyro=[%d,%d,%d]\r\n",
               tof_mm,
               accel[0], accel[1], accel[2],
               gyro[0], gyro[1], gyro[2]);
        printf("[TEST][360] Map points=%lu | Pose X=%.3f m Y=%.3f m Theta=%.3f rad\r\n",
               (unsigned long)mapping_get_point_count(),
               pose.x, pose.y, pose.theta);
    }

    if (navigation_rotated_deg >= 350.0f ||
        (now - navigation_test_start_ms) >= APP_TEST_SPIN_TIMEOUT_MS) {
        navigation_test_running = false;
        app_motion_stop(true);
        OdomPose pose = odom_get_pose();
        printf("[TEST][360] Complete | Rotation=%.1f deg | Map points=%lu | Final X=%.3f m Y=%.3f m\r\n",
               navigation_rotated_deg,
               (unsigned long)mapping_get_point_count(),
               pose.x, pose.y);
    }
}

void app_test_init(void)
{
    navigation_test_running = false;
    navigation_test_start_ms = 0u;
}

void app_test_start(void)
{
    printf("[TEST] Init complete, starting 360-degree map scan...\r\n");
    app_test_run_navigation_test();
}

void app_test_process(void)
{
    app_test_process_navigation();
}

bool app_test_is_running(void)
{
    return navigation_test_running;
}
