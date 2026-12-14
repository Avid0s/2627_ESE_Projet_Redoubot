#include "app_motion.h"
#include "bsp.h"
#include "bsp_motion.h"
#include <stddef.h>

#define APP_GRIPPER_OPEN_ANGLE     120
#define APP_GRIPPER_CLOSED_ANGLE   40
#define APP_GRIPPER_DEBOUNCE_MS    200u
#define APP_GRIPPER_CLOSE_MS       500u

static app_gripper_state_t grip_state     = APP_GRIPPER_OPEN;
static uint32_t            grip_t0_ms     = 0u;
static bool                object_present = false;

static void app_motion_process_gripper(uint32_t now)
{
    switch (grip_state) {
        case APP_GRIPPER_OPEN:
            if (!object_present) {
                grip_t0_ms = now;
            } else if ((now - grip_t0_ms) >= APP_GRIPPER_DEBOUNCE_MS) {
                bsp_motion_servo_set_angle(APP_GRIPPER_CLOSED_ANGLE);
                grip_t0_ms = now;
                grip_state = APP_GRIPPER_CLOSING;
            }
            break;

        case APP_GRIPPER_CLOSING:
            if ((now - grip_t0_ms) >= APP_GRIPPER_CLOSE_MS) {
                grip_state = APP_GRIPPER_HOLDING;
            }
            break;

        case APP_GRIPPER_HOLDING:
        default:
            break; /* stays closed until app_motion_gripper_open() */
    }
}

void app_motion_init(void)
{
    app_motion_stop(false);
    object_present = false;
    app_motion_gripper_open();
}

void app_motion_process(void)
{
    app_motion_process_gripper(bsp_get_tick());
}

void app_motion_drive(int16_t left_speed, int16_t right_speed)
{
    bsp_motion_motor_set_speed(BSP_MOTOR_LEFT, left_speed);
    bsp_motion_motor_set_speed(BSP_MOTOR_RIGHT, right_speed);
}

void app_motion_stop(bool brake)
{
    if (brake) {
        bsp_motion_motor_brake(BSP_MOTOR_LEFT);
        bsp_motion_motor_brake(BSP_MOTOR_RIGHT);
    } else {
        bsp_motion_motor_coast(BSP_MOTOR_LEFT);
        bsp_motion_motor_coast(BSP_MOTOR_RIGHT);
    }
}

void app_motion_motor_set(bool right, int16_t speed)
{
    bsp_motion_motor_set_speed(right ? BSP_MOTOR_RIGHT : BSP_MOTOR_LEFT, speed);
}

void app_motion_motor_brake(bool right)
{
    bsp_motion_motor_brake(right ? BSP_MOTOR_RIGHT : BSP_MOTOR_LEFT);
}

void app_motion_motor_coast(bool right)
{
    bsp_motion_motor_coast(right ? BSP_MOTOR_RIGHT : BSP_MOTOR_LEFT);
}

int32_t app_motion_get_encoder_total(bool right)
{
    return bsp_motion_encoder_get_total(right ? BSP_MOTOR_RIGHT : BSP_MOTOR_LEFT);
}

int32_t app_motion_get_encoder_delta(bool right)
{
    return bsp_motion_encoder_get_delta(right ? BSP_MOTOR_RIGHT : BSP_MOTOR_LEFT);
}

void app_motion_reset_encoders(void)
{
    bsp_motion_encoder_reset(BSP_MOTOR_LEFT);
    bsp_motion_encoder_reset(BSP_MOTOR_RIGHT);
}

void app_motion_servo_set_angle(int16_t angle)
{
    bsp_motion_servo_set_angle(angle);
}

void app_motion_gripper_open(void)
{
    bsp_motion_servo_set_angle(APP_GRIPPER_OPEN_ANGLE);
    grip_state = APP_GRIPPER_OPEN;
    grip_t0_ms = bsp_get_tick();
}

void app_motion_gripper_set_object_present(bool present)
{
    object_present = present;
}

bool app_motion_gripper_has_object(void)
{
    return (grip_state == APP_GRIPPER_HOLDING);
}

app_gripper_state_t app_motion_gripper_get_state(void)
{
    return grip_state;
}

bool app_motion_is_imu_ready(void)
{
    return bsp_motion_imu_is_ready();
}

float app_motion_get_heading_deg(void)
{
    float yaw = 0.0f;
    bsp_motion_imu_get_angles_deg(NULL, NULL, &yaw);
    return yaw;
}

void app_motion_get_imu_angles_deg(float *roll, float *pitch, float *yaw)
{
    bsp_motion_imu_get_angles_deg(roll, pitch, yaw);
}

void app_motion_get_imu_raw(int16_t accel[3], int16_t gyro[3])
{
    bsp_motion_imu_get_raw(accel, gyro);
}
