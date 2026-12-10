#include "bsp_motion.h"
#include "bsp.h"
#include "driver.h"
#include "encoder.h"
#include "mpu.h"
#include "servo.h"
#include "FreeRTOS.h"
#include "task.h"

#define BSP_MOTION_IMU_PERIOD_MS 10u
#define BSP_RAD_TO_DEG           57.2957795f

/* Flip so that a positive speed means "forward" for both sides */
static const bool motor_invert[2] = {
    [BSP_MOTOR_LEFT]  = false,
    [BSP_MOTOR_RIGHT] = true
};

static bool     imu_ready       = false;
static uint32_t imu_last_ms     = 0u;
static int32_t  enc_last_delta[2] = {0, 0};
static int16_t  imu_accel[3]    = {0, 0, 0};
static int16_t  imu_gyro[3]     = {0, 0, 0};
static float    imu_angles_deg[3] = {0.0f, 0.0f, 0.0f};

bool bsp_motion_init(void)
{
    encoder_init();
    driver_init();
    servo_init();

    enc_last_delta[BSP_MOTOR_LEFT]  = 0;
    enc_last_delta[BSP_MOTOR_RIGHT] = 0;

    imu_ready = mpu_init();
    if (imu_ready) {
        mpu_calibrate();
    }
    imu_last_ms = bsp_get_tick();

    return imu_ready;
}

void bsp_motion_process(void)
{
    int32_t d_left  = encoder_update(ENCODER_L);
    int32_t d_right = encoder_update(ENCODER_R);

    taskENTER_CRITICAL();
    enc_last_delta[BSP_MOTOR_LEFT]  = d_left;
    enc_last_delta[BSP_MOTOR_RIGHT] = d_right;
    taskEXIT_CRITICAL();

    if (!imu_ready) {
        return;
    }

    uint32_t now = bsp_get_tick();
    uint32_t elapsed_ms = now - imu_last_ms;
    if (elapsed_ms >= BSP_MOTION_IMU_PERIOD_MS) {
        float dt = (float)elapsed_ms / 1000.0f;
        int16_t accel_tmp[3] = {0, 0, 0};
        int16_t gyro_tmp[3]  = {0, 0, 0};
        float angles_rad[3]  = {0.0f, 0.0f, 0.0f};

        if (bsp_i2c3_lock(10u)) {
            imu_last_ms = now;
            mpu_read_data(accel_tmp, gyro_tmp);
            bsp_i2c3_unlock();

            filter_data(accel_tmp, gyro_tmp, angles_rad, dt);

            taskENTER_CRITICAL();
            for (int i = 0; i < 3; i++) {
                imu_accel[i]      = accel_tmp[i];
                imu_gyro[i]       = gyro_tmp[i];
                imu_angles_deg[i] = angles_rad[i] * BSP_RAD_TO_DEG;
            }
            taskEXIT_CRITICAL();
        }
    }
}

void bsp_motion_motor_set_speed(bsp_motor_id_t motor, int16_t speed)
{
    if (motor > BSP_MOTOR_RIGHT) {
        return;
    }
    if (speed > BSP_MOTOR_SPEED_MAX) {
        speed = BSP_MOTOR_SPEED_MAX;
    } else if (speed < -BSP_MOTOR_SPEED_MAX) {
        speed = -BSP_MOTOR_SPEED_MAX;
    }

    if (motor_invert[motor]) {
        speed = (int16_t)(-speed);
    }

    driver_id_t d = (driver_id_t)motor;
    if (speed >= 0) {
        driver_forward(d, (uint16_t)speed);
    } else {
        driver_reverse(d, (uint16_t)(-speed));
    }
}

void bsp_motion_motor_coast(bsp_motor_id_t motor)
{
    if (motor <= BSP_MOTOR_RIGHT) {
        driver_coast((driver_id_t)motor);
    }
}

void bsp_motion_motor_brake(bsp_motor_id_t motor)
{
    if (motor <= BSP_MOTOR_RIGHT) {
        driver_brake((driver_id_t)motor);
    }
}

void bsp_motion_motor_sleep(bool sleep)
{
    driver_sleep(sleep);
}

int32_t bsp_motion_encoder_get_total(bsp_motor_id_t motor)
{
    if (motor > BSP_MOTOR_RIGHT) {
        return 0;
    }
    taskENTER_CRITICAL();
    int32_t total = encoder_get_total((encoder_id_t)motor);
    taskEXIT_CRITICAL();
    return total;
}

int32_t bsp_motion_encoder_get_delta(bsp_motor_id_t motor)
{
    if (motor > BSP_MOTOR_RIGHT) {
        return 0;
    }
    taskENTER_CRITICAL();
    int32_t delta = enc_last_delta[motor];
    taskEXIT_CRITICAL();
    return delta;
}

void bsp_motion_encoder_reset(bsp_motor_id_t motor)
{
    if (motor <= BSP_MOTOR_RIGHT) {
        taskENTER_CRITICAL();
        encoder_reset((encoder_id_t)motor);
        enc_last_delta[motor] = 0;
        taskEXIT_CRITICAL();
    }
}

void bsp_motion_servo_set_angle(int16_t angle)
{
    servo_set_position(angle);
}

int16_t bsp_motion_servo_get_angle(void)
{
    return servo_get_position();
}

bool bsp_motion_imu_is_ready(void)
{
    return imu_ready;
}

void bsp_motion_imu_calibrate(void)
{
    if (imu_ready && bsp_i2c3_lock(500u)) {
        mpu_calibrate();
        bsp_i2c3_unlock();
    }
}

void bsp_motion_imu_get_angles_deg(float *roll, float *pitch, float *yaw)
{
    taskENTER_CRITICAL();
    if (roll)  { *roll  = imu_angles_deg[0]; }
    if (pitch) { *pitch = imu_angles_deg[1]; }
    if (yaw)   { *yaw   = imu_angles_deg[2]; }
    taskEXIT_CRITICAL();
}

void bsp_motion_imu_get_raw(int16_t accel[3], int16_t gyro[3])
{
    taskENTER_CRITICAL();
    if (accel) {
        accel[0] = imu_accel[0];
        accel[1] = imu_accel[1];
        accel[2] = imu_accel[2];
    }
    if (gyro) {
        gyro[0] = imu_gyro[0];
        gyro[1] = imu_gyro[1];
        gyro[2] = imu_gyro[2];
    }
    taskEXIT_CRITICAL();
}
