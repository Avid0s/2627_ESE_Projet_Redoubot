#include "mpu.h"
#include "MPU6050.h"
#include <math.h>

#define GYRO_SENSITIVITY_250DPS  131.0f
#define DEG_TO_RAD               (3.14159265358979323846f / 180.0f)

static int32_t gyro_offset[3] = {0, 0, 0};

bool mpu_init(void) {
    // Initializes MPU and checks WHO_AM_I register over I2C3
    MPU6050_I2C_Init();
    MPU6050_Initialize();

    return MPU6050_TestConnection();
}

void mpu_calibrate(void) {
    // Calibrates the MPU gyroscope offsets by averaging 100 samples
    // Keep the robot completely stationary while calling this function
    int16_t accel_data[3] = {0, 0, 0};
    int16_t gyro_data[3] = {0, 0, 0};
    int32_t gyro_sum[3] = {0, 0, 0};

    gyro_offset[0] = 0;
    gyro_offset[1] = 0;
    gyro_offset[2] = 0;

    for (int i = 0; i < 100; i++) {
        mpu_read_data(accel_data, gyro_data);
        gyro_sum[0] += gyro_data[0];
        gyro_sum[1] += gyro_data[1];
        gyro_sum[2] += gyro_data[2];
        HAL_Delay(2); // Wait for new sample (~1kHz internal rate)
    }

    gyro_offset[0] = gyro_sum[0] / 100;
    gyro_offset[1] = gyro_sum[1] / 100;
    gyro_offset[2] = gyro_sum[2] / 100;
}

void mpu_read_data(int16_t *accel_data, int16_t *gyro_data) {
    // Reads raw 16-bit accel and bias-corrected gyro data
    int16_t raw_data[6];

    MPU6050_GetRawAccelGyro(raw_data);
    accel_data[0] = raw_data[0]; // X-axis accelerometer
    accel_data[1] = raw_data[1]; // Y-axis accelerometer
    accel_data[2] = raw_data[2]; // Z-axis accelerometer

    gyro_data[0] = (int16_t)(raw_data[3] - gyro_offset[0]); // X-axis gyro
    gyro_data[1] = (int16_t)(raw_data[4] - gyro_offset[1]); // Y-axis gyro
    gyro_data[2] = (int16_t)(raw_data[5] - gyro_offset[2]); // Z-axis gyro
}

void filter_data(int16_t *accel_data, int16_t *gyro_data, float *true_angle_rad, float dt) {
    // Complementary filter fusing accelerometer tilt and integrated gyroscope rate
    // Note: Standard tilt angles (Roll/Pitch) are valid on axes 0 (X) and 1 (Y).
    // Axis 2 (Z / Yaw) cannot be corrected by gravity alone and will drift over time.
    const float alpha = 0.98f; // High-pass weight for gyro, (1 - alpha) low-pass weight for accel
    static float angle_rad[3] = {0.0f, 0.0f, 0.0f};

    // Convert raw gyro LSB to rad/s (assuming default +/- 250 deg/s scale)
    float gyro_rate_rad[3];
    for (int i = 0; i < 3; i++) {
        gyro_rate_rad[i] = ((float)gyro_data[i] / GYRO_SENSITIVITY_250DPS) * DEG_TO_RAD;
    }

    // Calculate Roll (X) and Pitch (Y) from gravity vector
    float accel_roll  = atan2f((float)accel_data[1], (float)accel_data[2]);
    float accel_pitch = atan2f(-(float)accel_data[0],
                               sqrtf((float)accel_data[1] * accel_data[1] + (float)accel_data[2] * accel_data[2]));

    // Complementary filter fusion
    angle_rad[0] = alpha * (angle_rad[0] + gyro_rate_rad[0] * dt) + (1.0f - alpha) * accel_roll;
    angle_rad[1] = alpha * (angle_rad[1] + gyro_rate_rad[1] * dt) + (1.0f - alpha) * accel_pitch;
    angle_rad[2] = angle_rad[2] + gyro_rate_rad[2] * dt; // Pure gyro integration for Yaw

    true_angle_rad[0] = angle_rad[0];
    true_angle_rad[1] = angle_rad[1];
    true_angle_rad[2] = angle_rad[2];
}
