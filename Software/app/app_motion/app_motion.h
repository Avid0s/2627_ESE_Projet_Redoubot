#ifndef APP_MOTION_H
#define APP_MOTION_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    APP_GRIPPER_OPEN = 0,
    APP_GRIPPER_CLOSING,
    APP_GRIPPER_HOLDING
} app_gripper_state_t;

void app_motion_init(void);
void app_motion_process(void);

/* Drive commands (speed in -1000..+1000) */
void    app_motion_drive(int16_t left_speed, int16_t right_speed);
void    app_motion_stop(bool brake);
void    app_motion_motor_set(bool right, int16_t speed);
void    app_motion_motor_brake(bool right);
void    app_motion_motor_coast(bool right);
int32_t app_motion_get_encoder_total(bool right);
int32_t app_motion_get_encoder_delta(bool right);
void    app_motion_reset_encoders(void);

/* Gripper / Servo */
void                app_motion_servo_set_angle(int16_t angle);
void                app_motion_gripper_open(void);
void                app_motion_gripper_set_object_present(bool present);
bool                app_motion_gripper_has_object(void);
app_gripper_state_t app_motion_gripper_get_state(void);

/* Orientation / Heading / IMU */
bool  app_motion_is_imu_ready(void);
float app_motion_get_heading_deg(void);
void  app_motion_get_imu_angles_deg(float *roll, float *pitch, float *yaw);
void  app_motion_get_imu_raw(int16_t accel[3], int16_t gyro[3]);

#endif /* APP_MOTION_H */
