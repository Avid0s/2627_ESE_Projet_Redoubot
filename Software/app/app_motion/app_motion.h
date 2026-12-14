#ifndef APP_MOTION_H
#define APP_MOTION_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    APP_GRIPPER_OPEN = 0,
    APP_GRIPPER_CLOSING,
    APP_GRIPPER_HOLDING
} app_gripper_state_t;

typedef enum {
    APP_MOTION_STOP = 0,
    APP_MOTION_ROTATE_SCAN,
    APP_MOTION_GOTO_NEXT_WP,
    APP_MOTION_ALIGN_TOF_MIN,
    APP_MOTION_APPROACH_SLOW,
    APP_MOTION_FORWARD_SLOW,
    APP_MOTION_ROTATE_TO_YAW,
    APP_MOTION_GOTO_XY,
    APP_MOTION_REVERSE_15CM
} app_motion_mode_t;

void app_motion_init(void);
void app_motion_process(void);

/* High-level FSM motion controller */
void              app_motion_set_mode(app_motion_mode_t mode);
app_motion_mode_t app_motion_get_mode(void);
void              app_motion_set_target_xy(float x_mm, float y_mm);
void              app_motion_set_target_yaw(float yaw_deg);
void              app_motion_feed_tof_mm(int tof_mm);
void              app_motion_get_pose(float *x_mm, float *y_mm, float *yaw_deg);
float             app_motion_get_scan_angle_deg(void);
float             app_motion_get_yaw_error_deg(void);
float             app_motion_get_dist_error_mm(void);
bool              app_motion_is_yaw_reached(void);
bool              app_motion_is_target_reached(void);
void              app_motion_disable_driver(void);

/* Drive commands (speed in -1000..+1000) */
void    app_motion_drive(int16_t left_speed, int16_t right_speed);
void    app_motion_stop(bool brake);
void    app_motion_motor_set(bool right, int16_t speed);
void    app_motion_motor_brake(bool right);
void    app_motion_motor_coast(bool right);
int32_t app_motion_get_encoder_total(bool right);

/* Gripper / Servo */
void                app_motion_servo_set_angle(int16_t angle);
void                app_motion_gripper_open(void);
void                app_motion_gripper_close(void);
void                app_motion_gripper_set_object_present(bool present);
bool                app_motion_gripper_has_object(void);
app_gripper_state_t app_motion_gripper_get_state(void);

/* Orientation / Heading / IMU */
bool  app_motion_is_imu_ready(void);
void  app_motion_calibrate_imu(void);
float app_motion_get_heading_deg(void);
void  app_motion_get_imu_angles_deg(float *roll, float *pitch, float *yaw);
void  app_motion_get_imu_raw(int16_t accel[3], int16_t gyro[3]);

#endif /* APP_MOTION_H */
