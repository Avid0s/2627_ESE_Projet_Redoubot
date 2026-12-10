#ifndef BSP_MOTION_H
#define BSP_MOTION_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_MOTOR_SPEED_MAX 1000

typedef enum {
    BSP_MOTOR_LEFT = 0,
    BSP_MOTOR_RIGHT = 1
} bsp_motor_id_t;

bool bsp_motion_init(void);
void bsp_motion_process(void);

/* Motors */
void bsp_motion_motor_set_speed(bsp_motor_id_t motor, int16_t speed);
void bsp_motion_motor_coast(bsp_motor_id_t motor);
void bsp_motion_motor_brake(bsp_motor_id_t motor);
void bsp_motion_motor_sleep(bool sleep);

/* Encoders */
int32_t bsp_motion_encoder_get_total(bsp_motor_id_t motor);
int32_t bsp_motion_encoder_get_delta(bsp_motor_id_t motor);
void    bsp_motion_encoder_reset(bsp_motor_id_t motor);

/* Servos (gripper) */
void    bsp_motion_servo_set_angle(int16_t angle);
int16_t bsp_motion_servo_get_angle(void);

/* IMU (MPU6050) */
bool bsp_motion_imu_is_ready(void);
void bsp_motion_imu_calibrate(void);
void bsp_motion_imu_get_angles_deg(float *roll, float *pitch, float *yaw);
void bsp_motion_imu_get_raw(int16_t accel[3], int16_t gyro[3]);

#endif /* BSP_MOTION_H */
