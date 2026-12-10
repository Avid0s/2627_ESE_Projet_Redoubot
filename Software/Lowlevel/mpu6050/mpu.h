#ifndef INC_MPU_H_
#define INC_MPU_H_

#include <stdbool.h>
#include <stdint.h>

bool mpu_init(void);
void mpu_calibrate(void);
void mpu_read_data(int16_t *accel_data, int16_t *gyro_data);
void filter_data(int16_t *accel_data, int16_t *gyro_data, float *true_angle_rad, float dt);

#endif /* INC_MPU_H_ */
