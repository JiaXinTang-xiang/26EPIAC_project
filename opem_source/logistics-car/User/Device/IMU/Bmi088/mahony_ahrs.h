#ifndef MAHONY_AHRS_H
#define MAHONY_AHRS_H

#include <stdbool.h>

typedef struct
{
    float q[4];
    float kp;
} mahony_ahrs_t;

void MahonyAHRS_Init(mahony_ahrs_t *ahrs, float kp);
bool MahonyAHRS_SetEulerRadians(mahony_ahrs_t *ahrs, float roll, float pitch, float yaw);
bool MahonyAHRS_Update(mahony_ahrs_t *ahrs,
                       float gyro_x, float gyro_y, float gyro_z,
                       float accel_x, float accel_y, float accel_z,
                       float dt, float accel_weight);
void MahonyAHRS_GetEulerRadians(const mahony_ahrs_t *ahrs,
                               float *roll, float *pitch, float *yaw);

#endif
