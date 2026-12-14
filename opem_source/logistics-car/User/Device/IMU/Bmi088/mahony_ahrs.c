#include "mahony_ahrs.h"

#include <math.h>
#include <stddef.h>

#define MAHONY_MIN_NORM_SQUARED 1.0e-12f
#define MAHONY_MAX_DT_SECONDS   0.05f

static float MahonyAHRS_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static bool MahonyAHRS_NormalizeQuaternion(mahony_ahrs_t *ahrs)
{
    float norm_squared;
    float reciprocal_norm;
    unsigned int index;

    norm_squared = ahrs->q[0] * ahrs->q[0] +
                   ahrs->q[1] * ahrs->q[1] +
                   ahrs->q[2] * ahrs->q[2] +
                   ahrs->q[3] * ahrs->q[3];
    if (norm_squared <= MAHONY_MIN_NORM_SQUARED)
    {
        return false;
    }

    reciprocal_norm = 1.0f / sqrtf(norm_squared);
    for (index = 0U; index < 4U; index++)
    {
        ahrs->q[index] *= reciprocal_norm;
    }
    return true;
}

void MahonyAHRS_Init(mahony_ahrs_t *ahrs, float kp)
{
    if (ahrs == NULL)
    {
        return;
    }

    ahrs->q[0] = 1.0f;
    ahrs->q[1] = 0.0f;
    ahrs->q[2] = 0.0f;
    ahrs->q[3] = 0.0f;
    ahrs->kp = (kp > 0.0f) ? kp : 0.0f;
}

bool MahonyAHRS_SetEulerRadians(mahony_ahrs_t *ahrs, float roll, float pitch, float yaw)
{
    float half_roll;
    float half_pitch;
    float half_yaw;
    float cr;
    float sr;
    float cp;
    float sp;
    float cy;
    float sy;

    if (ahrs == NULL)
    {
        return false;
    }

    half_roll = 0.5f * roll;
    half_pitch = 0.5f * pitch;
    half_yaw = 0.5f * yaw;
    cr = cosf(half_roll);
    sr = sinf(half_roll);
    cp = cosf(half_pitch);
    sp = sinf(half_pitch);
    cy = cosf(half_yaw);
    sy = sinf(half_yaw);

    ahrs->q[0] = cr * cp * cy + sr * sp * sy;
    ahrs->q[1] = sr * cp * cy - cr * sp * sy;
    ahrs->q[2] = cr * sp * cy + sr * cp * sy;
    ahrs->q[3] = cr * cp * sy - sr * sp * cy;

    return MahonyAHRS_NormalizeQuaternion(ahrs);
}

bool MahonyAHRS_Update(mahony_ahrs_t *ahrs,
                       float gyro_x, float gyro_y, float gyro_z,
                       float accel_x, float accel_y, float accel_z,
                       float dt, float accel_weight)
{
    float accel_norm_squared;
    float reciprocal_accel_norm;
    float half_vx;
    float half_vy;
    float half_vz;
    float half_ex;
    float half_ey;
    float half_ez;
    float q0;
    float q1;
    float q2;
    float q3;
    float half_dt;

    if ((ahrs == NULL) || (dt <= 0.0f) || (dt > MAHONY_MAX_DT_SECONDS))
    {
        return false;
    }

    accel_weight = MahonyAHRS_Clamp(accel_weight, 0.0f, 1.0f);
    accel_norm_squared = accel_x * accel_x + accel_y * accel_y + accel_z * accel_z;

    if ((accel_weight > 0.0f) && (accel_norm_squared > MAHONY_MIN_NORM_SQUARED))
    {
        reciprocal_accel_norm = 1.0f / sqrtf(accel_norm_squared);
        accel_x *= reciprocal_accel_norm;
        accel_y *= reciprocal_accel_norm;
        accel_z *= reciprocal_accel_norm;

        half_vx = ahrs->q[1] * ahrs->q[3] - ahrs->q[0] * ahrs->q[2];
        half_vy = ahrs->q[0] * ahrs->q[1] + ahrs->q[2] * ahrs->q[3];
        half_vz = ahrs->q[0] * ahrs->q[0] - 0.5f + ahrs->q[3] * ahrs->q[3];

        half_ex = accel_y * half_vz - accel_z * half_vy;
        half_ey = accel_z * half_vx - accel_x * half_vz;
        half_ez = accel_x * half_vy - accel_y * half_vx;

        gyro_x += 2.0f * ahrs->kp * accel_weight * half_ex;
        gyro_y += 2.0f * ahrs->kp * accel_weight * half_ey;
        gyro_z += 2.0f * ahrs->kp * accel_weight * half_ez;
    }

    q0 = ahrs->q[0];
    q1 = ahrs->q[1];
    q2 = ahrs->q[2];
    q3 = ahrs->q[3];
    half_dt = 0.5f * dt;

    ahrs->q[0] += (-q1 * gyro_x - q2 * gyro_y - q3 * gyro_z) * half_dt;
    ahrs->q[1] += ( q0 * gyro_x + q2 * gyro_z - q3 * gyro_y) * half_dt;
    ahrs->q[2] += ( q0 * gyro_y - q1 * gyro_z + q3 * gyro_x) * half_dt;
    ahrs->q[3] += ( q0 * gyro_z + q1 * gyro_y - q2 * gyro_x) * half_dt;

    return MahonyAHRS_NormalizeQuaternion(ahrs);
}

void MahonyAHRS_GetEulerRadians(const mahony_ahrs_t *ahrs,
                               float *roll, float *pitch, float *yaw)
{
    float sin_pitch;

    if ((ahrs == NULL) || (roll == NULL) || (pitch == NULL) || (yaw == NULL))
    {
        return;
    }

    *roll = atan2f(2.0f * (ahrs->q[0] * ahrs->q[1] + ahrs->q[2] * ahrs->q[3]),
                   1.0f - 2.0f * (ahrs->q[1] * ahrs->q[1] + ahrs->q[2] * ahrs->q[2]));

    sin_pitch = 2.0f * (ahrs->q[0] * ahrs->q[2] - ahrs->q[3] * ahrs->q[1]);
    sin_pitch = MahonyAHRS_Clamp(sin_pitch, -1.0f, 1.0f);
    *pitch = asinf(sin_pitch);

    *yaw = atan2f(2.0f * (ahrs->q[0] * ahrs->q[3] + ahrs->q[1] * ahrs->q[2]),
                  1.0f - 2.0f * (ahrs->q[2] * ahrs->q[2] + ahrs->q[3] * ahrs->q[3]));
}
