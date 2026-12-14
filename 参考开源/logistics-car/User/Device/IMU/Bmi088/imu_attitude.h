#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>
#include "mahony_ahrs.h"

#define IMU_ATTITUDE_OK                 0x00U
#define IMU_ATTITUDE_NOT_READY          0x01U
#define IMU_ATTITUDE_NOT_INITIALIZED    0xE0U
#define IMU_ATTITUDE_CALIBRATION_ERROR  0xE1U
#define IMU_ATTITUDE_TIMING_ERROR       0xE2U
#define IMU_ATTITUDE_SENSOR_ERROR       0xE3U

typedef struct
{
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float yaw_total_deg;
    /* 最近一次经过坐标变换和零偏补偿后的机体角速度，单位 rad/s。 */
    float gyro_body_rad_s[3];
    /* 最近一次加速度模长，单位 m/s^2，用于判断运动冲击和加速度计可信度。 */
    float accel_norm_mps2;
    float gyro_bias[3];
    float temperature_c;
    uint32_t update_count;
    uint32_t read_error_count;
    uint8_t last_sensor_error;
    bool calibrated;
    bool stationary;
} imu_attitude_t;

typedef struct
{
    mahony_ahrs_t ahrs;
    imu_attitude_t output;
    float yaw_offset_deg;
    float previous_yaw_deg;
    float raw_yaw_deg;
    uint32_t stationary_sample_count;
    bool yaw_initialized;
} imu_attitude_filter_t;

void IMU_Attitude_MapSensorToBody(const float sensor[3], float body[3]);
float IMU_Attitude_CalculateAccelWeight(float accel_norm);
bool IMU_Attitude_FilterInit(imu_attitude_filter_t *filter,
                             const float gyro_bias_sensor[3],
                             const float accel_sensor[3],
                             float temperature_c);
bool IMU_Attitude_FilterUpdate(imu_attitude_filter_t *filter,
                               const float gyro_sensor[3],
                               const float accel_sensor[3],
                               float temperature_c,
                               float dt);
void IMU_Attitude_FilterResetYaw(imu_attitude_filter_t *filter);

uint8_t IMU_Attitude_Init(void);
uint8_t IMU_Attitude_Update(void);
const imu_attitude_t *IMU_Attitude_Get(void);
void IMU_Attitude_ResetYaw(void);

#endif
