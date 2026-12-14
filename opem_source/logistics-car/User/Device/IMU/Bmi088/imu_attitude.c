#include "imu_attitude.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "bmi088.h"
#include "main.h"

#define IMU_GRAVITY_MPS2                    9.80665f
#define IMU_RAD_TO_DEG                      57.295779513082320876f
#define IMU_UPDATE_FREQUENCY_HZ             1000U
#define IMU_CALIBRATION_SAMPLE_COUNT        3000U
#define IMU_CALIBRATION_GYRO_LIMIT_RAD_S    0.0872664626f
#define IMU_CALIBRATION_ACCEL_ERROR_MPS2   (IMU_GRAVITY_MPS2 * 0.15f)
#define IMU_STATIONARY_GYRO_LIMIT_RAD_S     0.0261799388f
#define IMU_STATIONARY_ACCEL_ERROR_MPS2    (IMU_GRAVITY_MPS2 * 0.08f)
#define IMU_STATIONARY_CONFIRM_SAMPLES      500U
#define IMU_BIAS_TRACKING_TIME_CONSTANT_S   5.0f
#define IMU_ACCEL_FULL_WEIGHT_ERROR_MPS2   (IMU_GRAVITY_MPS2 * 0.05f)
#define IMU_ACCEL_ZERO_WEIGHT_ERROR_MPS2   (IMU_GRAVITY_MPS2 * 0.20f)
#define IMU_MAHONY_KP                       2.5f
#define IMU_MIN_ACCEL_NORM_MPS2             1.0e-3f

static float IMU_Attitude_VectorNorm(const float vector[3])
{
    return sqrtf(vector[0] * vector[0] +
                 vector[1] * vector[1] +
                 vector[2] * vector[2]);
}

static float IMU_Attitude_WrapDegrees(float angle_deg)
{
    while (angle_deg > 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg <= -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

void IMU_Attitude_MapSensorToBody(const float sensor[3], float body[3])
{
    if ((sensor == NULL) || (body == NULL))
    {
        return;
    }

    body[0] = sensor[1];
    body[1] = -sensor[0];
    body[2] = sensor[2];
}

float IMU_Attitude_CalculateAccelWeight(float accel_norm)
{
    float error;

    error = fabsf(accel_norm - IMU_GRAVITY_MPS2);
    if (error <= IMU_ACCEL_FULL_WEIGHT_ERROR_MPS2)
    {
        return 1.0f;
    }
    if (error >= IMU_ACCEL_ZERO_WEIGHT_ERROR_MPS2)
    {
        return 0.0f;
    }

    return (IMU_ACCEL_ZERO_WEIGHT_ERROR_MPS2 - error) /
           (IMU_ACCEL_ZERO_WEIGHT_ERROR_MPS2 - IMU_ACCEL_FULL_WEIGHT_ERROR_MPS2);
}

bool IMU_Attitude_FilterInit(imu_attitude_filter_t *filter,
                             const float gyro_bias_sensor[3],
                             const float accel_sensor[3],
                             float temperature_c)
{
    float gyro_bias_body[3];
    float accel_body[3];
    float accel_norm;
    float roll;
    float pitch;
    float yaw;
    unsigned int index;

    if ((filter == NULL) || (gyro_bias_sensor == NULL) || (accel_sensor == NULL))
    {
        return false;
    }

    IMU_Attitude_MapSensorToBody(gyro_bias_sensor, gyro_bias_body);
    IMU_Attitude_MapSensorToBody(accel_sensor, accel_body);
    accel_norm = IMU_Attitude_VectorNorm(accel_body);
    if (accel_norm < IMU_MIN_ACCEL_NORM_MPS2)
    {
        return false;
    }

    memset(filter, 0, sizeof(*filter));
    MahonyAHRS_Init(&filter->ahrs, IMU_MAHONY_KP);

    roll = atan2f(accel_body[1], accel_body[2]);
    pitch = atan2f(-accel_body[0],
                   sqrtf(accel_body[1] * accel_body[1] + accel_body[2] * accel_body[2]));
    if (!MahonyAHRS_SetEulerRadians(&filter->ahrs, roll, pitch, 0.0f))
    {
        return false;
    }

    for (index = 0U; index < 3U; index++)
    {
        filter->output.gyro_bias[index] = gyro_bias_body[index];
    }

    MahonyAHRS_GetEulerRadians(&filter->ahrs, &roll, &pitch, &yaw);
    filter->raw_yaw_deg = yaw * IMU_RAD_TO_DEG;
    filter->yaw_offset_deg = filter->raw_yaw_deg;
    filter->previous_yaw_deg = 0.0f;
    filter->yaw_initialized = true;
    filter->output.roll_deg = roll * IMU_RAD_TO_DEG;
    filter->output.pitch_deg = pitch * IMU_RAD_TO_DEG;
    filter->output.yaw_deg = 0.0f;
    filter->output.yaw_total_deg = 0.0f;
    filter->output.temperature_c = temperature_c;
    filter->output.calibrated = true;
    return true;
}

bool IMU_Attitude_FilterUpdate(imu_attitude_filter_t *filter,
                               const float gyro_sensor[3],
                               const float accel_sensor[3],
                               float temperature_c,
                               float dt)
{
    float gyro_body[3];
    float accel_body[3];
    float gyro_corrected[3];
    float gyro_norm;
    float accel_norm;
    float accel_error;
    float accel_weight;
    float bias_alpha;
    float roll;
    float pitch;
    float yaw;
    float relative_yaw_deg;
    float yaw_delta_deg;
    unsigned int index;

    if ((filter == NULL) || (gyro_sensor == NULL) || (accel_sensor == NULL) ||
        !filter->output.calibrated)
    {
        return false;
    }

    IMU_Attitude_MapSensorToBody(gyro_sensor, gyro_body);
    IMU_Attitude_MapSensorToBody(accel_sensor, accel_body);

    for (index = 0U; index < 3U; index++)
    {
        gyro_corrected[index] = gyro_body[index] - filter->output.gyro_bias[index];
    }

    gyro_norm = IMU_Attitude_VectorNorm(gyro_corrected);
    accel_norm = IMU_Attitude_VectorNorm(accel_body);
    for (index = 0U; index < 3U; index++)
    {
        filter->output.gyro_body_rad_s[index] = gyro_corrected[index];
    }
    filter->output.accel_norm_mps2 = accel_norm;
    accel_error = fabsf(accel_norm - IMU_GRAVITY_MPS2);

    if ((gyro_norm <= IMU_STATIONARY_GYRO_LIMIT_RAD_S) &&
        (accel_error <= IMU_STATIONARY_ACCEL_ERROR_MPS2))
    {
        if (filter->stationary_sample_count < IMU_STATIONARY_CONFIRM_SAMPLES)
        {
            filter->stationary_sample_count++;
        }
    }
    else
    {
        filter->stationary_sample_count = 0U;
    }

    filter->output.stationary =
        (filter->stationary_sample_count >= IMU_STATIONARY_CONFIRM_SAMPLES);

    if (filter->output.stationary && (dt > 0.0f))
    {
        bias_alpha = dt / (IMU_BIAS_TRACKING_TIME_CONSTANT_S + dt);
        for (index = 0U; index < 3U; index++)
        {
            filter->output.gyro_bias[index] +=
                bias_alpha * (gyro_body[index] - filter->output.gyro_bias[index]);
            gyro_corrected[index] = gyro_body[index] - filter->output.gyro_bias[index];
        }
    }

    accel_weight = IMU_Attitude_CalculateAccelWeight(accel_norm);
    if (!MahonyAHRS_Update(&filter->ahrs,
                           gyro_corrected[0], gyro_corrected[1], gyro_corrected[2],
                           accel_body[0], accel_body[1], accel_body[2],
                           dt, accel_weight))
    {
        return false;
    }

    MahonyAHRS_GetEulerRadians(&filter->ahrs, &roll, &pitch, &yaw);
    filter->raw_yaw_deg = yaw * IMU_RAD_TO_DEG;
    relative_yaw_deg = IMU_Attitude_WrapDegrees(filter->raw_yaw_deg - filter->yaw_offset_deg);

    if (!filter->yaw_initialized)
    {
        filter->previous_yaw_deg = relative_yaw_deg;
        filter->yaw_initialized = true;
    }

    yaw_delta_deg = IMU_Attitude_WrapDegrees(relative_yaw_deg - filter->previous_yaw_deg);
    filter->output.yaw_total_deg += yaw_delta_deg;
    filter->previous_yaw_deg = relative_yaw_deg;

    filter->output.roll_deg = roll * IMU_RAD_TO_DEG;
    filter->output.pitch_deg = pitch * IMU_RAD_TO_DEG;
    filter->output.yaw_deg = relative_yaw_deg;
    filter->output.temperature_c = temperature_c;
    filter->output.update_count++;
    return true;
}

void IMU_Attitude_FilterResetYaw(imu_attitude_filter_t *filter)
{
    if (filter == NULL)
    {
        return;
    }

    filter->yaw_offset_deg = filter->raw_yaw_deg;
    filter->previous_yaw_deg = 0.0f;
    filter->output.yaw_deg = 0.0f;
    filter->output.yaw_total_deg = 0.0f;
    filter->yaw_initialized = true;
}

static imu_attitude_filter_t IMU_Attitude_Filter;
static uint32_t IMU_Attitude_LastCycle;
static bool IMU_Attitude_Initialized;
static float IMU_Attitude_CalibrationGyroSum[3];
static float IMU_Attitude_CalibrationAccelSum[3];
static float IMU_Attitude_CalibrationTemperatureSum;
static uint32_t IMU_Attitude_CalibrationAcceptedSamples;

static void IMU_Attitude_DWTInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static bool IMU_Attitude_CalibrationSampleIsStationary(const float gyro[3], const float accel[3])
{
    return (IMU_Attitude_VectorNorm(gyro) <= IMU_CALIBRATION_GYRO_LIMIT_RAD_S) &&
           (fabsf(IMU_Attitude_VectorNorm(accel) - IMU_GRAVITY_MPS2) <=
            IMU_CALIBRATION_ACCEL_ERROR_MPS2);
}

static void IMU_Attitude_ResetCalibration(void)
{
    memset(IMU_Attitude_CalibrationGyroSum,
           0,
           sizeof(IMU_Attitude_CalibrationGyroSum));
    memset(IMU_Attitude_CalibrationAccelSum,
           0,
           sizeof(IMU_Attitude_CalibrationAccelSum));
    IMU_Attitude_CalibrationTemperatureSum = 0.0f;
    IMU_Attitude_CalibrationAcceptedSamples = 0U;
}

static uint8_t IMU_Attitude_UpdateCalibration(const float gyro[3],
                                              const float accel[3],
                                              float temperature_c)
{
    float gyro_average[3];
    float accel_average[3];
    float temperature_average;
    unsigned int index;

    if (!IMU_Attitude_CalibrationSampleIsStationary(gyro, accel))
    {
        IMU_Attitude_ResetCalibration();
        return IMU_ATTITUDE_NOT_READY;
    }

    for (index = 0U; index < 3U; index++)
    {
        IMU_Attitude_CalibrationGyroSum[index] += gyro[index];
        IMU_Attitude_CalibrationAccelSum[index] += accel[index];
    }
    IMU_Attitude_CalibrationTemperatureSum += temperature_c;
    IMU_Attitude_CalibrationAcceptedSamples++;

    if (IMU_Attitude_CalibrationAcceptedSamples < IMU_CALIBRATION_SAMPLE_COUNT)
    {
        return IMU_ATTITUDE_NOT_READY;
    }

    for (index = 0U; index < 3U; index++)
    {
        gyro_average[index] =
            IMU_Attitude_CalibrationGyroSum[index] / (float)IMU_CALIBRATION_SAMPLE_COUNT;
        accel_average[index] =
            IMU_Attitude_CalibrationAccelSum[index] / (float)IMU_CALIBRATION_SAMPLE_COUNT;
    }
    temperature_average =
        IMU_Attitude_CalibrationTemperatureSum / (float)IMU_CALIBRATION_SAMPLE_COUNT;

    if (!IMU_Attitude_FilterInit(&IMU_Attitude_Filter,
                                 gyro_average,
                                 accel_average,
                                 temperature_average))
    {
        IMU_Attitude_ResetCalibration();
        return IMU_ATTITUDE_CALIBRATION_ERROR;
    }

    return IMU_ATTITUDE_OK;
}

uint8_t IMU_Attitude_Init(void)
{
    uint8_t sensor_error;

    IMU_Attitude_Initialized = false;
    memset(&IMU_Attitude_Filter, 0, sizeof(IMU_Attitude_Filter));
    IMU_Attitude_ResetCalibration();
    IMU_Attitude_DWTInit();

    sensor_error = BMI088_Init();
    if (sensor_error != BMI088_OK)
    {
        return sensor_error;
    }

    IMU_Attitude_LastCycle = DWT->CYCCNT;
    IMU_Attitude_Initialized = true;
    return IMU_ATTITUDE_OK;
}

uint8_t IMU_Attitude_Update(void)
{
    float gyro[3];
    float accel[3];
    float temperature_c;
    float dt;
    uint32_t current_cycle;
    uint32_t elapsed_cycles;
    uint32_t update_period_cycles;
    uint8_t sensor_error;

    if (!IMU_Attitude_Initialized)
    {
        return IMU_ATTITUDE_NOT_INITIALIZED;
    }

    current_cycle = DWT->CYCCNT;
    elapsed_cycles = current_cycle - IMU_Attitude_LastCycle;
    update_period_cycles = SystemCoreClock / IMU_UPDATE_FREQUENCY_HZ;
    if (elapsed_cycles < update_period_cycles)
    {
        return IMU_ATTITUDE_NOT_READY;
    }

    IMU_Attitude_LastCycle = current_cycle;
    dt = (float)elapsed_cycles / (float)SystemCoreClock;

    sensor_error = BMI088_Read(gyro, accel, &temperature_c);
    if (sensor_error != BMI088_OK)
    {
        IMU_Attitude_Filter.output.read_error_count++;
        IMU_Attitude_Filter.output.last_sensor_error = sensor_error;
        return IMU_ATTITUDE_SENSOR_ERROR;
    }

    IMU_Attitude_Filter.output.last_sensor_error = BMI088_OK;
    if (!IMU_Attitude_Filter.output.calibrated)
    {
        return IMU_Attitude_UpdateCalibration(gyro, accel, temperature_c);
    }

    if (!IMU_Attitude_FilterUpdate(&IMU_Attitude_Filter,
                                   gyro,
                                   accel,
                                   temperature_c,
                                   dt))
    {
        return IMU_ATTITUDE_TIMING_ERROR;
    }

    IMU_Attitude_Filter.output.last_sensor_error = BMI088_OK;
    return IMU_ATTITUDE_OK;
}

const imu_attitude_t *IMU_Attitude_Get(void)
{
    return &IMU_Attitude_Filter.output;
}

void IMU_Attitude_ResetYaw(void)
{
    if (IMU_Attitude_Initialized && IMU_Attitude_Filter.output.calibrated)
    {
        IMU_Attitude_FilterResetYaw(&IMU_Attitude_Filter);
    }
}
