#include "chassis_odometry.h"
#include <limits.h>
#include <math.h>
#include <string.h>

float ChassisOdometry_Wrap(float degrees)
{
    while (degrees > 180.0f) degrees -= 360.0f;
    while (degrees < -180.0f) degrees += 360.0f;
    return degrees;
}

/* 使用本次发车或外部校正建立的航向基准。 */
float ChassisOdometry_MapHeading(const ChassisOdometry *odom, float imu_yaw_deg)
{
    return ChassisOdometry_Wrap(odom->start_heading_deg +
                              ChassisOdometry_Wrap(imu_yaw_deg - odom->start_imu_deg));
}

/* 将地图绝对目标换算为角度环使用的JY62目标。 */
float ChassisOdometry_ImuTarget(const ChassisOdometry *odom, float map_heading_deg)
{
    return ChassisOdometry_Wrap(odom->start_imu_deg +
                              ChassisOdometry_Wrap(map_heading_deg - odom->start_heading_deg));
}

/* 复用同一角度约定，使平移方向保持在地图中定义的方向。 */
void ChassisOdometry_ToBody(float planned_heading_deg, float actual_heading_deg,
                           float *forward, float *left)
{
    float radians = ChassisOdometry_Wrap(planned_heading_deg - actual_heading_deg) *
                    (3.1415926536f / 180.0f);
    float cosine = cosf(radians), sine = sinf(radians);
    float body_forward = cosine * *forward - sine * *left;
    *left = sine * *forward + cosine * *left;
    *forward = body_forward;
}

void ChassisOdometry_Reset(ChassisOdometry *odom, float x_mm, float y_mm,
                           float map_heading_deg, float imu_yaw_deg,
                           const int32_t position[4])
{
    odom->x_mm = x_mm;
    odom->y_mm = y_mm;
    odom->heading_deg = ChassisOdometry_Wrap(map_heading_deg);
    odom->start_heading_deg = odom->heading_deg;
    odom->start_imu_deg = imu_yaw_deg;
    memcpy(odom->last_position, position, sizeof(odom->last_position));
    odom->valid = 1U;
}

/* 电机计数为有符号32位；用64位差值处理驱动器计数回绕。 */
static int64_t CountDelta(int32_t now, int32_t before)
{
    int64_t delta = (int64_t)now - before;
    if (delta > INT32_MAX) delta -= 4294967296LL;
    else if (delta < INT32_MIN) delta += 4294967296LL;
    return delta;
}

void ChassisOdometry_Update(ChassisOdometry *odom, const int32_t position[4],
                            float imu_yaw_deg, float wheel_diameter_mm,
                            float counts_per_turn)
{
    float wheel[4], forward_mm, left_mm, heading, midpoint, radians, mm_per_count;
    uint8_t i;
    if (!odom->valid || wheel_diameter_mm <= 0.0f || counts_per_turn <= 0.0f) return;
    mm_per_count = 3.1415926536f * wheel_diameter_mm / counts_per_turn;
    for (i = 0U; i < 4U; ++i)
    {
        wheel[i] = (float)CountDelta(position[i], odom->last_position[i]) * mm_per_count;
        odom->last_position[i] = position[i];
    }
    /* 归一化：q1=-d1、q2=-d2、q3=d3、q4=d4；前进F、左移S。 */
    wheel[0] = -wheel[0]; wheel[1] = -wheel[1];
    forward_mm = (wheel[0] + wheel[1] + wheel[2] + wheel[3]) * 0.25f;
    left_mm = (wheel[0] - wheel[1] + wheel[2] - wheel[3]) * 0.25f;
    heading = ChassisOdometry_MapHeading(odom, imu_yaw_deg);
    /* 同一批四轮并非瞬时采样；用前后航向的中点近似这一批内的运动方向。 */
    midpoint = ChassisOdometry_Wrap(odom->heading_deg +
                                    0.5f * ChassisOdometry_Wrap(heading - odom->heading_deg));
    radians = midpoint * (3.1415926536f / 180.0f);
    odom->x_mm -= sinf(radians) * forward_mm + cosf(radians) * left_mm;
    odom->y_mm += cosf(radians) * forward_mm - sinf(radians) * left_mm;
    odom->heading_deg = heading;
}

void ChassisOdometry_TargetError(const ChassisOdometry *odom, float target_x_mm,
                                 float target_y_mm, float planned_heading_deg,
                                 float *forward_mm, float *left_mm)
{
    float radians = planned_heading_deg * (3.1415926536f / 180.0f);
    float dx = target_x_mm - odom->x_mm, dy = target_y_mm - odom->y_mm;
    *forward_mm = -sinf(radians) * dx + cosf(radians) * dy;
    *left_mm = -cosf(radians) * dx - sinf(radians) * dy;
}
