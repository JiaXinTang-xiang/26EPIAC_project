#include "station_motion.h"
#include <math.h>
#include <string.h>

/* 仅在真正到站时保存基准，不让精调后的停车点覆盖它。 */
void StationMotion_SaveAnchor(StationMotion *motion, float x_mm, float y_mm,
                              float heading_deg)
{
    memset(motion, 0, sizeof(*motion));
    motion->anchor_x_mm = x_mm;
    motion->anchor_y_mm = y_mm;
    motion->heading_deg = heading_deg;
    motion->valid = 1U;
}

/* 前后/左右小步和返回共用一段直线规划，航向保持由调用者负责。 */
static void StationMotion_BeginTarget(StationMotion *motion, float x_mm, float y_mm,
                                      float target_x_mm, float target_y_mm,
                                      float max_rpm, uint32_t now_ms)
{
    float dx = target_x_mm - x_mm;
    float dy = target_y_mm - y_mm;
    float distance_mm = sqrtf(dx * dx + dy * dy);
    motion->target_x_mm = target_x_mm;
    motion->target_y_mm = target_y_mm;
    motion->max_rpm = max_rpm;
    motion->constant_speed = 0U;
    motion->direction_x = 0.0f;
    motion->direction_y = 0.0f;
    if (distance_mm > 0.0f)
    {
        motion->direction_x = dx / distance_mm;
        motion->direction_y = dy / distance_mm;
    }
    TrapezoidProfile_Reset(&motion->profile, now_ms);
}

/* 把相对车体的小步转换成地图目标，地图目标表保持不变。 */
void StationMotion_BeginMove(StationMotion *motion, float x_mm, float y_mm,
                             float forward_mm, float left_mm, float max_rpm,
                             uint32_t now_ms)
{
    float radians = motion->heading_deg * 0.01745329252f;
    float target_x = x_mm - sinf(radians) * forward_mm - cosf(radians) * left_mm;
    float target_y = y_mm + cosf(radians) * forward_mm - sinf(radians) * left_mm;
    StationMotion_BeginTarget(motion, x_mm, y_mm, target_x, target_y, max_rpm, now_ms);
}

/* 直接回最初保存的坐标，不按历次命令距离倒放，不累加新的基准偏移。 */
void StationMotion_BeginReturn(StationMotion *motion, float x_mm, float y_mm,
                               float max_rpm, uint32_t now_ms)
{
    StationMotion_BeginTarget(motion, x_mm, y_mm, motion->anchor_x_mm,
                              motion->anchor_y_mm, max_rpm, now_ms);
}

/* 搜索始终受同一个到站基准约束，视觉误识别后续搜也不重复增加左移额度。 */
void StationMotion_BeginSearchLeft(StationMotion *motion, float x_mm, float y_mm,
                                   float max_left_mm, float max_rpm, uint32_t now_ms)
{
    float radians = motion->heading_deg * 0.01745329252f;
    float left_x = -cosf(radians);
    float left_y = -sinf(radians);
    float used_left_mm = (x_mm - motion->anchor_x_mm) * left_x +
                         (y_mm - motion->anchor_y_mm) * left_y;
    float remaining_mm = max_left_mm - used_left_mm;
    if (remaining_mm < 0.0f)
        remaining_mm = 0.0f;
    StationMotion_BeginTarget(motion, x_mm, y_mm,
                              x_mm + left_x * remaining_mm,
                              y_mm + left_y * remaining_mm, max_rpm, now_ms);
    motion->constant_speed = 1U;
}

/* 只计算本周期的前后和横向速度，电机控制权始终留在Runmap任务。 */
StationMotionOutput StationMotion_Update(StationMotion *motion,
                                         const TrapezoidProfileConfig *config,
                                         float x_mm, float y_mm, float wheel_mm,
                                         uint32_t now_ms)
{
    StationMotionOutput output = {0};
    float radians = motion->heading_deg * 0.01745329252f;
    /* 直接投影目标差，避免长度减去投影长度的舍入残差阻止恰好到点时结束。 */
    float remaining_mm = (motion->target_x_mm - x_mm) * motion->direction_x +
                         (motion->target_y_mm - y_mm) * motion->direction_y;
    float speed_rpm;

    if (remaining_mm <= 0.0f)
        return output;

    if (motion->constant_speed)
        speed_rpm = motion->max_rpm;
    else
        speed_rpm = TrapezoidProfile_Update(&motion->profile, config, remaining_mm,
                                           motion->max_rpm, wheel_mm, now_ms);
    output.forward_rpm = speed_rpm * (-sinf(radians) * motion->direction_x +
                                      cosf(radians) * motion->direction_y);
    output.left_rpm = speed_rpm * (-cosf(radians) * motion->direction_x -
                                   sinf(radians) * motion->direction_y);
    output.moving = 1U;
    return output;
}
