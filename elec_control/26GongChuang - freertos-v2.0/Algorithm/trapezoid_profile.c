/**
 * @file trapezoid_profile.c
 * @brief 从Runmap提取原速度规划公式；算法行为与原实现保持一致。
 */
#include "trapezoid_profile.h"
#include <math.h>

/* 只重置本规划器的速度与计时，不控制硬件。 */
void TrapezoidProfile_Reset(TrapezoidProfile *profile, uint32_t now_ms)
{
    profile->speed_mm_s = 0.0f;
    profile->last_tick_ms = now_ms;
}

/* 剩余距离预留 v*t 的响应距离和 v²/(2*d) 的制动距离，再限制本次速度变化。
 * 剩余距离来自反馈；长段有匀速段，短段自动形成三角主曲线，末端低速收尾。
 */
float TrapezoidProfile_Update(TrapezoidProfile *profile, const TrapezoidProfileConfig *config,
                              float remaining_mm, float max_rpm,
                              float wheel_diameter_mm, uint32_t now_ms)
{
    float dt = (float)(uint32_t)(now_ms - profile->last_tick_ms) * 0.001f;
    float mm_s_per_rpm = 3.1415926536f * wheel_diameter_mm / 60.0f;
    float maximum = max_rpm * mm_s_per_rpm;
    float creep = config->approach_rpm * mm_s_per_rpm;
    float brake_distance = remaining_mm - config->arrival_mm;
    float response = config->decel_mm_s2 * config->brake_delay_s;
    float target, change;
    profile->last_tick_ms = now_ms;
    /* 调度偶有延后时不一次跳大速度；保留原50ms斜率步长，不限制总运动时长。 */
    if (dt > 0.05f) dt = 0.05f;
    if (brake_distance < 0.0f) brake_distance = 0.0f;
    target = sqrtf(response * response + 2.0f * config->decel_mm_s2 * brake_distance) - response;
    if (target > maximum) target = maximum;
    if (creep > maximum) creep = maximum;
    if (target < creep) target = creep;
    if (profile->speed_mm_s < target)
    {
        change = config->accel_mm_s2 * dt;
        profile->speed_mm_s += change;
        if (profile->speed_mm_s > target) profile->speed_mm_s = target;
    }
    else
    {
        change = config->decel_mm_s2 * dt;
        profile->speed_mm_s -= change;
        if (profile->speed_mm_s < target) profile->speed_mm_s = target;
    }
    return profile->speed_mm_s / mm_s_per_rpm;
}
