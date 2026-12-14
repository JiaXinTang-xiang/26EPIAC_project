#include "field_trajectory_tracker.h"

#include "Chassis_control.h"
#include "localization.h"
#include "mission_trajectory.h"
#include "navigation_config.h"
#include "stm32h7xx_hal.h"

#include <math.h>
#include <stddef.h>

static bool tracker_active;
static bool tracker_have_previous;
static MissionTrajectory_Sample_t tracker_previous;
static MissionTrajectory_Sample_t tracker_current;
static uint16_t tracker_session_id;
static uint32_t tracker_last_command_tick;

static float Tracker_Clamp(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static float Tracker_AngleErrorDeg(float target_deg, float current_deg)
{
    float error = target_deg - current_deg;
    while (error > 180.0f) error -= 360.0f;
    while (error <= -180.0f) error += 360.0f;
    return error;
}

static MissionTrajectory_Sample_t Tracker_Interpolate(
    const MissionTrajectory_Status_t *status, uint32_t now_tick)
{
    MissionTrajectory_Sample_t result = tracker_current;
    uint32_t elapsed_ms = (uint32_t)(now_tick - status->start_tick);
    float ratio = 1.0f;

    if (tracker_have_previous &&
        (tracker_current.t_ms > tracker_previous.t_ms) &&
        (elapsed_ms >= tracker_previous.t_ms) &&
        (elapsed_ms < tracker_current.t_ms))
    {
        ratio = (float)(elapsed_ms - tracker_previous.t_ms) /
                (float)(tracker_current.t_ms - tracker_previous.t_ms);
        result.t_ms = elapsed_ms;
        result.x_mm = tracker_previous.x_mm +
            ratio * (tracker_current.x_mm - tracker_previous.x_mm);
        result.y_mm = tracker_previous.y_mm +
            ratio * (tracker_current.y_mm - tracker_previous.y_mm);
        result.yaw_cdeg = tracker_previous.yaw_cdeg + (int32_t)(ratio *
            (float)(tracker_current.yaw_cdeg - tracker_previous.yaw_cdeg));
        result.vx_mm_s = tracker_previous.vx_mm_s + (int32_t)(ratio *
            (float)(tracker_current.vx_mm_s - tracker_previous.vx_mm_s));
        result.vy_mm_s = tracker_previous.vy_mm_s + (int32_t)(ratio *
            (float)(tracker_current.vy_mm_s - tracker_previous.vy_mm_s));
        result.vw_mrad_s = tracker_previous.vw_mrad_s + (int32_t)(ratio *
            (float)(tracker_current.vw_mrad_s - tracker_previous.vw_mrad_s));
    }
    return result;
}

void FieldTrajectoryTracker_Init(void)
{
    tracker_active = false;
    tracker_have_previous = false;
    tracker_session_id = 0U;
    tracker_last_command_tick = 0U;
    tracker_previous = (MissionTrajectory_Sample_t){0};
    tracker_current = (MissionTrajectory_Sample_t){0};
}

FieldTrajectoryTrackerResult_t FieldTrajectoryTracker_Process(void)
{
    MissionTrajectory_Status_t status = {0};
    MissionTrajectory_ConsumeResult_t consume_result;
    MissionTrajectory_Sample_t next_sample;
    field_pose_t pose;
    MissionTrajectory_Sample_t target;
    uint32_t now;
    float yaw_rad;
    float error_x_body;
    float error_y_body;
    float error_yaw_deg;
    float vx_mm_s;
    float vy_mm_s;
    float vw_mrad_s;

    if (FIELD_NAV_TEB_STREAM_ENABLE == 0U ||
        !MissionTrajectory_GetStatus(&status))
    {
        return FIELD_TRAJECTORY_TRACKER_IDLE;
    }
    if (status.state == MISSION_TRAJECTORY_STATE_FAULT)
    {
        (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
        return FIELD_TRAJECTORY_TRACKER_FAULT;
    }
    if (status.state == MISSION_TRAJECTORY_STATE_DONE)
    {
        (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
        tracker_active = false;
        return FIELD_TRAJECTORY_TRACKER_DONE;
    }
    if (status.state != MISSION_TRAJECTORY_STATE_ACTIVE)
    {
        return tracker_active ? FIELD_TRAJECTORY_TRACKER_HANDLED
                              : FIELD_TRAJECTORY_TRACKER_IDLE;
    }

    now = HAL_GetTick();
    if (!tracker_active || tracker_session_id != status.session_id)
    {
        tracker_active = true;
        tracker_have_previous = false;
        tracker_session_id = status.session_id;
        tracker_last_command_tick = now;
    }

    /* Consume all samples that are due.  The final pair is interpolated below,
     * so a 20 ms control tick can still follow a slower streamed trajectory. */
    do
    {
        consume_result = MissionTrajectory_Consume(now, &next_sample);
        if (consume_result == MISSION_TRAJECTORY_CONSUME_READY)
        {
            if (tracker_have_previous)
            {
                tracker_previous = tracker_current;
            }
            tracker_current = next_sample;
            tracker_have_previous = true;
        }
    } while (consume_result == MISSION_TRAJECTORY_CONSUME_READY);

    if (consume_result == MISSION_TRAJECTORY_CONSUME_FAULT)
    {
        (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
        return FIELD_TRAJECTORY_TRACKER_FAULT;
    }
    if (!tracker_have_previous)
    {
        (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
        return FIELD_TRAJECTORY_TRACKER_HANDLED;
    }
    if (!Localization_Get_Pose(&pose) || !pose.valid ||
        (uint32_t)(now - pose.update_tick) > FIELD_NAV_POSE_MAX_AGE_MS)
    {
        (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
        return FIELD_TRAJECTORY_TRACKER_FAULT;
    }

    target = Tracker_Interpolate(&status, now);
    yaw_rad = pose.yaw_deg * 3.14159265358979323846f / 180.0f;
    error_x_body = cosf(yaw_rad) * (target.x_mm - pose.x_mm) +
                   sinf(yaw_rad) * (target.y_mm - pose.y_mm);
    error_y_body = -sinf(yaw_rad) * (target.x_mm - pose.x_mm) +
                   cosf(yaw_rad) * (target.y_mm - pose.y_mm);
    vx_mm_s = cosf(yaw_rad) * (float)target.vx_mm_s +
              sinf(yaw_rad) * (float)target.vy_mm_s +
              FIELD_NAV_TEB_TRACK_POSITION_KP * error_x_body;
    vy_mm_s = -sinf(yaw_rad) * (float)target.vx_mm_s +
              cosf(yaw_rad) * (float)target.vy_mm_s +
              FIELD_NAV_TEB_TRACK_POSITION_KP * error_y_body;
    error_yaw_deg = Tracker_AngleErrorDeg((float)target.yaw_cdeg / 100.0f,
                                          pose.yaw_deg);
    vw_mrad_s = (float)target.vw_mrad_s +
                FIELD_NAV_TEB_TRACK_YAW_KP * error_yaw_deg -
                FIELD_NAV_TEB_TRACK_YAW_KD * pose.yaw_rate_deg_s;
    vx_mm_s = Tracker_Clamp(vx_mm_s, FIELD_NAV_TEB_MAX_LINEAR_MM_S);
    vy_mm_s = Tracker_Clamp(vy_mm_s, FIELD_NAV_TEB_MAX_LINEAR_MM_S);
    vw_mrad_s = Tracker_Clamp(vw_mrad_s, FIELD_NAV_TEB_MAX_YAW_MRAD_S);
    if (!Chassis_Vel_Move(vx_mm_s, vy_mm_s, vw_mrad_s))
    {
        return FIELD_TRAJECTORY_TRACKER_FAULT;
    }
    tracker_last_command_tick = now;
    return FIELD_TRAJECTORY_TRACKER_HANDLED;
}
