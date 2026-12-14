/*============================== 区域共用安全与视觉：时间、照明、航向、对中和故障 ==============================*/
#include "mission_area_internal.h"
#include "Chassis_control.h"
#include "Command_control.h"
#include "Command_Pro.h"
#include "localization.h"
#include <math.h>
#include <stdio.h>

/** 打开区域作业照明，具体电平由舵机/照明模块维护。 */
void MissionAreaAction_LightOn(void)
{
    Light_On();
}

/** 关闭区域作业照明，故障、取消和正常离开均需调用。 */
void MissionAreaAction_LightOff(void)
{
    Light_Close();
}

/** 比较等待截止时刻，使用有符号差值兼容毫秒计数回绕。 */
bool MissionAreaAction_TimeReached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

/** 进入圆环区域时记录实测航向；无有效定位时拒绝启动。 */
bool MissionAreaAction_LockHeading(MissionAreaContext_t *ctx)
{
    field_pose_t pose;

    if (!Localization_Get_Pose(&pose) || !pose.valid)
    {
        return false;
    }
    ctx->heading_lock_yaw_deg = pose.yaw_deg;
    ctx->heading_lock_valid = true;
    return true;
}

/** 计算非分阶段视觉对中的航向修正，限制单次修正幅度。 */
static float MissionAreaAction_GetYawCorrection(MissionAreaContext_t *ctx)
{
    field_pose_t pose;
    float error_deg;
    float correction_deg;

    if (!ctx->heading_lock_valid ||
        !Localization_Get_Pose(&pose) || !pose.valid)
    {
        return 0.0f;
    }

    error_deg = ctx->heading_lock_yaw_deg - pose.yaw_deg;
    while (error_deg > 180.0f)
    {
        error_deg -= 360.0f;
    }
    while (error_deg <= -180.0f)
    {
        error_deg += 360.0f;
    }
    if (fabsf(error_deg) <= MISSION_RING_YAW_LOCK_TOLERANCE_DEG)
    {
        return 0.0f;
    }

    correction_deg = error_deg * MISSION_RING_YAW_CORRECTION_KP;
    if (correction_deg > MISSION_RING_YAW_CORRECTION_MAX_DEG)
    {
        correction_deg = MISSION_RING_YAW_CORRECTION_MAX_DEG;
    }
    else if (correction_deg < -MISSION_RING_YAW_CORRECTION_MAX_DEG)
    {
        correction_deg = -MISSION_RING_YAW_CORRECTION_MAX_DEG;
    }
    return correction_deg;
}

/** 检查锁定航向误差；定位失效时不能判定为对齐。 */
static bool MissionAreaAction_HeadingAligned(MissionAreaContext_t *ctx)
{
    field_pose_t pose;
    float error_deg;

    if (!ctx->heading_lock_valid)
    {
        return true;
    }
    if (!Localization_Get_Pose(&pose) || !pose.valid)
    {
        return false;
    }

    error_deg = ctx->heading_lock_yaw_deg - pose.yaw_deg;
    while (error_deg > 180.0f)
    {
        error_deg -= 360.0f;
    }
    while (error_deg <= -180.0f)
    {
        error_deg += 360.0f;
    }
    return fabsf(error_deg) <= MISSION_RING_YAW_LOCK_TOLERANCE_DEG;
}

/** 统一故障收尾：停止机械、冻结后台斜坡、退出视觉并停车。 */
void MissionAreaAction_Fault(MissionAreaContext_t *ctx)
{
    MissionAreaAction_RecordFault(ctx, 1U);
    printf("[AREA FAULT] tick=%lu phase=%u status=%u target=%u "
           "mechanical_busy=%u mechanical_result=%u\r\n",
           (unsigned long)HAL_GetTick(), (unsigned)ctx->phase,
           (unsigned)ctx->status, (unsigned)ctx->target_index,
           Command_Pro_Is_Busy() ? 1U : 0U,
           (unsigned)Command_Pro_Get_Result());
    if (ctx->raw_session != 0U &&
        ctx->phase == MISSION_AREA_ACTION_PHASE_RAW_WAIT_GRAB)
    {
        (void)Camera_Revice_SendPickItemResult(ctx->raw_session,
                                             ctx->target_index, 1U);
    }
    ctx->raw_final_cleanup = false;
    ctx->raw_feedback_hold = false;
    ctx->qr_preparing = false;
    ctx->qr_posture_ready = false;
    ctx->chassis_control_granted = false;
    bool stop_sent = Command_Pro_Cancel();

    MissionAreaAction_LightOff();
    Command_Control_Stop_Dm_Ramp();
    (void)Camera_Revice_SendSetMode(0U);
    Camera_Revice_EndPickBatch();
    ctx->raw_session = 0U;
    bool chassis_stopped = Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
    stop_sent = stop_sent && chassis_stopped;
    ctx->status = stop_sent
        ? MISSION_AREA_ACTION_STATUS_FAULT
        : MISSION_AREA_ACTION_STATUS_STOP_FAILED;
    ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
    ctx->ring_action = MISSION_AREA_ACTION_NONE;
    ctx->heading_lock_valid = false;
    ctx->position_retry_sent = false;
}

/** 把相机误差转换为车身前/左方向位移，并保持进入时航向。 */
bool MissionAreaAction_ApplyPosition(MissionAreaContext_t *ctx,
                                     const Camera_Revice_Position_t *position)
{
    if ((ctx == NULL) || !ctx->chassis_control_granted)
    {
        return true;
    }
    if ((position == NULL) || !position->valid)
    {
        return Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
    }
    return Chassis_Visual_Pos_Move_Keep_Yaw(
        (float)position->y_error_mm,
        -(float)position->x_error_mm,
        MissionAreaAction_GetYawCorrection(ctx));
}

/** 消费圆环视觉对中；分阶段模式使用配对速度，失效即停车。 */
bool MissionAreaAction_RingPositionAligned(MissionAreaContext_t *ctx,
                                           const Camera_Revice_Position_t *position,
                                           bool storage)
{
    bool camera_aligned;
    bool within_visual_stop_deadband;

    /* 路线到达视觉动作点前，固定导航仍拥有底盘；此时只缓存/等待视觉帧，
     * 不能下发停止或视觉速度覆盖路线控制。 */
    if ((ctx == NULL) || !ctx->chassis_control_granted)
    {
        return false;
    }
    if ((position == NULL) || !position->valid ||
        Camera_Revice_PositionTimedOut(MISSION_RAW_POSITION_TIMEOUT_MS))
    {
        (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
        return false;
    }
    if (position->flags & CAMERA_REVICE_RING_FLAG_STAGED)
    {
        Camera_Revice_Speed_t speed;
        camera_aligned =
            (position->flags & (storage ? MISSION_STORAGE_RING_FLAG_ALIGNED
                                           : MISSION_ROUGH_RING_FLAG_ALIGNED)) != 0U;

        /* 最终对中帧本身就要求停车，允许直接转入放置。
         * 只有仍在视觉移动时才要求配对速度帧，避免旧速度缓存阻塞放置。 */
        if (camera_aligned)
        {
            (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
            return position->confidence >= 80U;
        }
        if (!Camera_Revice_GetRingSpeed(position, &speed))
        {
            (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
            return false;
        }
        /* 分阶段对中由视觉控制航向；不能用入区 IMU 航向把底盘拉回。 */
        if (!Chassis_Vel_Move((float)speed.vx_mm_s, (float)speed.vy_mm_s,
                              (float)speed.vw_mrad_s))
        {
            (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
            return false;
        }
        return (position->flags & (storage ? MISSION_STORAGE_RING_FLAG_ALIGNED
                                           : MISSION_ROUGH_RING_FLAG_ALIGNED)) != 0U;
    }
    if (!MissionAreaAction_ApplyPosition(ctx, position))
    {
        (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
        return false;
    }
    camera_aligned = (position->flags & (storage ? MISSION_STORAGE_RING_FLAG_ALIGNED
                                                 : MISSION_ROUGH_RING_FLAG_ALIGNED)) != 0U;
    /* 这里与底盘采用相同的物理误差容差，避免小幅残余误差
     * 造成相机与下位机按不同条件相互等待。容差取统一配置。 */
    within_visual_stop_deadband =
        (fabsf((float)position->x_error_mm) <=
             MISSION_RING_ALIGNMENT_TOLERANCE_MM) &&
        (fabsf((float)position->y_error_mm) <=
             MISSION_RING_ALIGNMENT_TOLERANCE_MM);
    return (camera_aligned || within_visual_stop_deadband) &&
           MissionAreaAction_HeadingAligned(ctx);
}

/** 粗加工首个圆环 2 对中成功后重建世界坐标基准，失败时禁止继续机械动作。 */
bool MissionAreaAction_RebaseRoughAnchor(MissionAreaContext_t *ctx)
{
    (void)ctx;
    return Localization_Rebase_Pose(MISSION_ROUGH_RING2_REBASE_X_MM,
                                    MISSION_ROUGH_RING2_REBASE_Y_MM,
                                    MISSION_ROUGH_RING2_REBASE_YAW_DEG);
}

/** 暂存区首次圆环 2 对中成功后重建世界坐标基准，消除跨区里程计累计漂移。 */
bool MissionAreaAction_RebaseStorageAnchor(MissionAreaContext_t *ctx)
{
    (void)ctx;
    return Localization_Rebase_Pose(MISSION_STORAGE_RING2_REBASE_X_MM,
                                     MISSION_STORAGE_RING2_REBASE_Y_MM,
                                     MISSION_STORAGE_RING2_REBASE_YAW_DEG);
}
