/*============================== 原料区域：批次握手、视觉对中、连续抓取与并行收尾 ==============================*/
#include "mission_area_internal.h"
#include "Chassis_control.h"
#include "Command_control.h"
#include "Command_Pro.h"
#include "Arm_control.h"
#include "Steer_control.h"
#include <stdio.h>
#include "localization.h"
#include "mission_raw_guard.h"

static bool MissionAreaRaw_ChassisMove(MissionAreaContext_t *ctx,
                                       float vx_mm_s,
                                       float vy_mm_s,
                                       float vw_mrad_s)
{
    if ((ctx == NULL) || !ctx->chassis_control_granted)
    {
        return true;
    }
    return Chassis_Vel_Move(vx_mm_s, vy_mm_s, vw_mrad_s);
}

static bool MissionAreaRaw_Stop(MissionAreaContext_t *ctx);

/* 新鲜度决定能否运动，恢复预算决定何时结束会话；二者不能混成一次故障。 */
typedef enum
{
    RAW_POSE_OK = 0U,
    RAW_POSE_INVALID,
    RAW_POSE_STALE,
    RAW_WHEEL_INVALID,
    RAW_WHEEL_STALE,
    RAW_POSE_NONFINITE,
    RAW_POSE_OUTSIDE
} MissionRawPoseReason_t;

/* 定位不新鲜时禁止继续执行旧视觉误差；距离字段尚非测距输入。 */
static const uint8_t raw_motor_ids[4] =
{
    CHASSIS_MOTOR_FL_ID, CHASSIS_MOTOR_FR_ID,
    CHASSIS_MOTOR_BL_ID, CHASSIS_MOTOR_BR_ID
};

static MissionRawPoseReason_t MissionAreaRaw_ReadPose(field_pose_t *pose)
{
    *pose = (field_pose_t){0};
    bool available = Localization_Get_Pose(pose);
    uint32_t now = HAL_GetTick();
    Emm_Motor_Feedback_t feedback;
    if (!isfinite(pose->x_mm) || !isfinite(pose->y_mm) || !isfinite(pose->yaw_deg))
        return RAW_POSE_NONFINITE;
    if (!available || !pose->valid || !pose->motor_feedback_valid || !pose->hwt101_valid)
        return RAW_POSE_INVALID;
    if (!MissionRawGuard_PoseFresh(now, pose->update_tick, true)) return RAW_POSE_STALE;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        if (!Emm_Transport_Get_Feedback(raw_motor_ids[i], &feedback) || !feedback.valid)
            return RAW_WHEEL_INVALID;
        if (!MissionRawGuard_PoseFresh(now, feedback.update_tick, true)) return RAW_WHEEL_STALE;
    }
    return RAW_POSE_OK;
}

static bool MissionAreaRaw_GetPose(field_pose_t *pose)
{
    return MissionAreaRaw_ReadPose(pose) == RAW_POSE_OK;
}

bool MissionAreaRaw_Anchor(MissionAreaContext_t *ctx)
{
    field_pose_t pose;
    if (ctx->raw_anchor_valid) return true;
    if (!MissionAreaRaw_GetPose(&pose)) return false;
    ctx->raw_anchor_x_mm = pose.x_mm;
    ctx->raw_anchor_y_mm = pose.y_mm;
    ctx->raw_anchor_valid = true;
    ctx->heading_lock_yaw_deg = pose.yaw_deg;
    ctx->heading_lock_valid = true;
    return true;
}

static void MissionAreaRaw_LogPose(MissionAreaContext_t *ctx,
                                   const field_pose_t *pose,
                                   MissionRawPoseReason_t reason,
                                   const char *event)
{
    uint32_t now = HAL_GetTick();
    uint32_t ages[4];
    static const char *const reasons[] = {
        "ok", "pose_invalid", "pose_stale", "wheel_invalid", "wheel_stale",
        "pose_nonfinite", "outside"
    };
    for (unsigned i = 0U; i < 4U; ++i)
    {
        Emm_Motor_Feedback_t feedback;
        ages[i] = Emm_Transport_Get_Feedback(raw_motor_ids[i], &feedback) && feedback.valid
            ? (uint32_t)(now-feedback.update_tick) : UINT32_MAX;
    }
    printf("[RAW GUARD] tick=%lu event=%s reason=%s batch=%u index=%u "
           "pose_age=%lu flags=%u%u%u wheel_age=%lu,%lu,%lu,%lu "
           "delta=(%.1f,%.1f) hold_ms=%lu\r\n",
           (unsigned long)now, event, reasons[reason],
           (unsigned)ctx->raw_batch, (unsigned)ctx->target_index,
           (unsigned long)(now-pose->update_tick), (unsigned)pose->valid,
           (unsigned)pose->motor_feedback_valid, (unsigned)pose->hwt101_valid,
           (unsigned long)ages[0], (unsigned long)ages[1],
           (unsigned long)ages[2], (unsigned long)ages[3],
           (double)(pose->x_mm-ctx->raw_anchor_x_mm),
           (double)(pose->y_mm-ctx->raw_anchor_y_mm),
           ctx->raw_feedback_hold ? (unsigned long)(now-ctx->raw_feedback_hold_tick) : 0UL);
    ctx->raw_guard_log_tick = HAL_GetTick();
}

/* 短暂定位/轮反馈失效只停车并保留相机、补光和批次；
 * 恢复后重新通过原几何门槛，绝不使用过期位姿继续追物。 */
static bool MissionAreaRaw_CheckPose(MissionAreaContext_t *ctx, field_pose_t *pose)
{
    MissionRawPoseReason_t reason = MissionAreaRaw_ReadPose(pose);
    uint32_t now = HAL_GetTick();
    if (reason == RAW_POSE_OK)
    {
        if (!ctx->raw_anchor_valid)
        {
            ctx->raw_anchor_x_mm = pose->x_mm;
            ctx->raw_anchor_y_mm = pose->y_mm;
            ctx->raw_anchor_valid = true;
            ctx->heading_lock_yaw_deg = pose->yaw_deg;
            ctx->heading_lock_valid = true;
        }
        if (!MissionRawGuard_Inside(pose->x_mm-ctx->raw_anchor_x_mm,
                pose->y_mm-ctx->raw_anchor_y_mm, MISSION_RAW_MOTION_RESERVE_MM))
            reason = RAW_POSE_OUTSIDE;
    }
    if (reason == RAW_POSE_OK)
    {
        if (ctx->raw_feedback_hold)
            MissionAreaRaw_LogPose(ctx, pose, reason, "feedback_resumed");
        ctx->raw_feedback_hold = false;
        return true;
    }
    if (reason == RAW_POSE_NONFINITE || reason == RAW_POSE_OUTSIDE)
    {
        MissionAreaRaw_LogPose(ctx, pose, reason, "unsafe_pose");
        MissionAreaAction_Fault(ctx);
        return false;
    }
    bool first_hold = !ctx->raw_feedback_hold;
    if (first_hold)
    {
        ctx->raw_feedback_hold = true;
        ctx->raw_feedback_hold_tick = now;
    }
    if (!MissionAreaRaw_Stop(ctx)) return false;
    if ((uint32_t)(now-ctx->raw_feedback_hold_tick) >= MISSION_RAW_FEEDBACK_RECOVER_TIMEOUT_MS)
    {
        MissionAreaRaw_LogPose(ctx, pose, reason, "feedback_timeout");
        MissionAreaAction_Fault(ctx);
    }
    else if (first_hold || (uint32_t)(now-ctx->raw_guard_log_tick) >= MISSION_RAW_GUARD_LOG_INTERVAL_MS)
        MissionAreaRaw_LogPose(ctx, pose, reason, "feedback_wait");
    return false;
}

static bool MissionAreaRaw_CheckStep(void *context, float forward, float left, float turn)
{
    MissionAreaContext_t *ctx = context;
    field_pose_t pose = {0};
    uint32_t oldest_age = 0U;
    uint32_t now = HAL_GetTick();
    if (!MissionAreaRaw_CheckPose(ctx, &pose)) return false;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        Emm_Motor_Feedback_t feedback;
        if (!Emm_Transport_Get_Feedback(raw_motor_ids[i], &feedback))
        {
            if (!ctx->raw_feedback_hold)
            {
                ctx->raw_feedback_hold = true;
                ctx->raw_feedback_hold_tick = now;
            }
            return false;
        }
        uint32_t age = (uint32_t)(now - feedback.update_tick);
        if (age > oldest_age) oldest_age = age;
    }
    float in_flight_mm = (float)oldest_age / (float)CHASSIS_VISUAL_STEP_BASE_MS *
        CHASSIS_VISUAL_GRADIENT_FAR_STEP_MM * 1.414214f;
    bool allowed = MissionRawGuard_Step(pose.x_mm - ctx->raw_anchor_x_mm,
            pose.y_mm - ctx->raw_anchor_y_mm, pose.yaw_deg, forward, left, turn, in_flight_mm);
    if (!allowed && !ctx->raw_boundary_hold)
        printf("[RAW GUARD] boundary session=%u index=%u\r\n",
            (unsigned)ctx->raw_session, (unsigned)ctx->target_index);
    ctx->raw_boundary_hold = !allowed;
    return allowed;
}

/* 定位更新可重复使用上一轮编码器缓存；必须等四轮都产生停车后的新反馈，
 * 不能把重复缓存的零增量误认为停车成功。 */
static bool MissionAreaRaw_WheelsStopped(MissionAreaContext_t *ctx, uint32_t now)
{
    Emm_Motor_Feedback_t feedback[4];
    bool moved = false;
    bool all_new = true;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        if (!Emm_Transport_Get_Feedback(raw_motor_ids[i], &feedback[i]) || !feedback[i].valid ||
            !MissionRawGuard_PoseFresh(now, feedback[i].update_tick, true)) return false;
        float delta_mm = (float)(feedback[i].position_counts - ctx->raw_stop_wheel_counts[i]) *
            CHASSIS_PI * CHASSIS_WHEEL_DIAMETER_MM / EMM_POSITION_COUNTS_PER_REVOLUTION;
        if (fabsf(delta_mm) > MISSION_RAW_STOP_DELTA_MM) moved = true;
        if ((int32_t)(feedback[i].update_tick - ctx->raw_stop_wheel_stable_tick) <
            (int32_t)MISSION_RAW_STOP_CONFIRM_MS) all_new = false;
    }
    if (moved)
    {
        ctx->raw_stop_wheel_stable_tick = now;
        for (uint8_t i = 0U; i < 4U; ++i)
            ctx->raw_stop_wheel_counts[i] = feedback[i].position_counts;
        return false;
    }
    return all_new;
}

static bool MissionAreaRaw_Stop(MissionAreaContext_t *ctx)
{
    if (MissionAreaRaw_ChassisMove(ctx, 0.0f, 0.0f, 0.0f)) return true;
    MissionAreaAction_Fault(ctx);
    /* 即使故障收尾重发成功，也保留本次停车发送失败的终态。 */
    ctx->status = MISSION_AREA_ACTION_STATUS_STOP_FAILED;
    return false;
}

static void MissionAreaRaw_Timeout(MissionAreaContext_t *ctx, const char *reason)
{
    printf("[RAW TIMEOUT] tick=%lu reason=%s batch=%u index=%u phase=%u\r\n",
           (unsigned long)HAL_GetTick(), reason, (unsigned)ctx->raw_batch,
           (unsigned)ctx->target_index, (unsigned)ctx->phase);
    MissionAreaAction_Fault(ctx);
}

/** 按原料批次和当前下标读取目标颜色，颜色编号为 1..6。 */
static uint8_t MissionAreaAction_GetRawTargetColor(MissionAreaContext_t *ctx)
{
    const uint8_t *colors = (ctx->raw_batch ==
                             MISSION_RAW_SECOND_ACTION_ARG)
        ? ctx->qr_task.color_batch2
        : ctx->qr_task.color_batch1;
    return colors[ctx->target_index];
}

/** 重置当前颜色的观察等待；未确认抓取前不启用颜色超时。 */
static void MissionAreaAction_ArmRawTargetWait(MissionAreaContext_t *ctx, uint32_t now)
{
    /* 相机暂时看不到当前颜色属于正常观察状态，继续等待新鲜匹配帧。
     * 只有抓取启动后才建立结果上报和机械动作的截止时刻。 */
    ctx->target_deadline_tick = 0U;
    ctx->deadline_tick = 0U;
    ctx->position_retry_sent = false;
    ctx->position_retry_tick = now;
}

/** 切换批协议中的目标下标，并重新建立该目标的视觉等待。 */
static bool MissionAreaAction_SelectRawTarget(MissionAreaContext_t *ctx,
                                              uint32_t now,
                                              uint8_t index)
{
    if (index >= MISSION_RAW_TARGET_COUNT)
    {
        return false;
    }
    ctx->target_index = index;
    if (!Camera_Revice_SelectBatchItem(ctx->raw_session,
                                       index,
                                       MissionAreaAction_GetRawTargetColor(ctx)))
    {
        return false;
    }
    MissionAreaAction_ArmRawTargetWait(ctx, now);
    ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_TRACK_BLOCK;
    return true;
}

/** 仅在物料结果确认后推进下标，避免旧观察误归属下一颜色。 */
static bool MissionAreaAction_AdvanceRawTarget(MissionAreaContext_t *ctx, uint32_t now)
{
    uint8_t next_index = (uint8_t)(ctx->target_index + 1U);

    if (next_index >= MISSION_RAW_TARGET_COUNT)
    {
        ctx->target_index = MISSION_RAW_TARGET_COUNT;
        return true;
    }
    return MissionAreaAction_SelectRawTarget(ctx, now, next_index);
}

/** 按下标启动抓放；最后一件使用可并行离开的 P3 收尾。 */
static bool MissionAreaAction_StartRawGrab(MissionAreaContext_t *ctx)
{
    if (ctx->target_index + 1U == MISSION_RAW_TARGET_COUNT)
    {
        return Command_P3_Final(MISSION_RAW_AFTER_PICK_DM_POSITION);
    }
    switch (ctx->target_index)
    {
    case 0U: return Command_P1();
    case 1U: return Command_P2();
    case 2U: return Command_P3();
    default: return false;
    }
}

/** 准备批次启动发送，保留原来的重试时刻及视觉恢复标记。 */
static void MissionAreaAction_StartRawTarget(MissionAreaContext_t *ctx, uint32_t now)
{
    (void)now;
    ctx->target_deadline_tick = 0U;
    ctx->deadline_tick = now;
    ctx->position_retry_sent = false;
    ctx->position_retry_tick = now;
    ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_SEND_BATCH;
}

/** 进入原料区并分配非零批会话；等待当前颜色时保持原来的无超时语义。 */
bool MissionAreaRaw_Start(MissionAreaContext_t *ctx, uint8_t action, uint8_t action_arg)
{
    uint32_t now;

    if ((action != MISSION_AREA_ACTION_PICK_RAW) ||
        ((action_arg != MISSION_RAW_FIRST_ACTION_ARG) &&
         (action_arg != MISSION_RAW_SECOND_ACTION_ARG)))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }

    Steer_Turntable_Two();
    if (!Command_Control_Set_Dm_Target_Position(
            MISSION_RAW_FIRST_DM_POSITION))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }

    /* 原料区进入最后横移段时，同时启动达妙和伸缩；相机批次必须等底盘
     * 到达逼近点后再下发，避免相机首帧停车覆盖这段固定导航。GRAB_READY
     * 仍由后续视觉停止、对中和机械状态共同确认，避免提前授权抓取。 */
    if (!Arm_Extend_To(MISSION_RAW_RECOGNITION_EXTEND_POSITION))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }

    MissionAreaAction_LightOn();
    Camera_Revice_ClearGrabReady();
    Camera_Revice_ClearPosition();
    ctx->target_index = 0U;
    ctx->raw_batch = action_arg;
    ctx->raw_final_cleanup = false;
    ++ctx->raw_session_counter;
    if (ctx->raw_session_counter == 0U) ++ctx->raw_session_counter;
    ctx->raw_session = ctx->raw_session_counter;
    ctx->chassis_control_granted = false;
    ctx->raw_anchor_valid = false;
    ctx->raw_boundary_hold = false;
    ctx->raw_feedback_hold = false;
    now = HAL_GetTick();
    /* 机械姿态与横移导航并行；底盘到达逼近点后由路线层授权相机接管。 */
    ctx->deadline_tick = now;
    ctx->target_deadline_tick = 0U;
    ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_WAIT_APPROACH;
    ctx->status = MISSION_AREA_ACTION_STATUS_ACTIVE;
    return true;
}

bool MissionAreaRaw_StartDebugReady(MissionAreaContext_t *ctx, uint8_t batch)
{
    uint32_t now;

    if ((ctx == NULL) ||
        (batch < MISSION_RAW_FIRST_ACTION_ARG) ||
        (batch > MISSION_RAW_SECOND_ACTION_ARG) ||
        Command_Pro_Is_Busy() ||
        (ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE) ||
        (ctx->status == MISSION_AREA_ACTION_STATUS_STOP_FAILED) ||
        !MissionAreaAction_LockHeading(ctx))
    {
        return false;
    }

    MissionAreaAction_LightOn();
    Steer_Turntable_Two();
    if (!Command_Control_Set_Dm_Target_Position(MISSION_RAW_FIRST_DM_POSITION))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }
    Camera_Revice_ClearGrabReady();
    Camera_Revice_ClearPosition();
    now = HAL_GetTick();
    ctx->target_index = 0U;
    ctx->raw_batch = batch;
    ctx->raw_final_cleanup = false;
    ctx->raw_session = 0U;
    ctx->ring_action = MISSION_AREA_ACTION_NONE;
    ctx->anchor_required = false;
    ctx->anchor_only = false;
    ctx->debug_ready_only = true;
    ctx->debug_ring = 0U;
    ctx->timeout_ms = MISSION_RAW_POSTURE_SETTLE_MS;
    ctx->deadline_tick = now + MISSION_AREA_DM_MOVE_TIMEOUT_MS;
    ctx->target_deadline_tick = now + MISSION_RAW_POSTURE_SETTLE_MS;
    ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_POSTURE;
    ctx->status = MISSION_AREA_ACTION_STATUS_ACTIVE;
    return true;
}

/** 推进原料批次协议、抓取与离开；相机确认不能代替机械安全收尾。 */
void MissionAreaRaw_Process(MissionAreaContext_t *ctx, uint32_t now)
{
    Camera_Revice_GrabReady_t grab_ready;
    Camera_Revice_Position_t position;
    uint8_t ack_status;
    uint8_t target_color;

    if (ctx->phase == MISSION_AREA_ACTION_PHASE_RAW_POSTURE)
    {
        if (DM_Position_Ramp_Is_At_Target(MISSION_RAW_FIRST_DM_POSITION))
        {
            if (!Arm_Extend_To(MISSION_RAW_RECOGNITION_EXTEND_POSITION))
            {
                MissionAreaAction_Fault(ctx);
                return;
            }
            ctx->deadline_tick = now +
                MISSION_RAW_POSTURE_SETTLE_MS;
            ctx->phase =
                MISSION_AREA_ACTION_PHASE_RAW_POSTURE_SETTLE;
        }
        else if (MissionAreaAction_TimeReached(
                     now, ctx->deadline_tick))
        {
            MissionAreaAction_Fault(ctx);
        }
        return;
    }

    if (ctx->phase ==
        MISSION_AREA_ACTION_PHASE_RAW_POSTURE_SETTLE)
    {
        if (!MissionAreaAction_TimeReached(now,
                                            ctx->deadline_tick))
        {
            return;
        }
        if (ctx->debug_ready_only)
        {
            /* 原料 READY 只保持识别前的机械姿态，不启动相机批次或抓取流程。 */
            ctx->debug_ready_only = false;
            ctx->status = MISSION_AREA_ACTION_STATUS_DONE;
            ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
            printf("[AREA READY] tick=%lu action=%u raw_batch=%u\r\n",
                   (unsigned long)now,
                   (unsigned)MISSION_AREA_ACTION_PICK_RAW,
                   (unsigned)ctx->raw_batch);
            return;
        }
        MissionAreaAction_StartRawTarget(ctx, now);
        if (!Camera_Revice_PreparePickBatch(ctx->raw_session,
                ctx->raw_batch,
                ctx->raw_batch == MISSION_RAW_SECOND_ACTION_ARG
                    ? ctx->qr_task.color_batch2
                    : ctx->qr_task.color_batch1))
        {
            MissionAreaAction_Fault(ctx);
        }
        return;
    }

    switch (ctx->phase)
    {
    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_APPROACH:
        /* The route grants visual ownership at the terminal waypoint, but
         * the DM/extension preparation must also be complete before the
         * camera protocol is allowed to start. */
        if (!ctx->chassis_control_granted ||
            !DM_Position_Ramp_Is_At_Target(MISSION_RAW_FIRST_DM_POSITION) ||
            Arm_Extend_Is_Motion_Pending())
        {
            break;
        }
        {
            field_pose_t pose = {0};
            if (!MissionAreaRaw_CheckPose(ctx, &pose)) break;
        }
        /* Keep the camera in its previous mode while the route owns the
         * final fixed approach.  Only after the handoff is granted do we
         * create the batch session and allow visual position frames. */
        if (!Camera_Revice_PreparePickBatch(
                ctx->raw_session, ctx->raw_batch,
                ctx->raw_batch == MISSION_RAW_SECOND_ACTION_ARG
                    ? ctx->qr_task.color_batch2
                    : ctx->qr_task.color_batch1))
        {
            MissionAreaAction_Fault(ctx);
            break;
        }
        ctx->deadline_tick = now;
        ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_SEND_BATCH;
        break;

    case MISSION_AREA_ACTION_PHASE_RAW_SEND_BATCH:
        if (!MissionAreaAction_TimeReached(now, ctx->deadline_tick)) break;
        if (!Camera_Revice_SendPickBatchStart())
        {
            ctx->deadline_tick = now + MISSION_RAW_RETRY_DELAY_MS;
            break;
        }
        ctx->deadline_tick = now + MISSION_CAMERA_MODE_ACK_TIMEOUT_MS;
        ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_WAIT_BATCH_ACK;
        break;

    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_BATCH_ACK:
        if (Camera_Revice_TakePickBatchStartAck(&ack_status))
        {
            if (ack_status != 0U) { MissionAreaAction_Fault(ctx); break; }
            /* 等待当前选定颜色时不设置超时。 */
            ctx->deadline_tick = 0U;
            ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_TRACK_BLOCK;
        }
        else if (MissionAreaAction_TimeReached(now, ctx->deadline_tick))
        {
            ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_SEND_BATCH;
            /* 模式 ACK 等待到期即重试；发送失败则按配置间隔退避。 */
            ctx->deadline_tick = now;
            if (Camera_Revice_SendPickBatchStart())
            {
                ctx->deadline_tick = now + MISSION_CAMERA_MODE_ACK_TIMEOUT_MS;
                ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_WAIT_BATCH_ACK;
            }
            else ctx->deadline_tick = now + MISSION_RAW_RETRY_DELAY_MS;
        }
        break;

    case MISSION_AREA_ACTION_PHASE_RAW_TRACK_BLOCK:
    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_GRAB_READY:
    {
        bool grab_ready_event;
        field_pose_t pose = {0};
        if (!MissionAreaRaw_CheckPose(ctx, &pose)) break;

        if (Camera_Revice_BatchPositionTimedOut(MISSION_RAW_POSITION_FAULT_TIMEOUT_MS))
        {
            MissionAreaRaw_Timeout(ctx, "position_stream"); break;
        }
        if (Camera_Revice_BatchPositionTimedOut(MISSION_RAW_POSITION_RETRY_TIMEOUT_MS) &&
            MissionAreaAction_TimeReached(now, ctx->position_retry_tick))
        {
            if (!MissionAreaRaw_Stop(ctx)) break;
            ctx->position_retry_sent = Camera_Revice_SendPickBatchStart();
            ctx->position_retry_tick = HAL_GetTick() + (ctx->position_retry_sent
                ? MISSION_RAW_STREAM_RETRY_INTERVAL_MS : MISSION_RAW_RETRY_DELAY_MS);
        }
        if (Camera_Revice_BatchPositionTimedOut(MISSION_RAW_POSITION_STOP_TIMEOUT_MS) ||
            !Camera_Revice_GetBatchPosition(&position) || !position.valid)
        {
            (void)MissionAreaRaw_Stop(ctx);
            break;
        }
        /* 新鲜且匹配的位置帧重新开放一次视觉失效恢复请求。 */
        if (!Camera_Revice_BatchPositionTimedOut(MISSION_RAW_POSITION_WARN_TIMEOUT_MS))
            ctx->position_retry_sent = false;
        target_color = MissionAreaAction_GetRawTargetColor(ctx);
        /* GRAB_READY 是视觉控制器一次性给出的抓取许可。
         * 位置帧可能晚一帧或尚未带对中标志，不能据此否决有效抓取许可。 */
        grab_ready_event = Camera_Revice_TakeBatchGrabReady(&grab_ready);
        if (grab_ready_event && grab_ready.valid &&
            grab_ready.color == target_color &&
            (grab_ready.flags & MISSION_RAW_GRAB_FLAG_ALIGNED) != 0U)
        {
            if (!MissionAreaRaw_Stop(ctx)) break;
            ctx->raw_stop_start_tick = HAL_GetTick();
            ctx->raw_stop_wheel_stable_tick = ctx->raw_stop_start_tick;
            for (uint8_t i = 0U; i < 4U; ++i)
            {
                Emm_Motor_Feedback_t feedback;
                if (!Emm_Transport_Get_Feedback(raw_motor_ids[i], &feedback))
                {
                    MissionAreaAction_Fault(ctx);
                    return;
                }
                ctx->raw_stop_wheel_counts[i] = feedback.position_counts;
            }
            ctx->raw_stop_sample_seen = false;
            ctx->raw_stop_pose_tick = pose.update_tick;
            ctx->deadline_tick = HAL_GetTick();
            ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_START_GRAB;
        }
        else
        {
            float yaw_error = ctx->heading_lock_yaw_deg - pose.yaw_deg;
            while (yaw_error > 180.0f) yaw_error -= 360.0f;
            while (yaw_error < -180.0f) yaw_error += 360.0f;
            float correction = fabsf(yaw_error) <= MISSION_RING_YAW_LOCK_TOLERANCE_DEG
                ? 0.0f : yaw_error * MISSION_RING_YAW_CORRECTION_KP;
            correction = fmaxf(-MISSION_RING_YAW_CORRECTION_MAX_DEG,
                fminf(MISSION_RING_YAW_CORRECTION_MAX_DEG, correction));
            if (!Chassis_Visual_Pos_Move_Guarded(position.y_error_mm,
                    -position.x_error_mm, correction, MissionAreaRaw_CheckStep, ctx))
            {
                if (!MissionAreaRaw_Stop(ctx)) break;
                if (!ctx->raw_boundary_hold && !ctx->raw_feedback_hold &&
                    ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE)
                    MissionAreaAction_Fault(ctx);
            }
        }
        break;
    }

    case MISSION_AREA_ACTION_PHASE_RAW_START_GRAB:
    {
        field_pose_t pose = {0};
        bool recovering = ctx->raw_feedback_hold;
        /* 保留 WAIT_ARM 许可；短暂缺反馈先停车，恢复后重做停车确认。 */
        if (!MissionAreaRaw_CheckPose(ctx, &pose))
        {
            ctx->raw_stop_sample_seen = false;
            ctx->raw_stop_wheel_stable_tick = HAL_GetTick();
            break;
        }
        now = HAL_GetTick();
        if (recovering)
        {
            ctx->raw_stop_start_tick = now;
            ctx->raw_stop_sample_seen = false;
            ctx->raw_stop_wheel_stable_tick = ctx->raw_stop_start_tick;
            for (unsigned i = 0U; i < 4U; ++i)
            {
                Emm_Motor_Feedback_t feedback;
                if (!Emm_Transport_Get_Feedback(raw_motor_ids[i], &feedback)) break;
                ctx->raw_stop_wheel_counts[i] = feedback.position_counts;
            }
        }
        if ((uint32_t)(now - ctx->raw_stop_start_tick) >= MISSION_RAW_STOP_TIMEOUT_MS)
        {
            MissionAreaRaw_Timeout(ctx, "grab_stop");
            break;
        }
        if (Camera_Revice_BatchPositionTimedOut(MISSION_RAW_POSE_MAX_AGE_MS))
        {
            ctx->raw_stop_sample_seen = false;
            ctx->raw_stop_wheel_stable_tick = now;
            (void)MissionAreaRaw_Stop(ctx);
            break;
        }
        if (pose.update_tick != ctx->raw_stop_pose_tick &&
            (int32_t)(pose.update_tick - ctx->raw_stop_start_tick) >= 0)
        {
            ctx->raw_stop_pose_tick = pose.update_tick;
            if (!isfinite(pose.dx_mm) || !isfinite(pose.dy_mm) ||
                !isfinite(pose.yaw_delta_deg) ||
                hypotf(pose.dx_mm, pose.dy_mm) > MISSION_RAW_STOP_DELTA_MM ||
                fabsf(pose.yaw_delta_deg) > MISSION_RAW_STOP_DELTA_DEG)
            {
                ctx->raw_stop_sample_seen = false;
            }
            else if (!ctx->raw_stop_sample_seen)
            {
                ctx->raw_stop_sample_seen = true;
                ctx->raw_stop_stable_tick = pose.update_tick;
            }
        }
        if (!MissionAreaRaw_WheelsStopped(ctx, now) || !ctx->raw_stop_sample_seen ||
            (uint32_t)(pose.update_tick - ctx->raw_stop_stable_tick) < MISSION_RAW_STOP_CONFIRM_MS)
            break;
        if (!MissionAreaAction_TimeReached(now,
                                           ctx->deadline_tick))
        {
            break;
        }
        if (!MissionAreaAction_StartRawGrab(ctx))
        {
            ctx->deadline_tick = now +
                MISSION_RAW_RETRY_DELAY_MS;
            break;
        }
        ctx->deadline_tick = now +
            MISSION_RAW_GRAB_ACTION_TIMEOUT_MS;
        ctx->phase =
            MISSION_AREA_ACTION_PHASE_RAW_WAIT_GRAB;
        break;

    }

    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_GRAB:
        if (ctx->target_index + 1U >= MISSION_RAW_TARGET_COUNT &&
            ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE &&
            Command_Pro_Is_Busy() && Command_Pro_Final_Pick_Complete())
        {
            /* 末件源夹爪已闭合并稳定，立即交接底盘；机械臂继续执行
             * pp,3 的抬升、放置和伸缩复位。 */
            ctx->status = MISSION_AREA_ACTION_STATUS_HANDOFF_READY;
        }
        if (ctx->target_index + 1U >= MISSION_RAW_TARGET_COUNT &&
            Command_Pro_Is_Busy() && Command_Pro_Final_Release_Complete())
        {
            ctx->raw_final_cleanup = true;
            /* 末件已经释放并进入升降/回缩安全收尾；底盘可以先离开，
             * 相机 ACK 与机械复位继续在后台推进。 */
            ctx->status = MISSION_AREA_ACTION_STATUS_HANDOFF_READY;
            ctx->raw_final_deadline_tick = ctx->deadline_tick;
            ctx->deadline_tick = now;
            ctx->target_deadline_tick = now + MISSION_RAW_RESULT_ACK_TIMEOUT_MS;
            ctx->result_index = ctx->target_index;
            ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_SEND_RESULT;
            break;
        }
        if (!Command_Pro_Is_Busy())
        {
            if (Command_Pro_Get_Result() != COMMAND_PRO_RESULT_SUCCEEDED)
            {
                MissionAreaAction_Fault(ctx);
                break;
            }
            if (ctx->target_index + 1U < MISSION_RAW_TARGET_COUNT)
            {
                /* P1/P2 将伸缩复位到零；恢复配置中的识别伸出姿态后，
                 * 才能上报抓取结果并允许相机切到下一件，期间保持 WAIT_ARM。 */
                if (!Arm_Extend_To(MISSION_RAW_RECOGNITION_EXTEND_POSITION))
                {
                    MissionAreaAction_Fault(ctx);
                    break;
                }
                ctx->deadline_tick = now + MISSION_RAW_EXTEND_SETTLE_MS;
                if (ctx->raw_batch == MISSION_RAW_FIRST_ACTION_ARG &&
                    ctx->target_index == 0U)
                {
                    ctx->deadline_tick = now +
                        MISSION_RAW_FIRST_TO_SECOND_DM_SETTLE_MS;
                }
                ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_WAIT_REARM_EXTEND;
                break;
            }
            ctx->deadline_tick = now;
            ctx->target_deadline_tick = now +
                MISSION_RAW_RESULT_ACK_TIMEOUT_MS;
            ctx->result_index = ctx->target_index;
            ctx->phase =
                MISSION_AREA_ACTION_PHASE_RAW_SEND_RESULT;
        }
        else if (MissionAreaAction_TimeReached(now,
                                               ctx->deadline_tick))
        {
            MissionAreaRaw_Timeout(ctx, "grab_action");
        }
        break;

    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_REARM_EXTEND:
        if (!MissionAreaRaw_Stop(ctx)) break;
        if (!MissionAreaAction_TimeReached(now, ctx->deadline_tick) ||
            Arm_Extend_Is_Motion_Pending()) break;
        ctx->deadline_tick = now;
        ctx->target_deadline_tick = now + MISSION_RAW_RESULT_ACK_TIMEOUT_MS;
        ctx->result_index = ctx->target_index;
        ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_SEND_RESULT;
        break;

    case MISSION_AREA_ACTION_PHASE_RAW_SEND_RESULT:
        if (MissionAreaAction_TimeReached(now, ctx->target_deadline_tick))
        { MissionAreaRaw_Timeout(ctx, "result_ack"); break; }
        if (!MissionAreaAction_TimeReached(now, ctx->deadline_tick)) break;
        if (!Camera_Revice_SendPickItemResult(ctx->raw_session,
                                              ctx->result_index, 0U))
        {
            ctx->deadline_tick = now + MISSION_RAW_RETRY_DELAY_MS;
            break;
        }
        ctx->deadline_tick = now + MISSION_CAMERA_MODE_ACK_TIMEOUT_MS;
        ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_WAIT_RESULT_ACK;
        break;

    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_RESULT_ACK:
        if (Camera_Revice_TakePickItemResultAck(&ack_status))
        {
            if (ack_status != 0U) { MissionAreaAction_Fault(ctx); break; }
            ctx->deadline_tick = now;
            if (!MissionAreaAction_AdvanceRawTarget(ctx, now))
            {
                MissionAreaAction_Fault(ctx);
                break;
            }
            if (ctx->target_index < MISSION_RAW_TARGET_COUNT)
            {
                /* 相机确认本件结果后才推进目标下标，避免把旧观察归到下一颜色。 */
                ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_TRACK_BLOCK;
            }
            else
            {
                ctx->target_deadline_tick = now + MISSION_RAW_CAMERA_STOP_TIMEOUT_MS;
                ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_SEND_IDLE;
            }
        }
        else if (MissionAreaAction_TimeReached(now, ctx->target_deadline_tick))
        { MissionAreaRaw_Timeout(ctx, "result_ack"); }
        else if (MissionAreaAction_TimeReached(now, ctx->deadline_tick))
        {
            ctx->deadline_tick = now +
                (Camera_Revice_SendPickItemResult(ctx->raw_session,
                     ctx->result_index, 0U)
                    ? MISSION_CAMERA_MODE_ACK_TIMEOUT_MS : MISSION_RAW_RETRY_DELAY_MS);
        }
        break;

    case MISSION_AREA_ACTION_PHASE_RAW_SEND_IDLE:
        if (MissionAreaAction_TimeReached(now, ctx->target_deadline_tick))
        { MissionAreaRaw_Timeout(ctx, "camera_idle_ack"); break; }
        if (!MissionAreaAction_TimeReached(now, ctx->deadline_tick)) break;
        if (!Camera_Revice_SendPickBatchIdle())
        { ctx->deadline_tick = now + MISSION_RAW_RETRY_DELAY_MS; break; }
        ctx->deadline_tick = now + MISSION_CAMERA_MODE_ACK_TIMEOUT_MS;
        ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_WAIT_IDLE_ACK;
        break;

    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_IDLE_ACK:
        if (Camera_Revice_TakePickBatchIdleAck(&ack_status))
        {
            if (ack_status != 0U) { MissionAreaAction_Fault(ctx); break; }
            Camera_Revice_EndPickBatch(); ctx->raw_session = 0U;
            ctx->deadline_tick = now;
            /* 相机结束可能早于升降/回缩收尾；必须等待机械安全完成。
             * 后续达妙行驶姿态斜坡允许与导航并行，不纳入此等待。 */
            ctx->phase = MISSION_AREA_ACTION_PHASE_RAW_WAIT_DEPARTURE;
        }
        else if (MissionAreaAction_TimeReached(now, ctx->target_deadline_tick))
        { MissionAreaRaw_Timeout(ctx, "camera_idle_ack"); }
        else if (MissionAreaAction_TimeReached(now, ctx->deadline_tick))
        {
            ctx->deadline_tick = now +
                (Camera_Revice_SendPickBatchIdle() ? MISSION_CAMERA_MODE_ACK_TIMEOUT_MS : MISSION_RAW_RETRY_DELAY_MS);
        }
        break;

    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_DEPARTURE:
        if (!Command_Pro_Is_Busy())
        {
            if (Command_Pro_Get_Result() != COMMAND_PRO_RESULT_SUCCEEDED)
            {
                MissionAreaAction_Fault(ctx);
                break;
            }
            ctx->raw_final_cleanup = false;
            MissionAreaAction_LightOff();
            ctx->status = MISSION_AREA_ACTION_STATUS_DONE;
            ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
            ctx->ring_action = MISSION_AREA_ACTION_NONE;
            printf("[AREA DEPART] tick=%lu raw safe, DM->%.2f during navigation\r\n",
                   (unsigned long)now, (double)MISSION_RAW_AFTER_PICK_DM_POSITION);
        }
        break;

    default:
        MissionAreaAction_Fault(ctx);
        break;
    }
}
