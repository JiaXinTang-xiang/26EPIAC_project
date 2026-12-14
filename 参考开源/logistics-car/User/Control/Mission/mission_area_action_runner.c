/*============================== 区域统一入口：初始化、分发、查询和取消 ==============================*/
#include "mission_area_internal.h"
#include "health_monitor.h"
#include "Chassis_control.h"
#include "Command_control.h"
#include "Command_Pro.h"
#include "Steer_control.h"
#include <string.h>
#include <stdio.h>

static MissionAreaContext_t mission_area_context;

/*============================== 诊断观察：只读采样与首次故障 ==============================*/
static MissionAreaActionDiagnostics_t area_diagnostics;
static MissionAreaActionDiagnostics_t area_first_fault;
static bool area_first_fault_valid;
static uint32_t area_action_tick, area_phase_tick, area_wait_tick;

static uint8_t MissionAreaAction_WaitReason(MissionAreaContext_t *ctx)
{
    Camera_Revice_Position_t position;
    switch (ctx->phase)
    {
    case MISSION_AREA_ACTION_PHASE_IDLE: return MISSION_AREA_ACTION_WAIT_NONE;
    case MISSION_AREA_ACTION_PHASE_QR_WAIT_POSTURE_DM:
    case MISSION_AREA_ACTION_PHASE_QR_WAIT_RETURN_DM:
    case MISSION_AREA_ACTION_PHASE_RAW_POSTURE:
    case MISSION_AREA_ACTION_PHASE_ROUGH_POSTURE:
    case MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_RETURN_DM:
    case MISSION_AREA_ACTION_PHASE_STORAGE_POSTURE:
    case MISSION_AREA_ACTION_PHASE_STORAGE_WAIT_RETURN_DM:
        return MISSION_AREA_ACTION_WAIT_DM_RAMP;
    case MISSION_AREA_ACTION_PHASE_POSTURE:
    case MISSION_AREA_ACTION_PHASE_QR_RETURN_DM_SETTLE:
    case MISSION_AREA_ACTION_PHASE_QR_WAIT_RETURN_LIFT:
    case MISSION_AREA_ACTION_PHASE_RAW_POSTURE_SETTLE:
    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_APPROACH:
    case MISSION_AREA_ACTION_PHASE_ROUGH_POSTURE_SETTLE:
    case MISSION_AREA_ACTION_PHASE_ROUGH_RETURN_DM_SETTLE:
    case MISSION_AREA_ACTION_PHASE_STORAGE_POSTURE_SETTLE:
    case MISSION_AREA_ACTION_PHASE_STORAGE_RETURN_DM_SETTLE:
        return MISSION_AREA_ACTION_WAIT_BUDGET;
    case MISSION_AREA_ACTION_PHASE_QR_WAIT_MODE_ACK:
    case MISSION_AREA_ACTION_PHASE_QR_WAIT_TRACK_ACK:
        return MISSION_AREA_ACTION_WAIT_CAMERA_ACK;
    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_BATCH_ACK:
    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_RESULT_ACK:
    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_IDLE_ACK:
        return MISSION_AREA_ACTION_WAIT_CAMERA_ACK;
    case MISSION_AREA_ACTION_PHASE_WAIT_QR: return MISSION_AREA_ACTION_WAIT_QR_RESULT;
    case MISSION_AREA_ACTION_PHASE_RAW_TRACK_BLOCK:
    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_GRAB_READY:
        return (!Camera_Revice_BatchPositionTimedOut(MISSION_RAW_POSITION_STOP_TIMEOUT_MS) &&
                Camera_Revice_GetBatchPosition(&position) && position.valid)
            ? MISSION_AREA_ACTION_WAIT_GRAB_READY : MISSION_AREA_ACTION_WAIT_POSITION;
    case MISSION_AREA_ACTION_PHASE_RAW_START_GRAB:
    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_GRAB:
    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_REARM_EXTEND:
    case MISSION_AREA_ACTION_PHASE_RAW_WAIT_DEPARTURE:
    case MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_PLACE:
    case MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_GR_PICK:
    case MISSION_AREA_ACTION_PHASE_STORAGE_WAIT_GRAB:
        return MISSION_AREA_ACTION_WAIT_MECHANICAL;
    case MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_ALIGN:
    case MISSION_AREA_ACTION_PHASE_STORAGE_WAIT_ALIGN:
        return MISSION_AREA_ACTION_WAIT_RING_ALIGN;
    case MISSION_AREA_ACTION_PHASE_RAW_SEND_BATCH:
    case MISSION_AREA_ACTION_PHASE_RAW_SEND_RESULT:
    case MISSION_AREA_ACTION_PHASE_RAW_SEND_IDLE:
        return MISSION_AREA_ACTION_WAIT_CAMERA_SEND;
    default: return MISSION_AREA_ACTION_WAIT_DISPATCH;
    }
}

static void MissionAreaAction_Observe(MissionAreaContext_t *ctx)
{
    uint32_t now = HAL_GetTick();
    uint8_t wait = (ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE ||
                    ctx->status == MISSION_AREA_ACTION_STATUS_HANDOFF_READY)
        ? MissionAreaAction_WaitReason(ctx) : MISSION_AREA_ACTION_WAIT_NONE;
    if (area_diagnostics.phase != (uint8_t)ctx->phase) area_phase_tick = now;
    if (area_diagnostics.wait_reason != wait) area_wait_tick = now;
    area_diagnostics.phase = (uint8_t)ctx->phase;
    area_diagnostics.wait_reason = wait;
    area_diagnostics.status = (uint8_t)ctx->status;
    area_diagnostics.target_index = 255U;
    area_diagnostics.target_color = 0U;
    area_diagnostics.target_ring = 0U;
    if ((ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE ||
         ctx->status == MISSION_AREA_ACTION_STATUS_HANDOFF_READY) &&
        ctx->qr_task_valid &&
        ctx->target_index < MISSION_ITEM_COUNT &&
        area_diagnostics.action != MISSION_AREA_ACTION_SCAN_QR)
    {
        uint8_t source = ctx->target_index;
        uint8_t batch = ctx->raw_batch;
        area_diagnostics.target_index = ctx->target_index;
        if (ctx->ring_action != MISSION_AREA_ACTION_NONE)
        {
            batch = ctx->ring_batch;
            area_diagnostics.target_ring = ctx->anchor_only ? 2U :
                (ctx->ring_action == MISSION_AREA_ACTION_PLACE_STORAGE
                    ? MissionAreaAction_GetStorageRingOrder(ctx)
                    : MissionAreaAction_GetRoughRingOrder(ctx));
            if (ctx->ring_action == MISSION_AREA_ACTION_PLACE_STORAGE)
            {
                uint8_t slot = MissionAreaAction_GetStorageSourceSlot(ctx);
                if (slot > 0U) source = slot - 1U;
            }
        }
        area_diagnostics.target_color = batch == MISSION_RAW_SECOND_ACTION_ARG
            ? ctx->qr_task.color_batch2[source] : ctx->qr_task.color_batch1[source];
        /* 圆环 2 此时仅用于视觉锚定，尚未选择物料；避免颜色与锚点环号误配。 */
        if (ctx->anchor_only)
        {
            area_diagnostics.target_index = 255U;
            area_diagnostics.target_color = 0U;
        }
    }
    area_diagnostics.session = ctx->raw_session;
    area_diagnostics.mechanical_result = (uint8_t)Command_Pro_Get_Result();
    area_diagnostics.mechanical_busy = Command_Pro_Is_Busy() ? 1U : 0U;
    area_diagnostics.camera_error = 0U;
    (void)Camera_Revice_GetLastError(&area_diagnostics.camera_error);
    area_diagnostics.flags = (ctx->qr_task_valid ? 1U : 0U) | (ctx->raw_final_cleanup ? 2U : 0U);
    area_diagnostics.retry_count = ctx->qr_mode_retry_count;
    area_diagnostics.tick = now;
    area_diagnostics.action_elapsed_ms = now - area_action_tick;
    area_diagnostics.phase_elapsed_ms = now - area_phase_tick;
    area_diagnostics.wait_elapsed_ms = wait == MISSION_AREA_ACTION_WAIT_NONE ? 0U : now - area_wait_tick;
}

void MissionAreaAction_RecordFault(MissionAreaContext_t *ctx, uint8_t kind)
{
    MissionAreaAction_Observe(ctx);
    area_diagnostics.fault_kind = kind;
    HealthMonitor_Event(HEALTH_REASON_AREA_FAULT, ctx->phase, kind);
    if (!area_first_fault_valid)
    {
        area_first_fault = area_diagnostics;
        area_first_fault_valid = true;
    }
}

void MissionAreaAction_GetDiagnostics(MissionAreaActionDiagnostics_t *diagnostics)
{
    if (diagnostics == NULL) return;
    if (mission_area_context.status == MISSION_AREA_ACTION_STATUS_ACTIVE ||
        mission_area_context.status == MISSION_AREA_ACTION_STATUS_HANDOFF_READY)
        MissionAreaAction_Observe(&mission_area_context);
    *diagnostics = area_diagnostics;
}

bool MissionAreaAction_GetFirstFault(MissionAreaActionDiagnostics_t *diagnostics)
{
    if (diagnostics != NULL && area_first_fault_valid) *diagnostics = area_first_fault;
    return area_first_fault_valid;
}

/** 初始化区域状态，保留原相机 RESET 时机与跨批次会话计数。 */
void MissionAreaAction_Init(void)
{
    MissionAreaContext_t *ctx = &mission_area_context;

    memset(&area_diagnostics, 0, sizeof(area_diagnostics));
    memset(&area_first_fault, 0, sizeof(area_first_fault));
    area_first_fault_valid = false;
    area_action_tick = area_phase_tick = area_wait_tick = HAL_GetTick();
    area_diagnostics.target_index = 255U;
    area_diagnostics.tick = HAL_GetTick();
    ctx->raw_final_cleanup = false;
    MissionAreaAction_LightOff();
    /* UART7 DMA 已由 App_Init 启动，此处保留原相机 RESET 时机。 */
    (void)Camera_Revice_SendReset();
    ctx->status = MISSION_AREA_ACTION_STATUS_IDLE;
    ctx->deadline_tick = 0U;
    ctx->timeout_ms = MISSION_QR_ACTION_TIMEOUT_MS;
    ctx->target_deadline_tick = 0U;
    ctx->target_index = 0U;
    ctx->raw_batch = MISSION_RAW_FIRST_ACTION_ARG;
    ctx->raw_session = 0U;
    ctx->ring_batch = MISSION_RAW_FIRST_ACTION_ARG;
    ctx->ring_action = MISSION_AREA_ACTION_NONE;
    ctx->anchor_required = false;
    ctx->anchor_only = false;
    ctx->debug_ready_only = false;
    ctx->debug_ring = 0U;
    ctx->heading_lock_yaw_deg = 0.0f;
    ctx->heading_lock_valid = false;
    ctx->qr_mode_retry_count = 0U;
    ctx->qr_preparing = false;
    ctx->qr_posture_ready = false;
    ctx->qr_dm_target = MISSION_QR_SELECTED_DM_POSITION;
    ctx->position_retry_sent = false;
    ctx->chassis_control_granted = false;
    ctx->raw_anchor_valid = false;
    ctx->raw_boundary_hold = false;
    ctx->raw_feedback_hold = false;
    ctx->raw_stop_sample_seen = false;
    memset(&ctx->qr_task, 0, sizeof(ctx->qr_task));
    ctx->qr_task_valid = false;
    ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
    ctx->ring_action = MISSION_AREA_ACTION_NONE;
}

/** 校验公共状态和任务前提，再按区域类型启动；拒绝覆盖活动或停机失败状态。 */
static bool MissionAreaAction_StartCore(uint8_t action, uint8_t action_arg, uint32_t timeout_ms)
{
    MissionAreaContext_t *ctx = &mission_area_context;

    if ((ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE) ||
        (ctx->status == MISSION_AREA_ACTION_STATUS_HANDOFF_READY) ||
        (ctx->status == MISSION_AREA_ACTION_STATUS_STOP_FAILED))
    {
        return false;
    }

    if (action == MISSION_AREA_ACTION_FINISH)
    {
        if (action_arg != 0U)
        {
            MissionAreaAction_Fault(ctx);
            return false;
        }
        MissionAreaAction_LightOff();
        ctx->status = MISSION_AREA_ACTION_STATUS_DONE;
        ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
        ctx->heading_lock_valid = false;
        return true;
    }

    if (action == MISSION_AREA_ACTION_SCAN_QR)
    {
        return MissionAreaQr_Start(ctx, action_arg, timeout_ms);
    }

    if (!ctx->qr_task_valid)
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }

    if ((action == MISSION_AREA_ACTION_PLACE_ROUGH) &&
        (action_arg >= MISSION_ROUGH_FIRST_ACTION_ARG) &&
        (action_arg <= 2U))
    {
        return MissionAreaRough_Start(ctx, action, action_arg, timeout_ms);
    }

    if ((action == MISSION_AREA_ACTION_PLACE_STORAGE) &&
        (action_arg >= MISSION_STORAGE_FIRST_ACTION_ARG) &&
        (action_arg <= 2U))
    {
        return MissionAreaStorage_Start(ctx, action, action_arg, timeout_ms);
    }

    return MissionAreaRaw_Start(ctx, action, action_arg);
}

/** 每周期先解析相机，再检查并行安全收尾，最后只推进当前区域。 */
static void MissionAreaAction_ProcessCore(void)
{
    MissionAreaContext_t *ctx = &mission_area_context;
    uint32_t now;

    /* 由区域动作执行器持续解析 UART7 视觉帧，并向各区域分发最新结果。 */
    Camera_Revice_Process();

    if (ctx->status != MISSION_AREA_ACTION_STATUS_ACTIVE &&
        ctx->status != MISSION_AREA_ACTION_STATUS_HANDOFF_READY)
    {
        return;
    }

    now = HAL_GetTick();

    /* 最后一件释放确认后，相机结束与机械安全收尾并行执行。
     * 相机 ACK 或通信超时不能掩盖机械忙碌/失败，也不能单独授权离开。 */
    if (ctx->raw_final_cleanup &&
        ((!Command_Pro_Is_Busy() &&
          Command_Pro_Get_Result() != COMMAND_PRO_RESULT_SUCCEEDED) ||
         (Command_Pro_Is_Busy() &&
          MissionAreaAction_TimeReached(now, ctx->raw_final_deadline_tick))))
    {
        MissionAreaAction_Fault(ctx);
        return;
    }

    /* 扫码分支保持最高优先级，每次调用只推进原有的一轮状态。 */
    if (MissionAreaQr_Process(ctx, now))
    {
        return;
    }
    if (ctx->ring_action == MISSION_AREA_ACTION_PLACE_ROUGH)
    {
        MissionAreaRough_Process(ctx, now);
        return;
    }
    if (ctx->ring_action == MISSION_AREA_ACTION_PLACE_STORAGE)
    {
        MissionAreaStorage_Process(ctx, now);
        return;
    }
    MissionAreaRaw_Process(ctx, now);
}

/** 查询区域状态；DONE 只沿用各区域原有的安全完成条件。 */
MissionAreaActionStatus_t MissionAreaAction_GetStatus(void)
{
    MissionAreaContext_t *ctx = &mission_area_context;

    return ctx->status;
}

/** 取消当前区域，保留完整机械停止、相机重置和 STOP_FAILED 传播。 */
static void MissionAreaAction_CancelCore(void)
{
    MissionAreaContext_t *ctx = &mission_area_context;

    ctx->raw_final_cleanup = false;
    bool stop_sent = Command_Pro_Cancel();

    MissionAreaAction_LightOff();
    Command_Control_Stop_Dm_Ramp();
    (void)Camera_Revice_SendSetMode(0U);
    (void)Camera_Revice_SendReset();
    Camera_Revice_EndPickBatch();
    ctx->raw_session = 0U;
    ctx->chassis_control_granted = false;
    ctx->raw_feedback_hold = false;
    (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
    ctx->status = stop_sent
        ? MISSION_AREA_ACTION_STATUS_IDLE
        : MISSION_AREA_ACTION_STATUS_STOP_FAILED;
    ctx->deadline_tick = 0U;
    ctx->timeout_ms = MISSION_QR_ACTION_TIMEOUT_MS;
    ctx->target_deadline_tick = 0U;
    ctx->target_index = 0U;
    ctx->raw_batch = MISSION_RAW_FIRST_ACTION_ARG;
    ctx->ring_batch = MISSION_RAW_FIRST_ACTION_ARG;
    ctx->anchor_required = false;
    ctx->anchor_only = false;
    ctx->debug_ready_only = false;
    ctx->debug_ring = 0U;
    ctx->heading_lock_yaw_deg = 0.0f;
    ctx->heading_lock_valid = false;
    ctx->qr_mode_retry_count = 0U;
    ctx->qr_preparing = false;
    ctx->qr_posture_ready = false;
    ctx->position_retry_sent = false;
    memset(&ctx->qr_task, 0, sizeof(ctx->qr_task));
    ctx->qr_task_valid = false;
    ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
    ctx->ring_action = MISSION_AREA_ACTION_NONE;
}

/*============================== 诊断入口包装：保留原动作推进条件 ==============================*/
bool MissionAreaAction_Start(uint8_t action, uint8_t action_arg, uint32_t timeout_ms)
{
    MissionAreaContext_t *ctx = &mission_area_context;
    bool accepted;
    if (ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE ||
        ctx->status == MISSION_AREA_ACTION_STATUS_HANDOFF_READY ||
        ctx->status == MISSION_AREA_ACTION_STATUS_STOP_FAILED) return false;
    memset(&area_diagnostics, 0, sizeof(area_diagnostics));
    area_diagnostics.action = action;
    area_diagnostics.action_arg = action_arg;
    area_action_tick = area_phase_tick = area_wait_tick = HAL_GetTick();
    accepted = MissionAreaAction_StartCore(action, action_arg, timeout_ms);
    if (!accepted)
    {
        if (area_diagnostics.fault_kind == 0U) MissionAreaAction_RecordFault(ctx, 1U);
        MissionAreaAction_Observe(ctx);
        return false;
    }
    MissionAreaAction_Observe(ctx);
    return true;
}

bool MissionAreaAction_StartDebugReady(uint8_t action,
                                       uint8_t ring,
                                       uint8_t batch)
{
    MissionAreaContext_t *ctx = &mission_area_context;
    uint32_t now;
    float dm_target;

    memset(&area_diagnostics, 0, sizeof(area_diagnostics));
    area_diagnostics.action = action;
    area_diagnostics.action_arg = batch;
    area_diagnostics.target_ring = ring;
    area_action_tick = area_phase_tick = area_wait_tick = HAL_GetTick();

    if ((action != MISSION_AREA_ACTION_PLACE_ROUGH &&
         action != MISSION_AREA_ACTION_PLACE_STORAGE &&
         action != MISSION_AREA_ACTION_PICK_RAW) ||
        ((action == MISSION_AREA_ACTION_PICK_RAW && ring != 0U) ||
         (action != MISSION_AREA_ACTION_PICK_RAW &&
          ((ring < 1U) || (ring > 3U)))) ||
        (batch < MISSION_RAW_FIRST_ACTION_ARG) ||
        (batch > MISSION_RAW_SECOND_ACTION_ARG) ||
        Command_Pro_Is_Busy() ||
        (ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE) ||
        (ctx->status == MISSION_AREA_ACTION_STATUS_HANDOFF_READY) ||
        (ctx->status == MISSION_AREA_ACTION_STATUS_STOP_FAILED) ||
        !MissionAreaAction_LockHeading(ctx))
    {
        return false;
    }

    if (action == MISSION_AREA_ACTION_PICK_RAW)
    {
        bool accepted = MissionAreaRaw_StartDebugReady(ctx, batch);
        if (accepted)
        {
            MissionAreaAction_Observe(ctx);
        }
        return accepted;
    }

    MissionAreaAction_LightOn();
    Steer_Turntable_Two();
    dm_target = action == MISSION_AREA_ACTION_PLACE_STORAGE
        ? MISSION_STORAGE_FIRST_DM_POSITION
        : MISSION_ROUGH_FIRST_DM_POSITION;
    if (!Command_Control_Set_Dm_Target_Position(dm_target))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }
    now = HAL_GetTick();
    ctx->ring_batch = batch;
    ctx->ring_action = action;
    ctx->target_index = 0U;
    ctx->anchor_required = false;
    ctx->anchor_only = false;
    ctx->debug_ready_only = true;
    ctx->debug_ring = ring;
    ctx->timeout_ms = action == MISSION_AREA_ACTION_PLACE_STORAGE
        ? MISSION_STORAGE_ACTION_TIMEOUT_MS
        : MISSION_ROUGH_ACTION_TIMEOUT_MS;
    ctx->deadline_tick = now + MISSION_AREA_DM_MOVE_TIMEOUT_MS;
    ctx->target_deadline_tick = now + ctx->timeout_ms;
    ctx->phase = action == MISSION_AREA_ACTION_PLACE_STORAGE
        ? MISSION_AREA_ACTION_PHASE_STORAGE_POSTURE
        : MISSION_AREA_ACTION_PHASE_ROUGH_POSTURE;
    ctx->status = MISSION_AREA_ACTION_STATUS_ACTIVE;
    MissionAreaAction_Observe(ctx);
    return true;
}

bool MissionAreaAction_StartDebugAction(uint8_t action,
                                        uint8_t ring,
                                        uint8_t batch)
{
    MissionAreaContext_t *ctx = &mission_area_context;
    Camera_Revice_QrTask_t debug_task;

    /* 调试脚本可先发送固定二维码文本；这里只接收一次待取缓存，正式路线不走此入口。 */
    if ((action != MISSION_AREA_ACTION_PLACE_ROUGH &&
         action != MISSION_AREA_ACTION_PLACE_STORAGE) ||
        (ring != 2U) ||
        (batch < MISSION_RAW_FIRST_ACTION_ARG) ||
        (batch > MISSION_RAW_SECOND_ACTION_ARG) ||
        (ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE) ||
        (ctx->status == MISSION_AREA_ACTION_STATUS_HANDOFF_READY) ||
        (ctx->status == MISSION_AREA_ACTION_STATUS_STOP_FAILED) ||
        Command_Pro_Is_Busy())
    {
        return false;
    }
    if (!ctx->qr_task_valid)
    {
        if (!Camera_Revice_TakeQrTask(&debug_task)) return false;
        ctx->qr_task = debug_task;
        ctx->qr_task_valid = true;
    }
    return MissionAreaAction_Start(action, batch,
        action == MISSION_AREA_ACTION_PLACE_STORAGE
            ? MISSION_STORAGE_ACTION_TIMEOUT_MS
            : MISSION_ROUGH_ACTION_TIMEOUT_MS);
}

void MissionAreaAction_Process(void)
{
    bool active = (mission_area_context.status == MISSION_AREA_ACTION_STATUS_ACTIVE) ||
                  (mission_area_context.status == MISSION_AREA_ACTION_STATUS_HANDOFF_READY);
    MissionAreaAction_ProcessCore();
    if (active) MissionAreaAction_Observe(&mission_area_context);
}

void MissionAreaAction_Cancel(void)
{
    MissionAreaActionDiagnostics_t before;
    uint32_t cancel_tick = HAL_GetTick();
    bool active = (mission_area_context.status == MISSION_AREA_ACTION_STATUS_ACTIVE) ||
                  (mission_area_context.status == MISSION_AREA_ACTION_STATUS_HANDOFF_READY);
    if (active) MissionAreaAction_Observe(&mission_area_context);
    before = area_diagnostics;
    /* 终态时间冻结，但停机失败仍需记录本次调用前的机械状态。 */
    before.mechanical_result = (uint8_t)Command_Pro_Get_Result();
    before.mechanical_busy = Command_Pro_Is_Busy() ? 1U : 0U;
    MissionAreaAction_CancelCore();
    if (mission_area_context.status == MISSION_AREA_ACTION_STATUS_STOP_FAILED)
        area_diagnostics.fault_kind = 2U;
    if (mission_area_context.status == MISSION_AREA_ACTION_STATUS_STOP_FAILED && !area_first_fault_valid)
    {
        before.fault_kind = 2U;
        area_first_fault = before;
        /* 空闲/完成后的计时已冻结，但本次停止失败必须保留新的发生时刻。 */
        area_first_fault.tick = cancel_tick;
        area_first_fault_valid = true;
    }
    MissionAreaAction_Observe(&mission_area_context);
    if (!active)
    {
        area_diagnostics.tick = before.tick;
        area_diagnostics.action_elapsed_ms = before.action_elapsed_ms;
        area_diagnostics.phase_elapsed_ms = before.phase_elapsed_ms;
        area_diagnostics.wait_elapsed_ms = before.wait_elapsed_ms;
    }
}

void MissionAreaAction_GrantChassisControl(void)
{
    if (mission_area_context.status == MISSION_AREA_ACTION_STATUS_ACTIVE &&
        mission_area_context.qr_preparing)
    {
        if (!mission_area_context.chassis_control_granted)
            printf("[QR FLOW] tick=%lu event=docked ready=%u\r\n",
                   (unsigned long)HAL_GetTick(), mission_area_context.qr_posture_ready ? 1U : 0U);
        mission_area_context.chassis_control_granted = true;
        return;
    }
    if ((mission_area_context.status == MISSION_AREA_ACTION_STATUS_ACTIVE) &&
        ((mission_area_context.raw_session != 0U) ||
         (mission_area_context.ring_action != MISSION_AREA_ACTION_NONE)))
    {
        mission_area_context.chassis_control_granted = true;
        if (mission_area_context.raw_session != 0U)
        {
            /* 瞬间错峰/缺失反馈不能关闭原料批次；状态机停车等待后
             * 用首次有效的交接位置建立锚点，后续目标不重建。 */
            (void)MissionAreaRaw_Anchor(&mission_area_context);
        }
    }
}
