/*============================== 圆环共用状态机：粗加工和暂存共享，禁止复制分叉 ==============================*/
#include "mission_area_internal.h"
#include "Chassis_control.h"
#include "Command_control.h"
#include "Command_Pro.h"
#include "Arm_control.h"
#include "Steer_control.h"
#include "action_config.h"
#include <stdio.h>

/** 进入圆环锚点等待；区域导航已定位，不按环号平移底盘�?*/
static bool MissionAreaAction_StartRingTarget(MissionAreaContext_t *ctx,
                                              uint32_t now,
                                              bool storage,
                                              uint8_t ring)
{
    (void)storage;

    if ((ring < 1U) || (ring > 3U))
    {
        return false;
    }
    /* 圆环 2 只作为视觉对中锚点；导航已完成入区定位，
     * 切换圆环顺序不会额外下发底盘平移�?*/
    ctx->deadline_tick = now;
    ctx->phase = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_MOVE_SETTLE
        : MISSION_AREA_ACTION_PHASE_ROUGH_MOVE_SETTLE;
    return true;
}

/** 为一轮圆环作业重新装载预算，并标记是否需要视觉锚定�?*/
static void MissionAreaAction_StartRingAction(MissionAreaContext_t *ctx,
                                              uint32_t now,
                                              bool storage)
{
    /* 这里的动作预算按单个圆环重新装载，覆盖该轮等待和机械动作�?
     * 视觉对中开始后另用对中预算，完成对中再恢复机械作业预算�?*/
    ctx->target_deadline_tick = now +
        ctx->timeout_ms;
    ctx->anchor_only = ctx->anchor_required;
    ctx->anchor_required = false;
    ctx->phase = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_MOVE
        : MISSION_AREA_ACTION_PHASE_ROUGH_MOVE;
}

/** 推进粗加�?暂存共用状态机，保留各自阶段和完成条件�?*/
void MissionAreaAction_ProcessRingAction(MissionAreaContext_t *ctx, uint32_t now, bool storage)
{
    Camera_Revice_Position_t position;
    MissionAreaActionPhase_t phase = ctx->phase;
    MissionAreaActionPhase_t posture = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_POSTURE
        : MISSION_AREA_ACTION_PHASE_ROUGH_POSTURE;
    MissionAreaActionPhase_t posture_settle = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_POSTURE_SETTLE
        : MISSION_AREA_ACTION_PHASE_ROUGH_POSTURE_SETTLE;
    MissionAreaActionPhase_t move = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_MOVE
        : MISSION_AREA_ACTION_PHASE_ROUGH_MOVE;
    MissionAreaActionPhase_t move_settle = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_MOVE_SETTLE
        : MISSION_AREA_ACTION_PHASE_ROUGH_MOVE_SETTLE;
    MissionAreaActionPhase_t wait_align = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_WAIT_ALIGN
        : MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_ALIGN;
    MissionAreaActionPhase_t start_action = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_START_GRAB
        : MISSION_AREA_ACTION_PHASE_ROUGH_START_PLACE;
    MissionAreaActionPhase_t wait_action = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_WAIT_GRAB
        : MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_PLACE;
    MissionAreaActionPhase_t start_gr =
        MISSION_AREA_ACTION_PHASE_ROUGH_START_GR_PICK;
    MissionAreaActionPhase_t wait_gr =
        MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_GR_PICK;
    MissionAreaActionPhase_t return_dm = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_RETURN_DM
        : MISSION_AREA_ACTION_PHASE_ROUGH_RETURN_DM;
    MissionAreaActionPhase_t wait_return_dm = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_WAIT_RETURN_DM
        : MISSION_AREA_ACTION_PHASE_ROUGH_WAIT_RETURN_DM;
    MissionAreaActionPhase_t return_dm_settle = storage
        ? MISSION_AREA_ACTION_PHASE_STORAGE_RETURN_DM_SETTLE
        : MISSION_AREA_ACTION_PHASE_ROUGH_RETURN_DM_SETTLE;

    if ((phase < posture) || (phase > return_dm_settle))
    {
        return;
    }
    if (MissionAreaAction_TimeReached(now,
                                     ctx->target_deadline_tick))
    {
        MissionAreaAction_Fault(ctx);
        return;
    }

    if (phase == posture)
    {
        if (DM_Position_Ramp_Is_At_Target(storage
                ? MISSION_STORAGE_FIRST_DM_POSITION
                : MISSION_ROUGH_FIRST_DM_POSITION) &&
            !Arm_Extend_Is_Motion_Pending())
        {
            ctx->deadline_tick = now +
                (storage ? MISSION_STORAGE_MOVE_SETTLE_MS
                         : MISSION_ROUGH_MOVE_SETTLE_MS);
            ctx->phase = posture_settle;
        }
        else if (MissionAreaAction_TimeReached(
                     now, ctx->deadline_tick))
        {
            MissionAreaAction_Fault(ctx);
        }
        return;
    }

    if (phase == posture_settle)
    {
        if (MissionAreaAction_TimeReached(now,
                                          ctx->deadline_tick))
        {
            if (ctx->debug_ready_only)
            {
                /* READY 只保留达�?伸缩工作姿态，严禁启动相机或放置动作�?*/
                uint8_t ready_action = ctx->ring_action;
                ctx->debug_ready_only = false;
                ctx->status = MISSION_AREA_ACTION_STATUS_DONE;
                ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
                ctx->ring_action = MISSION_AREA_ACTION_NONE;
                printf("[AREA READY] tick=%lu action=%u ring=%u batch=%u\r\n",
                       (unsigned long)now,
                       (unsigned)ready_action,
                       (unsigned)ctx->debug_ring,
                       (unsigned)ctx->ring_batch);
                return;
            }
            MissionAreaAction_StartRingAction(ctx, now, storage);
        }
        return;
    }

    if (phase == move)
    {
        if (!ctx->anchor_only)
        {
            ctx->deadline_tick = now;
            ctx->phase = start_action;
            return;
        }
        if (!MissionAreaAction_StartRingTarget(ctx, now, storage, 2U))
        {
            ctx->deadline_tick = now +
                MISSION_RAW_RETRY_DELAY_MS;
        }
        return;
    }

    if (phase == move_settle)
    {
        /* The fixed route still owns the chassis until the terminal action
         * waypoint is reached.  Do not even switch the camera into ring
         * tracking before that handoff; otherwise rough/storage can appear
         * to take control early even though velocity commands are blocked. */
        if (!ctx->chassis_control_granted)
        {
            return;
        }
        if (!MissionAreaAction_TimeReached(now,
                                           ctx->deadline_tick))
        {
            return;
        }
        Camera_Revice_ClearPosition();
        if (!((storage && (ctx->ring_batch ==
                           MISSION_RAW_SECOND_ACTION_ARG))
                ? Camera_Revice_SendSetMode(5U)
                : Camera_Revice_SendSetMode(3U)))
        {
            ctx->deadline_tick = now +
                MISSION_RAW_RETRY_DELAY_MS;
            return;
        }
        ctx->deadline_tick = now +
            (storage ? MISSION_STORAGE_ALIGN_TIMEOUT_MS
                     : MISSION_ROUGH_ALIGN_TIMEOUT_MS);
        /* 视觉对中独立使用完整预算，不消耗随后第一件机械放置的预算�?*/
        ctx->target_deadline_tick =
            ctx->deadline_tick;
        ctx->phase = wait_align;
        return;
    }

    if (phase == wait_align)
    {
        if (Camera_Revice_TakePosition(&position) &&
            MissionAreaAction_RingPositionAligned(ctx, &position, storage))
        {
            (void)Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
            /* 粗加工首个视觉锚点是圆环 2；先校正漂移，再允许放置动作和后续导航继续�?*/
            if (ctx->anchor_only &&
                !(storage ? MissionAreaAction_RebaseStorageAnchor(ctx)
                          : MissionAreaAction_RebaseRoughAnchor(ctx)))
            {
                MissionAreaAction_Fault(ctx);
                return;
            }
            ctx->anchor_only = false;
            (void)Camera_Revice_SendSetMode(0U);
            ctx->deadline_tick = now;
            ctx->target_deadline_tick = now +
                ctx->timeout_ms;
            ctx->phase = start_action;
        }
        else if (MissionAreaAction_TimeReached(now,
                                               ctx->deadline_tick))
        {
            Camera_Revice_ClearPosition();
            (void)((storage && (ctx->ring_batch ==
                                MISSION_RAW_SECOND_ACTION_ARG))
                ? Camera_Revice_SendSetMode(5U)
                : Camera_Revice_SendSetMode(3U));
            ctx->deadline_tick = now +
                (storage ? MISSION_STORAGE_ALIGN_TIMEOUT_MS
                         : MISSION_ROUGH_ALIGN_TIMEOUT_MS);
        }
        return;
    }

    if (phase == start_action)
    {
        uint8_t ring = storage
            ? MissionAreaAction_GetStorageRingOrder(ctx)
            : MissionAreaAction_GetRoughRingOrder(ctx);
        uint8_t source_slot = storage
            ? MissionAreaAction_GetStorageSourceSlot(ctx)
            : (uint8_t)(ctx->target_index + 1U);
        uint32_t source_lift_safe_position = TRANSFER_SOURCE_LIFT_SAFE_POSITION;
        if (storage && (ctx->ring_batch == MISSION_RAW_FIRST_ACTION_ARG))
        {
            source_lift_safe_position = STORAGE_FIRST_SOURCE_LIFT_SAFE_POSITION;
        }
        else if (storage && (ctx->ring_batch == MISSION_RAW_SECOND_ACTION_ARG))
        {
            source_lift_safe_position =
                (ctx->target_index + 1U >= MISSION_STORAGE_RING_COUNT)
                    ? STORAGE_SECOND_LAST_SOURCE_LIFT_SAFE_POSITION
                    : STORAGE_SECOND_SOURCE_LIFT_SAFE_POSITION;
        }
        if (!Command_Pro_Set_Transfer_Source_Lift_Safe_Position(
                source_lift_safe_position))
        {
            MissionAreaAction_Fault(ctx);
            return;
        }
        /* 两次暂存都在最后一�?RT/RT_M 完成后收尾；
         * 粗加工先完成三次 RT 放置，再依次执行 RG 回收�?*/
        bool started = ((ring >= 1U) && (ring <= 3U) &&
                        (source_slot >= 1U) && (source_slot <= 3U))
            ? ((storage &&
                (ctx->ring_batch == MISSION_RAW_SECOND_ACTION_ARG))
                   ? Command_Rt_M(source_slot, ring)
                   : Command_Rt(source_slot, ring))
            : false;
        if (started)
        {
            if (storage && ctx->target_index + 1U >= MISSION_STORAGE_RING_COUNT &&
                !Command_Pro_Set_Travel_Handoff(MISSION_STORAGE_AFTER_ACTION_DM_POSITION))
            {
                MissionAreaAction_Fault(ctx);
                return;
            }
            /* Queue the next turntable source while the current item is
             * returning to its safe lift height. */
            if (storage &&
                ctx->target_index + 1U < MISSION_STORAGE_RING_COUNT)
            {
                MissionAreaContext_t next_ctx = *ctx;
                next_ctx.target_index++;
                uint8_t next_source_slot =
                    MissionAreaAction_GetStorageSourceSlot(&next_ctx);
                uint32_t next_safe_position =
                    (ctx->ring_batch == MISSION_RAW_FIRST_ACTION_ARG)
                        ? STORAGE_FIRST_SOURCE_LIFT_SAFE_POSITION
                        : ((next_ctx.target_index + 1U >= MISSION_STORAGE_RING_COUNT)
                            ? STORAGE_SECOND_LAST_SOURCE_LIFT_SAFE_POSITION
                            : STORAGE_SECOND_SOURCE_LIFT_SAFE_POSITION);
                if (!Command_Pro_Set_Transfer_Source_Lift_Safe_Position(
                        next_safe_position))
                {
                    MissionAreaAction_Fault(ctx);
                    return;
                }
                if (!Command_Pro_Queue_Next_Source(true, next_source_slot))
                {
                    MissionAreaAction_Fault(ctx);
                    return;
                }
            }
            if (!storage && !Command_Pro_Queue_Next_Source(
                    ctx->target_index + 1U < MISSION_ROUGH_RING_COUNT,
                    ctx->target_index + 1U < MISSION_ROUGH_RING_COUNT
                        ? (uint8_t)(source_slot + 1U)
                        : MissionAreaAction_GetRoughRingOrderAt(ctx, 0U)))
            {
                MissionAreaAction_Fault(ctx);
                return;
            }
            ctx->deadline_tick = now +
                ctx->timeout_ms;
            ctx->target_deadline_tick =
                ctx->deadline_tick;
            ctx->phase = wait_action;
        }
        else
        {
            ctx->deadline_tick = now +
                MISSION_RAW_RETRY_DELAY_MS;
        }
        return;
    }

    if (phase == start_gr)
    {
        uint8_t ring = MissionAreaAction_GetRoughRingOrder(ctx);
        uint8_t target_slot = (uint8_t)(ctx->target_index + 1U);
        bool started = ((ring >= 1U) && (ring <= 3U) &&
                        (target_slot >= 1U) && (target_slot <= 3U))
            ? MissionAreaAction_StartGrPick(ctx, ring, target_slot) : false;
        if (started)
        {
            if (ctx->target_index + 1U <
                    MISSION_ROUGH_RING_COUNT &&
                !Command_Pro_Queue_Next_Source(
                    false, MissionAreaAction_GetRoughRingOrderAt(ctx,
                        (uint8_t)(ctx->target_index + 1U))))
            {
                MissionAreaAction_Fault(ctx);
                return;
            }
            ctx->deadline_tick = now +
                ctx->timeout_ms;
            ctx->phase = wait_gr;
        }
        else
        {
            ctx->deadline_tick = now +
                MISSION_RAW_RETRY_DELAY_MS;
        }
        return;
    }

    if (phase == wait_action)
    {
        if (storage &&
            (ctx->target_index + 1U >= MISSION_STORAGE_RING_COUNT) &&
            (ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE) &&
            Command_Pro_Final_Release_Complete())
        {
            /* 暂存最后一�?RT/RT_M 已完成释放并进入升降回位�?
             * 允许路线先离开，机械收尾仍由本状态机处理�?*/
            ctx->status = MISSION_AREA_ACTION_STATUS_HANDOFF_READY;
        }
        if (Command_Pro_Is_Busy())
        {
            return;
        }
        if (Command_Pro_Get_Result() != COMMAND_PRO_RESULT_SUCCEEDED)
        {
            MissionAreaAction_Fault(ctx);
            return;
        }
        ctx->target_index++;
        if (ctx->target_index <
            (storage ? MISSION_STORAGE_RING_COUNT : MISSION_ROUGH_RING_COUNT))
        {
            ctx->deadline_tick = now;
            ctx->target_deadline_tick = now +
                ctx->timeout_ms;
            ctx->phase = start_action;
        }
        else if (!storage)
        {
            ctx->target_index = 0U;
            ctx->deadline_tick = now;
            ctx->target_deadline_tick = now +
                ctx->timeout_ms;
            ctx->phase = start_gr;
        }
        else
        {
            /* 最后一�?RT/RT_M 已按动作完成条件结束升降/回缩并启动后台行驶姿态，
             * 此时允许导航离开，后续达妙斜坡与行驶并行�?*/
            MissionAreaAction_LightOff();
            ctx->status = MISSION_AREA_ACTION_STATUS_DONE;
            ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
            ctx->ring_action = MISSION_AREA_ACTION_NONE;
            ctx->heading_lock_valid = false;
            printf("[AREA DEPART] tick=%lu storage safe, DM->%.2f during navigation\r\n",
                   (unsigned long)now, (double)MISSION_STORAGE_AFTER_ACTION_DM_POSITION);
        }
        return;
    }

    if (phase == wait_gr)
    {
        /* 粗加工末件只有自身转盘夹爪打开后才允许交接底盘；
         * 源圆环夹取完成只驱动机械状态机继续执行。 */
        if (!storage &&
            (ctx->target_index + 1U >= MISSION_ROUGH_RING_COUNT) &&
            (ctx->status == MISSION_AREA_ACTION_STATUS_ACTIVE) &&
            Command_Pro_Final_Release_Complete())
        {
            /* 粗加工最后一�?RG 已抓取并开始升降回位，
             * 底盘可先走，RG 的回缩复位继续后台执行�?*/
            ctx->status = MISSION_AREA_ACTION_STATUS_HANDOFF_READY;
        }
        if (Command_Pro_Is_Busy())
        {
            return;
        }
        if (Command_Pro_Get_Result() != COMMAND_PRO_RESULT_SUCCEEDED)
        {
            MissionAreaAction_Fault(ctx);
            return;
        }
        ctx->target_index++;
        if (ctx->target_index < MISSION_ROUGH_RING_COUNT)
        {
            ctx->deadline_tick = now;
            ctx->target_deadline_tick = now +
                ctx->timeout_ms;
            ctx->phase = start_gr;
        }
        else
        {
            /* 最后一�?RG 达到原有安全完成条件后允许离开，达妙行驶斜坡与导航并行�?*/
            MissionAreaAction_LightOff();
            ctx->status = MISSION_AREA_ACTION_STATUS_DONE;
            ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
            ctx->ring_action = MISSION_AREA_ACTION_NONE;
            ctx->heading_lock_valid = false;
            printf("[AREA DEPART] tick=%lu rough safe, DM->%.2f during navigation\r\n",
                   (unsigned long)now, (double)MISSION_ROUGH_AFTER_ACTION_DM_POSITION);
        }
        return;
    }

    if (phase == return_dm)
    {
        if (!Command_Control_Set_Dm_Target_Position(storage
                ? MISSION_STORAGE_AFTER_ACTION_DM_POSITION
                : MISSION_ROUGH_AFTER_ACTION_DM_POSITION))
        {
            ctx->deadline_tick = now +
                MISSION_RAW_RETRY_DELAY_MS;
            return;
        }
        /* 此分支沿用末次转移后的回位步骤：先下发行驶达妙目标，
         * 同时停放转盘，再按原有等待条件收尾�?*/
        Steer_Turntable_Three();
        ctx->deadline_tick = now + MISSION_AREA_DM_MOVE_TIMEOUT_MS;
        ctx->phase = wait_return_dm;
        return;
    }

    if (phase == wait_return_dm)
    {
        float target = storage ? MISSION_STORAGE_AFTER_ACTION_DM_POSITION
                               : MISSION_ROUGH_AFTER_ACTION_DM_POSITION;
        if (DM_Position_Ramp_Is_At_Target(target))
        {
            ctx->deadline_tick = now +
                (storage ? MISSION_STORAGE_MOVE_SETTLE_MS
                         : MISSION_ROUGH_MOVE_SETTLE_MS);
            ctx->phase = return_dm_settle;
        }
        else if (MissionAreaAction_TimeReached(now,
                                               ctx->deadline_tick))
        {
            MissionAreaAction_Fault(ctx);
        }
        return;
    }

    if (phase == return_dm_settle &&
        MissionAreaAction_TimeReached(now, ctx->deadline_tick))
    {
        MissionAreaAction_LightOff();
        ctx->status = MISSION_AREA_ACTION_STATUS_DONE;
        ctx->phase = MISSION_AREA_ACTION_PHASE_IDLE;
        ctx->ring_action = MISSION_AREA_ACTION_NONE;
        ctx->heading_lock_valid = false;
    }
}
