/*============================== 暂存区域：普通放置、堆叠颜色匹配与目标顺序 ==============================*/
#include "mission_area_internal.h"
#include "Command_control.h"
#include "Arm_control.h"
#include "Steer_control.h"

/* 第二次暂存先用圆环 2 对中，再按 1→2→3 放置；源槽位通过颜色匹配单独计算。 */
static const uint8_t mission_area_action_stack_ring_order[MISSION_STORAGE_RING_COUNT] =
    {1U, MISSION_AREA_SECOND_STORAGE_FIRST_RING, 3U};

/** 第一次暂存遵循二维码位置，第二次按堆叠目标顺序执行。 */
uint8_t MissionAreaAction_GetStorageRingOrder(MissionAreaContext_t *ctx)
{
    if (ctx->target_index >= MISSION_STORAGE_RING_COUNT)
    {
        return 0U;
    }
    if (ctx->ring_batch == MISSION_RAW_FIRST_ACTION_ARG)
    {
        return ctx->qr_task.position_batch1[
            ctx->target_index];
    }

    if (ctx->ring_batch == MISSION_RAW_SECOND_ACTION_ARG)
    {
        return mission_area_action_stack_ring_order[
            ctx->target_index];
    }
    return 0U;
}

/** 根据目标圆环原有颜色匹配第二批转盘源槽位。 */
uint8_t MissionAreaAction_GetStorageSourceSlot(MissionAreaContext_t *ctx)
{
    uint8_t ring;
    uint8_t first_index;
    uint8_t color;
    uint8_t source_index;

    if (ctx->target_index >= MISSION_STORAGE_RING_COUNT)
    {
        return 0U;
    }
    if (ctx->ring_batch == MISSION_RAW_FIRST_ACTION_ARG)
    {
        return (uint8_t)(ctx->target_index + 1U);
    }

    ring = MissionAreaAction_GetStorageRingOrder(ctx);
    for (first_index = 0U; first_index < MISSION_ITEM_COUNT; ++first_index)
    {
        if (ctx->qr_task.position_batch1[first_index] == ring)
        {
            color = ctx->qr_task.color_batch1[first_index];
            for (source_index = 0U; source_index < MISSION_ITEM_COUNT;
                 ++source_index)
            {
                if (ctx->qr_task.color_batch2[source_index] ==
                    color)
                {
                    return (uint8_t)(source_index + 1U);
                }
            }
            return 0U;
        }
    }
    return 0U;
}

/** 双向检查两批颜色唯一对应，拒绝缺失或重复颜色的堆叠。 */
static bool MissionAreaAction_SecondStorageColorsMatch(MissionAreaContext_t *ctx)
{
    uint8_t target_index;

    for (target_index = 0U; target_index < MISSION_ITEM_COUNT; ++target_index)
    {
        uint8_t matches = 0U;
        uint8_t source_index;
        uint8_t color = ctx->qr_task.color_batch2[target_index];

        for (source_index = 0U; source_index < MISSION_ITEM_COUNT; ++source_index)
        {
            if (ctx->qr_task.color_batch1[source_index] == color)
            {
                ++matches;
            }
        }
        if (matches != 1U)
        {
            return false;
        }
    }

    /* 还需反向检查第二批颜色：否则重复颜色可能掩盖
     * 缺失的第一批目标，导致堆叠源槽位不唯一。 */
    for (target_index = 0U; target_index < MISSION_ITEM_COUNT; ++target_index)
    {
        uint8_t matches = 0U;
        uint8_t source_index;
        uint8_t color = ctx->qr_task.color_batch1[target_index];

        for (source_index = 0U; source_index < MISSION_ITEM_COUNT; ++source_index)
        {
            if (ctx->qr_task.color_batch2[source_index] == color)
            {
                ++matches;
            }
        }
        if (matches != 1U)
        {
            return false;
        }
    }
    return true;
}

/** 进入暂存；第二次作业先验证两批颜色唯一对应，再进入堆叠视觉。 */
bool MissionAreaStorage_Start(MissionAreaContext_t *ctx,
                              uint8_t action,
                              uint8_t action_arg,
                              uint32_t timeout_ms)
{
    uint32_t now;

    if ((action_arg == MISSION_RAW_SECOND_ACTION_ARG) &&
        !MissionAreaAction_SecondStorageColorsMatch(ctx))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }
    if (!MissionAreaAction_LockHeading(ctx))
    {
        return false;
    }
    MissionAreaAction_LightOn();
    Steer_Turntable_Two();
    if (!Command_Control_Set_Dm_Target_Position(
            MISSION_STORAGE_FIRST_DM_POSITION))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }
    if (!Arm_Extend_To((action_arg == MISSION_RAW_SECOND_ACTION_ARG)
                           ? MISSION_STACK_RECOGNITION_EXTEND_POSITION
                           : MISSION_RING_RECOGNITION_EXTEND_POSITION))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }
    ctx->chassis_control_granted = false;
    ctx->target_index = 0U;
    ctx->ring_batch = action_arg;
    ctx->ring_action = action;
    ctx->anchor_required = true;
    ctx->anchor_only = false;
    /* 暂存与粗加工一致，区域动作预算独立于导航超时并保留配置下限。 */
    ctx->timeout_ms =
        (timeout_ms < MISSION_STORAGE_ACTION_TIMEOUT_MS)
            ? MISSION_STORAGE_ACTION_TIMEOUT_MS
            : timeout_ms;
    now = HAL_GetTick();
    ctx->deadline_tick = now + MISSION_AREA_DM_MOVE_TIMEOUT_MS;
    ctx->target_deadline_tick = now +
        ctx->timeout_ms;
    ctx->phase = MISSION_AREA_ACTION_PHASE_STORAGE_POSTURE;
    ctx->status = MISSION_AREA_ACTION_STATUS_ACTIVE;
    return true;
}

/** 暂存推进共用圆环流程；最后一件完成安全收尾后交接行驶姿态。 */
void MissionAreaStorage_Process(MissionAreaContext_t *ctx, uint32_t now)
{
    MissionAreaAction_ProcessRingAction(ctx, now, true);
}
