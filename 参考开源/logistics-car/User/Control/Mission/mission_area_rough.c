/*============================== 粗加工区域：入口、二维码圆环顺序与回收交接 ==============================*/
#include "mission_area_internal.h"
#include "Command_control.h"
#include "Command_Pro.h"
#include "Arm_control.h"
#include "Steer_control.h"

/** 按二维码批次读取指定下标的粗加工圆环编号。 */
uint8_t MissionAreaAction_GetRoughRingOrderAt(MissionAreaContext_t *ctx, uint8_t index)
{
    const uint8_t *rings = (ctx->ring_batch ==
                            MISSION_RAW_SECOND_ACTION_ARG)
        ? ctx->qr_task.position_batch2
        : ctx->qr_task.position_batch1;
    if (index >= MISSION_ROUGH_RING_COUNT)
    {
        return 0U;
    }
    return rings[index];
}

/** 读取当前粗加工目标圆环，不据此重新移动底盘。 */
uint8_t MissionAreaAction_GetRoughRingOrder(MissionAreaContext_t *ctx)
{
    return MissionAreaAction_GetRoughRingOrderAt(ctx,
        ctx->target_index);
}

/** 粗加工从圆环回收至转盘；最后一次使用行驶姿态交接。 */
bool MissionAreaAction_StartGrPick(MissionAreaContext_t *ctx, uint8_t ring, uint8_t target_slot)
{
    if (ctx->target_index + 1U >= MISSION_ROUGH_RING_COUNT)
    {
        return Command_Rg_Final(ring, target_slot, MISSION_ROUGH_AFTER_ACTION_DM_POSITION);
    }
    return Command_Rg(ring, target_slot);
}

/** 进入粗加工：锁定航向、开启照明，并准备首轮视觉锚定。 */
bool MissionAreaRough_Start(MissionAreaContext_t *ctx,
                            uint8_t action,
                            uint8_t action_arg,
                            uint32_t timeout_ms)
{
    uint32_t now;

    /* 导航刚完成入区末端旋转，锁定实测航向，
     * 防止普通圆环视觉步进将底盘带离地图边方向。 */
    if (!MissionAreaAction_LockHeading(ctx))
    {
        return false;
    }
    MissionAreaAction_LightOn();
    Steer_Turntable_Two();
    if (!Command_Control_Set_Dm_Target_Position(
            MISSION_ROUGH_FIRST_DM_POSITION))
    {
        MissionAreaAction_Fault(ctx);
        return false;
    }
    if (!Arm_Extend_To(MISSION_RING_RECOGNITION_EXTEND_POSITION))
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
    /* 路线超时用于到达航点；区域动作预算至少采用配置下限，
     * 避免较短导航预算在圆环尚未进入视野时提前终止视觉/机械作业。 */
    ctx->timeout_ms =
        (timeout_ms < MISSION_ROUGH_ACTION_TIMEOUT_MS)
            ? MISSION_ROUGH_ACTION_TIMEOUT_MS
            : timeout_ms;
    now = HAL_GetTick();
    ctx->deadline_tick = now + MISSION_AREA_DM_MOVE_TIMEOUT_MS;
    ctx->target_deadline_tick = now +
        ctx->timeout_ms;
    ctx->phase = MISSION_AREA_ACTION_PHASE_ROUGH_POSTURE;
    ctx->status = MISSION_AREA_ACTION_STATUS_ACTIVE;
    return true;
}

/** 粗加工推进共用圆环流程；本区域仍先放置整批，再逐环回收。 */
void MissionAreaRough_Process(MissionAreaContext_t *ctx, uint32_t now)
{
    MissionAreaAction_ProcessRingAction(ctx, now, false);
}
