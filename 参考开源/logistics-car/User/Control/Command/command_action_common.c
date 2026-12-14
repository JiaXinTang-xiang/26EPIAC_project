/*============================== 机械共用判断：原料等待、运动预算和失败状态 ==============================*/
#include "command_action_internal.h"
#include <stdio.h>

/** 按组合动作后续阶段判断是否使用原料专用等待。 */
bool Command_Pro_Is_Raw_Pick(CommandActionContext_t *ctx)
{
  return ctx->follow_state == P1_STATE_PP_1 ||
         ctx->follow_state == P2_STATE_PP_2 ||
         ctx->follow_state == P3_STATE_PP_3 ||
         ctx->follow_state == P1_STATE_FINISH ||
         ctx->follow_state == P2_STATE_FINISH ||
         ctx->follow_state == P3_STATE_FINISH;
}

/** 根据原料组合上下文选择等待值，不修改配置。 */
uint32_t Command_Pro_Raw_Wait(CommandActionContext_t *ctx, uint32_t normal_wait, uint32_t raw_wait)
{
  return Command_Pro_Is_Raw_Pick(ctx) ? raw_wait : normal_wait;
}

/** 同时检查截止时间和升降运动预算，兼容毫秒计时回绕；不是编码器到位。 */
bool Command_Pro_Time_Reached(uint32_t now, uint32_t deadline)
{
  /* 保留原动作等待，同时等待升降加减速运动预算结束；不是编码器到位反馈。 */
  return (int32_t)(now - deadline) >= 0 && !Arm_Lift_Is_Motion_Pending();
}

/** 清除交接和预取状态；仅将活动结果改为失败，保留原停止责任边界。 */
void Command_Pro_Mark_Failed(CommandActionContext_t *ctx)
{
  printf("[CMD FAIL] tick=%lu state=%u mode=%u direct=%u final=%u "
         "travel_pending=%u result=%u\r\n",
         (unsigned long)HAL_GetTick(), (unsigned)ctx->state,
         (unsigned)ctx->transfer_mode, ctx->direct_work_handoff ? 1U : 0U,
         ctx->final_release_complete ? 1U : 0U,
         ctx->final_travel_target_pending ? 1U : 0U,
         (unsigned)ctx->result);
  /* 失败收尾必须先冻结后台达妙斜坡，避免命令已失败但电机继续朝旧目标推进。 */
  Command_Control_Stop_Dm_Ramp();
  ctx->direct_work_handoff = false;
  ctx->final_pick_complete = false;
  ctx->final_release_complete = false;
  ctx->final_travel_target_pending = false;
  ctx->transfer_handoff_timeout_tick = 0U;
  ctx->next_source_valid = false;
  ctx->next_source_turntable = false;
  ctx->next_source_index = 0U;
  ctx->next_source_lift_safe_position = TRANSFER_SOURCE_LIFT_SAFE_POSITION;
  ctx->next_source_lift_safe_position_valid = false;
  ctx->prefetched_source_valid = false;
  ctx->prefetched_source_turntable = false;
  ctx->prefetched_source_index = 0U;
  ctx->prefetched_source_extend_position = 0U;
  ctx->state = COMMAND_PRO_STATE_IDLE;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  if (ctx->result == COMMAND_PRO_RESULT_ACTIVE)
  {
    ctx->result = COMMAND_PRO_RESULT_FAILED;
  }

}
