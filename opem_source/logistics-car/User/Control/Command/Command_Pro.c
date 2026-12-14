/*============================== 机械统一入口：公开命令、生命周期和同周期分发 ==============================*/
#include "command_action_internal.h"

static CommandActionContext_t command_action_context;

/** 逐字段初始化，保留原赋值范围；不整体清零上下文。 */
void Command_Pro_Init(void)
{
  CommandActionContext_t *ctx = &command_action_context;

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
  ctx->pending_source_lift_safe_position = TRANSFER_SOURCE_LIFT_SAFE_POSITION;
  /* 上电时没有正在执行的高级命令。 */
  ctx->state = COMMAND_PRO_STATE_IDLE;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->result = COMMAND_PRO_RESULT_IDLE;
  ctx->gp_mode = COMMAND_PRO_GP_MODE_NORMAL;
  ctx->deadline_tick = 0U;
  ctx->pp_1_dm_target = 0.0f;
  ctx->pp_2_dm_target = 0.0f;
  ctx->pp_3_dm_target = 0.0f;
  ctx->gp_1_dm_target = 0.0f;
  ctx->gp_2_dm_target = 0.0f;
  ctx->gp_3_dm_target = 0.0f;
  ctx->ring_index = 0U;
  ctx->ring_dm_target = 0.0f;
  ctx->gr_index = 0U;
  ctx->gr_release = false;
  ctx->transfer_mode = COMMAND_PRO_TRANSFER_NONE;
  ctx->transfer_source_index = 0U;
  ctx->transfer_target_index = 0U;
  ctx->transfer_source_lift_safe_position = TRANSFER_SOURCE_LIFT_SAFE_POSITION;
  ctx->pending_source_lift_safe_position = TRANSFER_SOURCE_LIFT_SAFE_POSITION;
}

/** 查询是否仍有机械动作占用执行器。 */
bool Command_Pro_Is_Busy(void)
{
  CommandActionContext_t *ctx = &command_action_context;

  /* 当前状态不是空闲状态，就表示某个高级命令还没有执行结束。 */
  return ctx->state != COMMAND_PRO_STATE_IDLE;
}

/** 读取原动作结果，不额外改变各命令的完成语义。 */
Command_Pro_Result_t Command_Pro_Get_Result(void)
{
  CommandActionContext_t *ctx = &command_action_context;

  return ctx->result;
}

/** 冻结后台斜坡、清除后续动作并急停；保留原停止成功返回值。 */
bool Command_Pro_Cancel(void)
{
  CommandActionContext_t *ctx = &command_action_context;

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
  ctx->pending_source_lift_safe_position = TRANSFER_SOURCE_LIFT_SAFE_POSITION;
  if ((ctx->state != COMMAND_PRO_STATE_IDLE) &&
      (ctx->result == COMMAND_PRO_RESULT_ACTIVE))
  {
    ctx->result = COMMAND_PRO_RESULT_CANCELED;
  }
  ctx->state = COMMAND_PRO_STATE_IDLE;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->deadline_tick = 0U;
  ctx->gr_release = false;
  ctx->transfer_mode = COMMAND_PRO_TRANSFER_NONE;
  ctx->transfer_source_index = 0U;
  ctx->transfer_target_index = 0U;
  return Arm_Emergency_Stop();
}

/** 只报告末件释放事件；离开仍需动作成功及区域安全判断。 */
bool Command_Pro_Final_Release_Complete(void)
{
  CommandActionContext_t *ctx = &command_action_context;

  return ctx->direct_work_handoff && ctx->final_release_complete;
}

bool Command_Pro_Final_Pick_Complete(void)
{
  CommandActionContext_t *ctx = &command_action_context;

  return ctx->direct_work_handoff && ctx->final_pick_complete;
}

/*============================== 原命令兼容入口：集中转发，具体动作在各职责模块 ==============================*/
/** 启动基础夹取；先开爪、下降、闭爪、再抬升，使用对应 g/p 等待配置。 */
bool Command_Claw_g(void)
{
  return CommandAction_Claw_g(&command_action_context);
}

/** 启动基础夹取；先开爪、下降、闭爪、再抬升，使用对应 g/p 等待配置。 */
bool Command_Claw_p(void)
{
  return CommandAction_Claw_p(&command_action_context);
}

/** 启动指定转盘槽位放置，拒绝覆盖正在执行的动作。 */
bool Command_Pp_1(void)
{
  return CommandAction_Pp_1(&command_action_context);
}

/** 启动指定转盘槽位放置，拒绝覆盖正在执行的动作。 */
bool Command_Pp_2(void)
{
  return CommandAction_Pp_2(&command_action_context);
}

/** 启动指定转盘槽位放置，拒绝覆盖正在执行的动作。 */
bool Command_Pp_3(void)
{
  return CommandAction_Pp_3(&command_action_context);
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool Command_Gp_1(void)
{
  return CommandAction_Gp_1(&command_action_context);
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool Command_Gp_2(void)
{
  return CommandAction_Gp_2(&command_action_context);
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool Command_Gp_3(void)
{
  return CommandAction_Gp_3(&command_action_context);
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool Command_Gp_1_G(void)
{
  return CommandAction_Gp_1_G(&command_action_context);
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool Command_Gp_1_M(void)
{
  return CommandAction_Gp_1_M(&command_action_context);
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool Command_Gp_2_G(void)
{
  return CommandAction_Gp_2_G(&command_action_context);
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool Command_Gp_2_M(void)
{
  return CommandAction_Gp_2_M(&command_action_context);
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool Command_Gp_3_G(void)
{
  return CommandAction_Gp_3_G(&command_action_context);
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool Command_Gp_3_M(void)
{
  return CommandAction_Gp_3_M(&command_action_context);
}

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool Command_Ring_1_G(void)
{
  return CommandAction_Ring_1_G(&command_action_context);
}

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool Command_Ring_1_M(void)
{
  return CommandAction_Ring_1_M(&command_action_context);
}

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool Command_Ring_2_G(void)
{
  return CommandAction_Ring_2_G(&command_action_context);
}

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool Command_Ring_2_M(void)
{
  return CommandAction_Ring_2_M(&command_action_context);
}

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool Command_Ring_3_G(void)
{
  return CommandAction_Ring_3_G(&command_action_context);
}

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool Command_Ring_3_M(void)
{
  return CommandAction_Ring_3_M(&command_action_context);
}

/** 登记下一源位；仅在当前机械安全回缩后启动预取。 */
bool Command_Pro_Queue_Next_Source(bool turntable_source, uint8_t source_index)
{
  return CommandAction_Queue_Next_Source(&command_action_context, turntable_source, source_index);
}

bool Command_Pro_Set_Transfer_Source_Lift_Safe_Position(uint32_t position)
{
  return CommandAction_Set_Transfer_Source_Lift_Safe_Position(
      &command_action_context, position);
}

/** 启动转盘到圆环搬运，RT_M 使用堆叠释放规则。 */
bool Command_Rt(uint8_t source_slot, uint8_t target_ring)
{
  return CommandAction_Rt(&command_action_context, source_slot, target_ring);
}

/** 启动转盘到圆环搬运，RT_M 使用堆叠释放规则。 */
bool Command_Rt_M(uint8_t source_slot, uint8_t target_ring)
{
  return CommandAction_Rt_M(&command_action_context, source_slot, target_ring);
}

/** 为末次暂存登记行驶交接；与下一源位预取互斥。 */
bool Command_Pro_Set_Travel_Handoff(float travel_dm_target)
{
  return CommandAction_Set_Travel_Handoff(&command_action_context, travel_dm_target);
}

/** 启动圆环到转盘搬运，保持独立源位与目标位。 */
bool Command_Rg(uint8_t source_ring, uint8_t target_slot)
{
  return CommandAction_Rg(&command_action_context, source_ring, target_slot);
}

/** 末次圆环回收使用行驶交接，安全收尾后允许后台达妙继续运行。 */
bool Command_Rg_Final(uint8_t source_ring, uint8_t target_slot, float travel_dm_target)
{
  return CommandAction_Rg_Final(&command_action_context, source_ring, target_slot, travel_dm_target);
}

/** 从指定圆环取物，再放回对应转盘槽位。 */
bool Command_Gr_1(void)
{
  return CommandAction_Gr_1(&command_action_context);
}

/** 从指定圆环取物，再放回对应转盘槽位。 */
bool Command_Gr_2(void)
{
  return CommandAction_Gr_2(&command_action_context);
}

/** 从指定圆环取物，再放回对应转盘槽位。 */
bool Command_Gr_3(void)
{
  return CommandAction_Gr_3(&command_action_context);
}

/** 启动原料组合动作：Claw,p 后接对应 pp 放置，使用原料专用等待。 */
bool Command_P1(void)
{
  return CommandAction_P1(&command_action_context);
}

/** 启动原料组合动作：Claw,p 后接对应 pp 放置，使用原料专用等待。 */
bool Command_P2(void)
{
  return CommandAction_P2(&command_action_context);
}

/** 启动原料组合动作：Claw,p 后接对应 pp 放置，使用原料专用等待。 */
bool Command_P3(void)
{
  return CommandAction_P3(&command_action_context);
}

/** 末次原料抓取保留释放事件与安全收尾分离，登记行驶达妙目标。 */
bool Command_P3_Final(float travel_dm_target)
{
  return CommandAction_P3_Final(&command_action_context, travel_dm_target);
}

/** 启动基础组合动作：Claw,g 后接对应 pp 放置。 */
bool Command_G1(void)
{
  return CommandAction_G1(&command_action_context);
}

/** 启动基础组合动作：Claw,g 后接对应 pp 放置。 */
bool Command_G2(void)
{
  return CommandAction_G2(&command_action_context);
}

/** 启动基础组合动作：Claw,g 后接对应 pp 放置。 */
bool Command_G3(void)
{
  return CommandAction_G3(&command_action_context);
}

/** 按原顺序执行达妙、升降、伸缩归位并打开夹爪。 */
bool Command_End(void)
{
  return CommandAction_End(&command_action_context);
}

/*============================== 周期分发：每轮只消费一个原状态，立即续跑沿用同一 tick ==============================*/
static bool CommandAction_Dispatch(CommandActionContext_t *ctx, uint32_t now)
{
  Command_Pro_State_t state = ctx->state;

  if (state == COMMAND_PRO_STATE_IDLE)
  {
    ctx->follow_state = COMMAND_PRO_STATE_IDLE;
    return false;
  }
  if ((state >= CLAW_G_STATE_OPEN) && (state <= CLAW_P_STATE_WAIT_LIFT_UP))
  {
    return CommandActionClaw_Process(ctx, now);
  }
  if ((state >= PP_1_STATE_LIFT_HOME) && (state <= PP_3_STATE_WAIT_RESET))
  {
    return CommandActionPlace_Process(ctx, now);
  }
  if ((state >= GP_1_STATE_LIFT_HOME) && (state <= GP_3_STATE_WAIT_RESET))
  {
    return CommandActionPick_Process(ctx, now);
  }
  if ((state >= GR_PICK_STATE_OPEN) && (state <= GR_PICK_STATE_WAIT_LIFT_UP))
  {
    return CommandActionRing_Process(ctx, now);
  }
  if ((state >= TRANSFER_STATE_SOURCE_HOME) && (state <= TRANSFER_STATE_WAIT_RESET_DM))
  {
    return CommandActionTransfer_Process(ctx, now);
  }
  if ((state >= RING_STATE_LIFT_SAFE) && (state <= RING_STATE_WAIT_RESET_DM))
  {
    return CommandActionRing_Process(ctx, now);
  }
  if ((state >= P1_STATE_CLAW_P) && (state <= END_OPEN))
  {
    return CommandActionCombo_Process(ctx, now);
  }
  /* 非法状态沿用原空闲回退，周期末继续执行活动结果失败兜底。 */
  ctx->state = COMMAND_PRO_STATE_IDLE;
  return false;
}

/** 同周期内完成原有的等待到期→下发动作和跨模块接续；不加入额外延时。 */
void Command_Pro_Process(void)
{
  CommandActionContext_t *ctx = &command_action_context;
  uint32_t now = HAL_GetTick();
  bool process_next_state = true;

  while (process_next_state)
  {
    process_next_state = CommandAction_Dispatch(ctx, now);
  }

  /* 沿用原兜底：活动命令进入空闲却没有发布终态时，结果必须为失败。 */
  if ((ctx->state == COMMAND_PRO_STATE_IDLE) &&
      (ctx->result == COMMAND_PRO_RESULT_ACTIVE))
  {
    ctx->result = COMMAND_PRO_RESULT_FAILED;
  }
}
