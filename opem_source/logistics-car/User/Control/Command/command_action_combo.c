/*============================== 组合编排：P1/P2/P3、G1/G2/G3 与 End ==============================*/
#include "command_action_internal.h"

/** 启动原料组合动作：Claw,p 后接对应 pp 放置，使用原料专用等待。 */
bool CommandAction_P1(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* p1 按顺序执行 Claw,p 和 pp,1。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->direct_work_handoff = false;
  ctx->final_pick_complete = false;
  ctx->final_travel_target_pending = false;
  ctx->result = COMMAND_PRO_RESULT_ACTIVE;
  ctx->state = P1_STATE_CLAW_P;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动原料组合动作：Claw,p 后接对应 pp 放置，使用原料专用等待。 */
bool CommandAction_P2(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* p2 按顺序执行 Claw,p 和 pp,2。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->direct_work_handoff = false;
  ctx->final_pick_complete = false;
  ctx->final_travel_target_pending = false;
  ctx->result = COMMAND_PRO_RESULT_ACTIVE;
  ctx->state = P2_STATE_CLAW_P;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动原料组合动作：Claw,p 后接对应 pp 放置，使用原料专用等待。 */
bool CommandAction_P3(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* p3 按顺序执行 Claw,p 和 pp,3。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->direct_work_handoff = false;
  ctx->final_pick_complete = false;
  ctx->final_travel_target_pending = false;
  ctx->result = COMMAND_PRO_RESULT_ACTIVE;
  ctx->state = P3_STATE_CLAW_P;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 末次原料抓取保留释放事件与安全收尾分离，登记行驶达妙目标。 */
bool CommandAction_P3_Final(CommandActionContext_t *ctx, float travel_dm_target)
{
  if (!isfinite(travel_dm_target) ||
      travel_dm_target < COMMAND_CONTROL_DM_POSITION_MIN ||
      travel_dm_target > COMMAND_CONTROL_DM_POSITION_MAX) return false;
  bool started = CommandAction_P3(ctx);
  if (started)
  {
    ctx->direct_work_handoff = true;
    ctx->final_pick_complete = false;
    ctx->final_release_complete = false;
    ctx->final_travel_target_pending = false;
    ctx->travel_dm_target = travel_dm_target;
  }
  return started;
}

/** 启动基础组合动作：Claw,g 后接对应 pp 放置。 */
bool CommandAction_G1(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* g1 按顺序执行 Claw,g 和 pp,1。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = G1_STATE_CLAW_G;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动基础组合动作：Claw,g 后接对应 pp 放置。 */
bool CommandAction_G2(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* g2 按顺序执行 Claw,g 和 pp,2。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = G2_STATE_CLAW_G;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动基础组合动作：Claw,g 后接对应 pp 放置。 */
bool CommandAction_G3(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* g3 按顺序执行 Claw,g 和 pp,3。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = G3_STATE_CLAW_G;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 按原顺序执行达妙、升降、伸缩归位并打开夹爪。 */
bool CommandAction_End(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* End 按原顺序归位达妙、升降和伸缩，再张开夹爪。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = END_DM_TO_0;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 推进组合动作与归位的一个原有状态；true 表示同周期立即续跑，false 表示等待下一周期。 */
bool CommandActionCombo_Process(CommandActionContext_t *ctx, uint32_t now)
{
  bool process_next_state = false;

  switch (ctx->state)
  {
    case END_DM_TO_0:
      /* 第一步：执行达妙归0动作。 */
      if (!Command_Control_Set_Dm_Target_Position(END_DM_POSITION))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }

      ctx->deadline_tick = now + END_DM_WAIT_MS;
      ctx->state = END_UP_TO_0;
      break;

    case END_UP_TO_0:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      /* 第二步：执行升降归0动作。 */
      if (!Arm_Lift_To(END_UP_POSITION))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now + END_UP_WAIT_MS;
      ctx->state = END_PU_TO_0;
      break;

    case END_PU_TO_0:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      /* 第三步：执行伸缩归0动作。 */
      if (!Arm_Extend_To(END_PU_POSITION))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now + END_PU_WAIT_MS;
      ctx->state = END_OPEN;
      break;

    case END_OPEN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      /* 第四步：打开夹爪并结束归位流程。 */
      Steer_Claw_Open();

      ctx->deadline_tick = now + END_OPEN_WAIT_MS;
      ctx->state = COMMAND_PRO_STATE_IDLE;
      break;
    case P1_STATE_CLAW_P:
      /* 第一步：启动 Claw,p 动作。 */
      ctx->follow_state = P1_STATE_PP_1;
      ctx->state = CLAW_P_STATE_OPEN;
      process_next_state = true;
      break;

    case P1_STATE_PP_1:
      /* 第二步：Claw,p 完成后启动 pp,1 动作。 */
      ctx->follow_state = P1_STATE_FINISH;
      ctx->state = PP_1_STATE_LIFT_HOME;
      process_next_state = true;
      break;

    case P1_STATE_FINISH:
      /* p1 组合动作已完成，夹爪状态由 pp,1 的最终复位步骤决定。 */
      ctx->result = COMMAND_PRO_RESULT_SUCCEEDED;
      ctx->state = COMMAND_PRO_STATE_IDLE;
      break;
    case P2_STATE_CLAW_P:
      /* 第一步：启动 Claw,p 动作。 */
      ctx->follow_state = P2_STATE_PP_2;
      ctx->state = CLAW_P_STATE_OPEN;
      process_next_state = true;
      break;

    case P2_STATE_PP_2:
      /* 第二步：Claw,p 完成后启动 pp,2 动作。 */
      ctx->follow_state = P2_STATE_FINISH;
      ctx->state = PP_2_STATE_LIFT_HOME;
      process_next_state = true;
      break;

    case P2_STATE_FINISH:
      /* p2 组合动作已完成，夹爪状态由 pp,2 的最终复位步骤决定。 */
      ctx->result = COMMAND_PRO_RESULT_SUCCEEDED;
      ctx->state = COMMAND_PRO_STATE_IDLE;
      break;
    case P3_STATE_CLAW_P:
      /* 第一步：启动 Claw,p 动作。 */
      ctx->follow_state = P3_STATE_PP_3;
      ctx->state = CLAW_P_STATE_OPEN;
      process_next_state = true;
      break;

    case P3_STATE_PP_3:
      /* 第二步：Claw,p 完成后启动 pp,3 动作。 */
      ctx->follow_state = P3_STATE_FINISH;
      ctx->state = PP_3_STATE_LIFT_HOME;
      process_next_state = true;
      break;

    case P3_STATE_FINISH:
      /* p3 组合动作已完成，夹爪状态由 pp,3 的最终复位步骤决定。 */
      ctx->result = COMMAND_PRO_RESULT_SUCCEEDED;
      ctx->state = COMMAND_PRO_STATE_IDLE;
      break;
    case G1_STATE_CLAW_G:
      /* 第一步：启动 Claw,g 动作。 */
      ctx->follow_state = G1_STATE_PP_1;
      ctx->state = CLAW_G_STATE_OPEN;
      process_next_state = true;
      break;

    case G1_STATE_PP_1:
      /* 第二步：Claw,g 完成后启动 pp,1 动作。 */
      ctx->follow_state = G1_STATE_FINISH;
      ctx->state = PP_1_STATE_LIFT_HOME;
      process_next_state = true;
      break;

    case G1_STATE_FINISH:
      ctx->state = COMMAND_PRO_STATE_IDLE;
      break;
    case G2_STATE_CLAW_G:
      /* 第一步：启动 Claw,g 动作。 */
      ctx->follow_state = G2_STATE_PP_2;
      ctx->state = CLAW_G_STATE_OPEN;
      process_next_state = true;
      break;

    case G2_STATE_PP_2:
      /* 第二步：Claw,g 完成后启动 pp,2 动作。 */
      ctx->follow_state = G2_STATE_FINISH;
      ctx->state = PP_2_STATE_LIFT_HOME;
      process_next_state = true;
      break;

    case G2_STATE_FINISH:
      ctx->state = COMMAND_PRO_STATE_IDLE;
      break;
    case G3_STATE_CLAW_G:
      /* 第一步：启动 Claw,g 动作。 */
      ctx->follow_state = G3_STATE_PP_3;
      ctx->state = CLAW_G_STATE_OPEN;
      process_next_state = true;
      break;

    case G3_STATE_PP_3:
      /* 第二步：Claw,g 完成后启动 pp,3 动作。 */
      ctx->follow_state = G3_STATE_FINISH;
      ctx->state = PP_3_STATE_LIFT_HOME;
      process_next_state = true;
      break;

    case G3_STATE_FINISH:
      ctx->state = COMMAND_PRO_STATE_IDLE;
      break;
    default:
      break;
  }
  return process_next_state;
}
