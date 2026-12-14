/*============================== 基础夹取：Claw,g 与 Claw,p ==============================*/
#include "command_action_internal.h"

/** 启动基础夹取；先开爪、下降、闭爪、再抬升，使用对应 g/p 等待配置。 */
bool CommandAction_Claw_g(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* 只把状态设置为第一步，具体的 Open 动作由 Process 执行。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = CLAW_G_STATE_OPEN;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动基础夹取；先开爪、下降、闭爪、再抬升，使用对应 g/p 等待配置。 */
bool CommandAction_Claw_p(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* Claw,p 从自己的第一个状态开始，后续使用自己的动作参数。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = CLAW_P_STATE_OPEN;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 推进基础夹取的一个原有状态；true 表示同周期立即续跑，false 表示等待下一周期。 */
bool CommandActionClaw_Process(CommandActionContext_t *ctx, uint32_t now)
{
  bool process_next_state = false;

  switch (ctx->state)
  {
    case CLAW_G_STATE_OPEN:
      /* 第一步：抓取前使用完整 Open，确保夹爪处于完全张开状态。 */
      Steer_Claw_Open();

      /* 张爪后等待对应参数，让舵机运动到打开位置。 */
      ctx->deadline_tick = now + CLAW_G_CLAW_OPEN_WAIT_MS;
      ctx->state = CLAW_G_STATE_WAIT_OPEN;
      break;

    case CLAW_G_STATE_WAIT_OPEN:
      /* 300 ms 还没有到时，保持当前等待状态。 */
      if (!Command_Pro_Time_Reached(now,ctx->deadline_tick))
      {
        break;
      }

      /* 张爪等待完成，切换到下降动作，并在本次 Process 中继续执行。 */
      ctx->state = CLAW_G_STATE_LIFT_DOWN;
      process_next_state = true;
      break;

    case CLAW_G_STATE_LIFT_DOWN:
      /* 第二步：执行 Up,45500，升降机构下降到抓取高度。 */
      if (!Arm_Lift_To(CLAW_G_CLAW_DOWN_POSITION))
      {
        /* 基础命令发送失败时，立即结束整个高级命令。 */
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }

      /* 当前没有到位反馈，暂时按照预计时间等待下降完成。 */
      ctx->deadline_tick = now + CLAW_G_LIFT_DOWN_WAIT_MS;
      ctx->state = CLAW_G_STATE_WAIT_LIFT_DOWN;
      break;

    case CLAW_G_STATE_WAIT_LIFT_DOWN:
      /* 下降预计时间还没有结束时，不执行 Close。 */
      if (!Command_Pro_Time_Reached(now,ctx->deadline_tick))
      {
        break;
      }

      /* 下降等待完成，切换到关闭夹爪动作。 */
      ctx->state = CLAW_G_STATE_CLOSE;
      process_next_state = true;
      break;

    case CLAW_G_STATE_CLOSE:
      /* 第三步：执行 Close，关闭夹爪抓住物体。 */
      Steer_Claw_Close();

      /* 闭爪后等待对应参数，让夹爪完全闭合。 */
      ctx->deadline_tick = now + CLAW_G_CLAW_CLOSE_WAIT_MS;
      ctx->state = CLAW_G_STATE_WAIT_CLOSE;
      break;

    case CLAW_G_STATE_WAIT_CLOSE:
      /* 夹爪还没有完成闭合时，不发送上升命令。 */
      if (!Command_Pro_Time_Reached(now,ctx->deadline_tick))
      {
        break;
      }

      /* 闭爪等待完成，切换到上升动作。 */
      ctx->state = CLAW_G_STATE_LIFT_UP;
      process_next_state = true;
      break;

    case CLAW_G_STATE_LIFT_UP:
      /* 第四步：执行 Up,2500，升降机构回到安全高度。 */
      if (!Arm_Lift_To(CLAW_G_CLAW_RETURN_POSITION))
      {
        /* 基础命令发送失败时，立即结束整个高级命令。 */
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }

      /* 等待升降机构预计完成上升。 */
      ctx->deadline_tick = now + CLAW_G_LIFT_UP_WAIT_MS;
      ctx->state = CLAW_G_STATE_WAIT_LIFT_UP;
      break;

    case CLAW_G_STATE_WAIT_LIFT_UP:
      if (Command_Pro_Time_Reached(now,ctx->deadline_tick))
      {
        /* 如果存在组合命令，则继续执行组合命令的下一步。 */
        if (ctx->follow_state != COMMAND_PRO_STATE_IDLE)
        {
          ctx->state = ctx->follow_state;
          ctx->follow_state = COMMAND_PRO_STATE_IDLE;
          process_next_state = true;
        }
        else
        {
          /* 上升等待完成，Claw,g 命令全部执行结束。 */
          ctx->state = COMMAND_PRO_STATE_IDLE;
        }
      }
      break;
    case CLAW_P_STATE_OPEN:
      /* 第一步：抓取前使用完整 Open，确保夹爪处于完全张开状态。 */
      Steer_Claw_Open();

      /* 使用 Claw,p 自己的开夹爪等待参数。 */
      ctx->deadline_tick = now + CLAW_P_CLAW_OPEN_WAIT_MS;
      ctx->state = CLAW_P_STATE_WAIT_OPEN;
      break;

    case CLAW_P_STATE_WAIT_OPEN:
      if (!Command_Pro_Time_Reached(now,ctx->deadline_tick))
      {
        break;
      }

      /* 张爪等待完成，切换到 Claw,p 的下降动作。 */
      ctx->state = CLAW_P_STATE_LIFT_DOWN;
      process_next_state = true;
      break;

    case CLAW_P_STATE_LIFT_DOWN:
      /* 第二步：执行 Up,14000，下降到 Claw,p 对应高度。 */
      if (!Arm_Lift_To(CLAW_P_CLAW_DOWN_POSITION))
      {
        Command_Pro_Mark_Failed(ctx);
        break;
      }

      ctx->deadline_tick = now + Command_Pro_Raw_Wait(ctx, CLAW_P_LIFT_DOWN_WAIT_MS, RAW_PICK_DOWN_WAIT_MS);
      ctx->state = CLAW_P_STATE_WAIT_LIFT_DOWN;
      break;

    case CLAW_P_STATE_WAIT_LIFT_DOWN:
      if (!Command_Pro_Time_Reached(now,ctx->deadline_tick))
      {
        break;
      }

      /* 下降等待完成，切换到关闭夹爪动作。 */
      ctx->state = CLAW_P_STATE_CLOSE;
      process_next_state = true;
      break;

    case CLAW_P_STATE_CLOSE:
      /* 第三步：执行 Close。 */
      Steer_Claw_Close();

      ctx->deadline_tick = now + Command_Pro_Raw_Wait(ctx, CLAW_P_CLAW_CLOSE_WAIT_MS, RAW_PICK_CLOSE_WAIT_MS);
      ctx->state = CLAW_P_STATE_WAIT_CLOSE;
      break;

    case CLAW_P_STATE_WAIT_CLOSE:
      if (!Command_Pro_Time_Reached(now,ctx->deadline_tick))
      {
        break;
      }

      /* 闭爪等待完成，切换到 Claw,p 的上升动作。 */
      if (ctx->direct_work_handoff &&
          ctx->transfer_mode == COMMAND_PRO_TRANSFER_NONE)
      {
        ctx->final_pick_complete = true;
      }

      ctx->state = CLAW_P_STATE_LIFT_UP;
      process_next_state = true;
      break;

    case CLAW_P_STATE_LIFT_UP:
      /* P1/P3 后续要直接进入对应 pp 放置流程，先回到该槽位的安全高度；P2 保持 2500 pulse。 */
      uint32_t claw_return_position = CLAW_P_CLAW_RETURN_POSITION;
      if (ctx->follow_state == P1_STATE_PP_1)
      {
        claw_return_position = PP_1_HOME_POSITION;
      }
      else if (ctx->follow_state == P3_STATE_PP_3)
      {
        claw_return_position = PP_3_HOME_POSITION;
      }
      if (!Arm_Lift_To(claw_return_position))
      {
        Command_Pro_Mark_Failed(ctx);
        break;
      }

      ctx->deadline_tick = now + Command_Pro_Raw_Wait(ctx, CLAW_P_LIFT_UP_WAIT_MS, 0U);
      ctx->state = CLAW_P_STATE_WAIT_LIFT_UP;
      break;

    case CLAW_P_STATE_WAIT_LIFT_UP:
      if (Command_Pro_Time_Reached(now,ctx->deadline_tick))
      {
        /* 如果存在组合命令，则继续执行组合命令的下一步。 */
        if (ctx->follow_state != COMMAND_PRO_STATE_IDLE)
        {
          ctx->state = ctx->follow_state;
          ctx->follow_state = COMMAND_PRO_STATE_IDLE;
          process_next_state = true;
        }
        else
        {
          ctx->state = COMMAND_PRO_STATE_IDLE;
        }
      }
      break;
    default:
      break;
  }
  return process_next_state;
}
