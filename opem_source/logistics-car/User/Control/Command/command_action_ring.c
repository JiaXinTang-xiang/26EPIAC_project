/*============================== 圆环取放：Ring,g/m 与 gr 回收 ==============================*/
#include "command_action_internal.h"

/** 准备圆环释放模式，再进入对应转盘取物阶段。 */
bool Command_Ring_Start(CommandActionContext_t *ctx, uint8_t index, Command_Pro_Gp_Mode_t mode)
{
  if (CommandAction_IsBusy(ctx) || index < 1U || index > 3U) return false;
  ctx->result = COMMAND_PRO_RESULT_ACTIVE;
  ctx->ring_index = index;
  ctx->gp_mode = mode;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = index == 1U ? GP_1_STATE_LIFT_HOME :
                      (index == 2U ? GP_2_STATE_LIFT_HOME : GP_3_STATE_LIFT_HOME);
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool CommandAction_Ring_1_G(CommandActionContext_t *ctx)
{ return Command_Ring_Start(ctx, 1U, COMMAND_PRO_GP_MODE_RING_G); }

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool CommandAction_Ring_1_M(CommandActionContext_t *ctx)
{ return Command_Ring_Start(ctx, 1U, COMMAND_PRO_GP_MODE_RING_M); }

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool CommandAction_Ring_2_G(CommandActionContext_t *ctx)
{ return Command_Ring_Start(ctx, 2U, COMMAND_PRO_GP_MODE_RING_G); }

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool CommandAction_Ring_2_M(CommandActionContext_t *ctx)
{ return Command_Ring_Start(ctx, 2U, COMMAND_PRO_GP_MODE_RING_M); }

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool CommandAction_Ring_3_G(CommandActionContext_t *ctx)
{ return Command_Ring_Start(ctx, 3U, COMMAND_PRO_GP_MODE_RING_G); }

/** 从对应转盘槽位取物，再按指定圆环 g/m 姿态释放。 */
bool CommandAction_Ring_3_M(CommandActionContext_t *ctx)
{ return Command_Ring_Start(ctx, 3U, COMMAND_PRO_GP_MODE_RING_M); }

/** 准备圆环取物，再交接对应转盘放置。 */
bool Command_Gr_Start(CommandActionContext_t *ctx, uint8_t index)
{
  if (CommandAction_IsBusy(ctx) || index < 1U || index > 3U) return false;
  ctx->result = COMMAND_PRO_RESULT_ACTIVE;
  ctx->gr_index = index;
  ctx->gr_release = (index == 2U);
  ctx->follow_state = index == 1U ? PP_1_STATE_LIFT_HOME :
                             (index == 2U ? PP_2_STATE_LIFT_HOME : PP_3_STATE_LIFT_HOME);
  ctx->state = GR_PICK_STATE_OPEN;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 从指定圆环取物，再放回对应转盘槽位。 */
bool CommandAction_Gr_1(CommandActionContext_t *ctx)
{ return Command_Gr_Start(ctx, 1U); }

/** 从指定圆环取物，再放回对应转盘槽位。 */
bool CommandAction_Gr_2(CommandActionContext_t *ctx)
{ return Command_Gr_Start(ctx, 2U); }

/** 从指定圆环取物，再放回对应转盘槽位。 */
bool CommandAction_Gr_3(CommandActionContext_t *ctx)
{ return Command_Gr_Start(ctx, 3U); }

/** 推进圆环取放的一个原有状态；true 表示同周期立即续跑，false 表示等待下一周期。 */
bool CommandActionRing_Process(CommandActionContext_t *ctx, uint32_t now)
{
  bool process_next_state = false;

  switch (ctx->state)
  {
    case GR_PICK_STATE_OPEN:
      /* gr 取物开始时先完全打开夹爪，避免残留夹持状态影响本次动作。 */
      Steer_Claw_Open();
      ctx->deadline_tick = now + GR_PICK_CLAW_OPEN_WAIT_MS;
      ctx->state = GR_PICK_STATE_WAIT_OPEN;
      break;

    case GR_PICK_STATE_WAIT_OPEN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = GR_PICK_STATE_SET_POSITION;
      process_next_state = true;
      break;

    case GR_PICK_STATE_SET_POSITION:
      /* gr 取物使用 gp1/gp2/gp3 的达妙和伸缩位置。 */
      if (!Command_Transfer_Set_Ring_Position(ctx, ctx->gr_index))
      { ctx->state = COMMAND_PRO_STATE_IDLE; break; }
      ctx->state = GR_PICK_STATE_WAIT_DM;
      break;

    case GR_PICK_STATE_WAIT_DM:
      (void)DM_Position_Ramp(ctx->ring_dm_target);
      if (!DM_Position_Ramp_Is_At_Target(ctx->ring_dm_target)) break;
      ctx->deadline_tick = now + 150U;
      ctx->state = GR_PICK_STATE_LIFT_DOWN;
      break;

    case GR_PICK_STATE_LIFT_DOWN:
      /* 按新 gr 规则下降到 45500，而不是旧 p 命令的 20500。 */
      if (!Arm_Lift_To(GR_PICK_DOWN_POSITION))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now + GR_PICK_LIFT_DOWN_WAIT_MS;
      ctx->state = GR_PICK_STATE_WAIT_LIFT_DOWN;
      break;

    case GR_PICK_STATE_WAIT_LIFT_DOWN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = GR_PICK_STATE_CLOSE;
      process_next_state = true;
      break;

    case GR_PICK_STATE_CLOSE:
      Steer_Claw_Close();
      ctx->deadline_tick = now + GR_PICK_CLAW_CLOSE_WAIT_MS;
      ctx->state = GR_PICK_STATE_WAIT_CLOSE;
      break;

    case GR_PICK_STATE_WAIT_CLOSE:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = GR_PICK_STATE_LIFT_UP;
      process_next_state = true;
      break;

    case GR_PICK_STATE_LIFT_UP:
      if (!Arm_Lift_To(2500U))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now + GR_PICK_LIFT_UP_WAIT_MS;
      ctx->state = GR_PICK_STATE_WAIT_LIFT_UP;
      break;

    case GR_PICK_STATE_WAIT_LIFT_UP:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = ctx->follow_state;
      ctx->follow_state = COMMAND_PRO_STATE_IDLE;
      process_next_state = true;
      break;

    /* 独立转盘/圆环组合测试命令：来源位置与目标位置完全解耦。 */
    case RING_STATE_LIFT_SAFE:
      /* 夹取完成后，再次明确请求 2500 安全高度；只有等待该阶段
       * 完成后，RING_STATE_SET_POSITION 才会驱动达妙电机转位。 */
      if (!Arm_Lift_To(0U))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now + 800U;
      ctx->state = RING_STATE_WAIT_LIFT_SAFE;
      break;

    case RING_STATE_WAIT_LIFT_SAFE:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }
      ctx->state = RING_STATE_SET_POSITION;
      process_next_state = true;
      break;

    case RING_STATE_SET_POSITION:
      if (!Command_Transfer_Set_Ring_Position(ctx, ctx->ring_index))
      { ctx->state = COMMAND_PRO_STATE_IDLE; break; }
      ctx->state = RING_STATE_WAIT_DM;
      break;

    case RING_STATE_WAIT_DM:
      (void)DM_Position_Ramp(ctx->ring_dm_target);
      if (!DM_Position_Ramp_Is_At_Target(ctx->ring_dm_target)) break;
      ctx->deadline_tick = now + 150U;
      ctx->state = RING_STATE_WAIT_DM_DELAY;
      break;

    case RING_STATE_WAIT_DM_DELAY:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = RING_STATE_LIFT_DOWN;
      process_next_state = true;
      break;

    case RING_STATE_LIFT_DOWN:
      if (!Arm_Lift_To(ctx->gp_mode == COMMAND_PRO_GP_MODE_RING_G ? 45500U : 27000U))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now +
        (ctx->gp_mode == COMMAND_PRO_GP_MODE_RING_G ? 1500U : 500U);
      ctx->state = RING_STATE_WAIT_LIFT_DOWN;
      break;

    case RING_STATE_WAIT_LIFT_DOWN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = RING_STATE_OPEN;
      process_next_state = true;
      break;

    case RING_STATE_OPEN:
      Steer_Claw_Work_Open();
      ctx->deadline_tick = now + TURNTABLE_PLACE_CLAW_OPEN_WAIT_MS;
      ctx->state = RING_STATE_WAIT_OPEN;
      break;

    case RING_STATE_WAIT_OPEN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = RING_STATE_LIFT_RETURN;
      process_next_state = true;
      break;

    case RING_STATE_LIFT_RETURN:
      if (!Arm_Lift_To(2500U)) { ctx->state = COMMAND_PRO_STATE_IDLE; break; }
      ctx->deadline_tick = now + 800U;
      ctx->state = RING_STATE_WAIT_LIFT_RETURN;
      break;

    case RING_STATE_WAIT_LIFT_RETURN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = RING_STATE_RESET_EXTEND;
      process_next_state = true;
      break;

    case RING_STATE_RESET_EXTEND:
      if (!Arm_Extend_To(500U)) { ctx->state = COMMAND_PRO_STATE_IDLE; break; }
      ctx->deadline_tick = now + 300U;
      ctx->state = RING_STATE_WAIT_RESET_EXTEND;
      break;

    case RING_STATE_WAIT_RESET_EXTEND:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->ring_dm_target = 0.0f;
      ctx->state = RING_STATE_RESET_DM;
      process_next_state = true;
      break;

    case RING_STATE_RESET_DM:
      (void)DM_Position_Ramp(0.0f);
      ctx->deadline_tick = now + 1000U;
      ctx->state = RING_STATE_WAIT_RESET_DM;
      break;

    case RING_STATE_WAIT_RESET_DM:
      /* 等待期间持续推进达妙位置斜坡，避免首次调用落在发送间隔内后停止复位。 */
      (void)DM_Position_Ramp(0.0f);
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick) ||
          !DM_Position_Ramp_Is_At_Target(0.0f)) break;
      Steer_Claw_Open();
      ctx->gp_mode = COMMAND_PRO_GP_MODE_NORMAL;
      ctx->result = COMMAND_PRO_RESULT_SUCCEEDED;
      ctx->state = COMMAND_PRO_STATE_IDLE;
      break;

    default:
      break;
  }
  return process_next_state;
}
