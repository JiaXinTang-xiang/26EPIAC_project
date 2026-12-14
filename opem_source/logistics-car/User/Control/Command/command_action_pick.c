/*============================== 转盘取物：gp,1/2/3 及附加 g/m 释放 ==============================*/
#include "command_action_internal.h"

/*============================== 槽位参数映射：数值统一在 action_config.h 调整 ==============================*/
typedef struct
{
  Command_Pro_State_t first_state;                                                    // 本槽位首阶段；保持原枚举编号以兼容组合与圆环接续
  uint32_t return_position;                                                           // 取物前后的升降安全位置，单位 pulse
  uint32_t down_position;                                                             // 取物下降的升降位置，单位 pulse
  uint32_t extend_position;                                                           // 取物时的伸缩位置，单位 pulse
  float dm_position;                                                                  // 取物时的达妙目标，单位 rad
  uint32_t lift_home_wait_ms;                                                         // 初始安全升降的阶段等待，单位 ms
  uint32_t dm_wait_ms;                                                                // 达妙软件斜坡后的稳定等待，单位 ms
  uint32_t lift_down_wait_ms;                                                         // 取物下降的阶段等待，单位 ms
  uint32_t claw_close_wait_ms;                                                        // 夹取闭爪后的稳定等待，单位 ms
  uint32_t lift_up_wait_ms;                                                           // 取物及追加释放后的回升等待，单位 ms
  uint32_t reset_wait_ms;                                                             // 机构复位的阶段等待，单位 ms
  uint32_t extra_extend_position;                                                     // 追加释放前的伸缩位置，单位 pulse
  uint32_t extra_extend_wait_ms;                                                      // 追加伸出的阶段等待，单位 ms
  uint32_t g_down_position;                                                           // g 模式追加释放的升降位置，单位 pulse
  uint32_t g_lift_down_wait_ms;                                                       // g 模式追加下降的阶段等待，单位 ms
  uint32_t m_down_position;                                                           // m 模式追加释放的升降位置，单位 pulse
  uint32_t m_lift_down_wait_ms;                                                       // m 模式追加下降的阶段等待，单位 ms
  uint32_t extra_claw_open_wait_ms;                                                   // g/m 共用追加张爪等待，单位 ms
  uint32_t extra_return_position;                                                     // g/m 共用追加释放后返回位置，单位 pulse
} CommandPickProfile_t;

static const CommandPickProfile_t pick_profiles[] =
{
  /*============================== gp,1 槽位映射 ==============================*/
  {
    .first_state = GP_1_STATE_LIFT_HOME,                                              // 原槽位首阶段
    .return_position = GP_1_RETURN_POSITION,                                          // 取物前后的升降安全位置，单位 pulse
    .down_position = GP_1_DOWN_POSITION,                                              // 取物下降的升降位置，单位 pulse
    .extend_position = GP_1_EXTEND_POSITION,                                          // 取物时的伸缩位置，单位 pulse
    .dm_position = GP_1_DM_POSITION,                                                  // 取物时的达妙目标，单位 rad
    .lift_home_wait_ms = GP_1_LIFT_HOME_WAIT_MS,                                      // 初始安全升降的阶段等待，单位 ms
    .dm_wait_ms = GP_1_DM_WAIT_MS,                                                    // 达妙软件斜坡后的稳定等待，单位 ms
    .lift_down_wait_ms = GP_1_LIFT_DOWN_WAIT_MS,                                      // 取物下降的阶段等待，单位 ms
    .claw_close_wait_ms = GP_1_CLAW_CLOSE_WAIT_MS,                                    // 夹取闭爪后的稳定等待，单位 ms
    .lift_up_wait_ms = GP_1_LIFT_UP_WAIT_MS,                                          // 取物及追加释放后的回升等待，单位 ms
    .reset_wait_ms = GP_1_RESET_WAIT_MS,                                              // 机构复位的阶段等待，单位 ms
    .extra_extend_position = GP_1_EXTRA_EXTEND_POSITION,                              // 追加释放前的伸缩位置，单位 pulse
    .extra_extend_wait_ms = GP_1_EXTRA_EXTEND_WAIT_MS,                                // 追加伸出的阶段等待，单位 ms
    .g_down_position = GP_1_G_DOWN_POSITION,                                          // g 模式追加释放的升降位置，单位 pulse
    .g_lift_down_wait_ms = GP_1_G_LIFT_DOWN_WAIT_MS,                                  // g 模式追加下降的阶段等待，单位 ms
    .m_down_position = GP_1_M_DOWN_POSITION,                                          // m 模式追加释放的升降位置，单位 pulse
    .m_lift_down_wait_ms = GP_1_M_LIFT_DOWN_WAIT_MS,                                  // m 模式追加下降的阶段等待，单位 ms
    .extra_claw_open_wait_ms = GP_1_G_CLAW_OPEN_WAIT_MS,                              // g/m 共用追加张爪等待，单位 ms
    .extra_return_position = GP_1_G_RETURN_POSITION,                                  // g/m 共用追加释放后返回位置，单位 pulse
  },
  /*============================== gp,2 槽位映射 ==============================*/
  {
    .first_state = GP_2_STATE_LIFT_HOME,                                              // 原槽位首阶段
    .return_position = GP_2_RETURN_POSITION,                                          // 取物前后的升降安全位置，单位 pulse
    .down_position = GP_2_DOWN_POSITION,                                              // 取物下降的升降位置，单位 pulse
    .extend_position = GP_2_EXTEND_POSITION,                                          // 取物时的伸缩位置，单位 pulse
    .dm_position = GP_2_DM_POSITION,                                                  // 取物时的达妙目标，单位 rad
    .lift_home_wait_ms = GP_2_LIFT_HOME_WAIT_MS,                                      // 初始安全升降的阶段等待，单位 ms
    .dm_wait_ms = GP_2_DM_WAIT_MS,                                                    // 达妙软件斜坡后的稳定等待，单位 ms
    .lift_down_wait_ms = GP_2_LIFT_DOWN_WAIT_MS,                                      // 取物下降的阶段等待，单位 ms
    .claw_close_wait_ms = GP_2_CLAW_CLOSE_WAIT_MS,                                    // 夹取闭爪后的稳定等待，单位 ms
    .lift_up_wait_ms = GP_2_LIFT_UP_WAIT_MS,                                          // 取物及追加释放后的回升等待，单位 ms
    .reset_wait_ms = GP_2_RESET_WAIT_MS,                                              // 机构复位的阶段等待，单位 ms
    .extra_extend_position = GP_2_EXTRA_EXTEND_POSITION,                              // 追加释放前的伸缩位置，单位 pulse
    .extra_extend_wait_ms = GP_2_EXTRA_EXTEND_WAIT_MS,                                // 追加伸出的阶段等待，单位 ms
    .g_down_position = GP_2_G_DOWN_POSITION,                                          // g 模式追加释放的升降位置，单位 pulse
    .g_lift_down_wait_ms = GP_2_G_LIFT_DOWN_WAIT_MS,                                  // g 模式追加下降的阶段等待，单位 ms
    .m_down_position = GP_2_M_DOWN_POSITION,                                          // m 模式追加释放的升降位置，单位 pulse
    .m_lift_down_wait_ms = GP_2_M_LIFT_DOWN_WAIT_MS,                                  // m 模式追加下降的阶段等待，单位 ms
    .extra_claw_open_wait_ms = GP_2_G_CLAW_OPEN_WAIT_MS,                              // g/m 共用追加张爪等待，单位 ms
    .extra_return_position = GP_2_G_RETURN_POSITION,                                  // g/m 共用追加释放后返回位置，单位 pulse
  },
  /*============================== gp,3 槽位映射 ==============================*/
  {
    .first_state = GP_3_STATE_LIFT_HOME,                                              // 原槽位首阶段
    .return_position = GP_3_RETURN_POSITION,                                          // 取物前后的升降安全位置，单位 pulse
    .down_position = GP_3_DOWN_POSITION,                                              // 取物下降的升降位置，单位 pulse
    .extend_position = GP_3_EXTEND_POSITION,                                          // 取物时的伸缩位置，单位 pulse
    .dm_position = GP_3_DM_POSITION,                                                  // 取物时的达妙目标，单位 rad
    .lift_home_wait_ms = GP_3_LIFT_HOME_WAIT_MS,                                      // 初始安全升降的阶段等待，单位 ms
    .dm_wait_ms = GP_3_DM_WAIT_MS,                                                    // 达妙软件斜坡后的稳定等待，单位 ms
    .lift_down_wait_ms = GP_3_LIFT_DOWN_WAIT_MS,                                      // 取物下降的阶段等待，单位 ms
    .claw_close_wait_ms = GP_3_CLAW_CLOSE_WAIT_MS,                                    // 夹取闭爪后的稳定等待，单位 ms
    .lift_up_wait_ms = GP_3_LIFT_UP_WAIT_MS,                                          // 取物及追加释放后的回升等待，单位 ms
    .reset_wait_ms = GP_3_RESET_WAIT_MS,                                              // 机构复位的阶段等待，单位 ms
    .extra_extend_position = GP_3_EXTRA_EXTEND_POSITION,                              // 追加释放前的伸缩位置，单位 pulse
    .extra_extend_wait_ms = GP_3_EXTRA_EXTEND_WAIT_MS,                                // 追加伸出的阶段等待，单位 ms
    .g_down_position = GP_3_G_DOWN_POSITION,                                          // g 模式追加释放的升降位置，单位 pulse
    .g_lift_down_wait_ms = GP_3_G_LIFT_DOWN_WAIT_MS,                                  // g 模式追加下降的阶段等待，单位 ms
    .m_down_position = GP_3_M_DOWN_POSITION,                                          // m 模式追加释放的升降位置，单位 pulse
    .m_lift_down_wait_ms = GP_3_M_LIFT_DOWN_WAIT_MS,                                  // m 模式追加下降的阶段等待，单位 ms
    .extra_claw_open_wait_ms = GP_3_G_CLAW_OPEN_WAIT_MS,                              // g/m 共用追加张爪等待，单位 ms
    .extra_return_position = GP_3_G_RETURN_POSITION,                                  // g/m 共用追加释放后返回位置，单位 pulse
  },
};

/*============================== 阶段布局校验：防止槽位偏移变化导致跳错动作 ==============================*/
#define ASSERT_GP_STAGE(stage) \
  _Static_assert(GP_2_STATE_##stage - GP_2_STATE_LIFT_HOME == \
                 GP_1_STATE_##stage - GP_1_STATE_LIFT_HOME, "GP slot 2 stage layout"); \
  _Static_assert(GP_3_STATE_##stage - GP_3_STATE_LIFT_HOME == \
                 GP_1_STATE_##stage - GP_1_STATE_LIFT_HOME, "GP slot 3 stage layout")
ASSERT_GP_STAGE(LIFT_HOME);
ASSERT_GP_STAGE(WAIT_LIFT_HOME);
ASSERT_GP_STAGE(OPEN);
ASSERT_GP_STAGE(WAIT_DM);
ASSERT_GP_STAGE(WAIT_DM_DELAY);
ASSERT_GP_STAGE(LIFT_DOWN);
ASSERT_GP_STAGE(WAIT_LIFT_DOWN);
ASSERT_GP_STAGE(CLOSE);
ASSERT_GP_STAGE(WAIT_CLOSE);
ASSERT_GP_STAGE(LIFT_UP);
ASSERT_GP_STAGE(WAIT_LIFT_UP);
ASSERT_GP_STAGE(EXTRA_EXTEND);
ASSERT_GP_STAGE(WAIT_EXTRA_EXTEND);
ASSERT_GP_STAGE(EXTRA_LIFT_DOWN);
ASSERT_GP_STAGE(WAIT_EXTRA_LIFT_DOWN);
ASSERT_GP_STAGE(EXTRA_OPEN);
ASSERT_GP_STAGE(WAIT_EXTRA_OPEN);
ASSERT_GP_STAGE(EXTRA_LIFT_RETURN);
ASSERT_GP_STAGE(WAIT_EXTRA_LIFT_RETURN);
ASSERT_GP_STAGE(RESET);
ASSERT_GP_STAGE(WAIT_RESET);
#undef ASSERT_GP_STAGE

/** 把共用阶段转换回原槽位编号，外部接续仍能使用原枚举。 */
static Command_Pro_State_t CommandActionPick_State(const CommandPickProfile_t *profile,
                                                  Command_Pro_State_t common_state)
{
  return (Command_Pro_State_t)(profile->first_state + common_state - GP_1_STATE_LIFT_HOME);
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool CommandAction_Gp_1(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* 只把状态设置为第一步，具体动作由 Process 执行。 */
  ctx->gp_mode = COMMAND_PRO_GP_MODE_NORMAL;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = GP_1_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool CommandAction_Gp_2(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* 只把状态设置为第一步，具体动作由 Process 执行。 */
  ctx->gp_mode = COMMAND_PRO_GP_MODE_NORMAL;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = GP_2_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool CommandAction_Gp_3(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* 只把状态设置为第一步，具体动作由 Process 执行。 */
  ctx->gp_mode = COMMAND_PRO_GP_MODE_NORMAL;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = GP_3_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool CommandAction_Gp_1_G(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* gp1,g 独立执行完整取物流程，并在末尾执行地面放置动作。 */
  ctx->gp_mode = COMMAND_PRO_GP_MODE_G;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = GP_1_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool CommandAction_Gp_1_M(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* gp1,m 独立执行完整取物流程，并在末尾下降到中间高度。 */
  ctx->gp_mode = COMMAND_PRO_GP_MODE_M;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = GP_1_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool CommandAction_Gp_2_G(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* gp2,g 独立执行完整取物流程，并在末尾执行地面放置动作。 */
  ctx->gp_mode = COMMAND_PRO_GP_MODE_G;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = GP_2_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool CommandAction_Gp_2_M(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* gp2,m 独立执行完整取物流程，并在末尾下降到中间高度。 */
  ctx->gp_mode = COMMAND_PRO_GP_MODE_M;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = GP_2_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool CommandAction_Gp_3_G(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* gp3,g 独立执行完整取物流程，并在末尾执行地面放置动作。 */
  ctx->gp_mode = COMMAND_PRO_GP_MODE_G;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = GP_3_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动指定转盘槽位取物；后缀模式决定是否追加 g/m 高度释放。 */
bool CommandAction_Gp_3_M(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* gp3,m 独立执行完整取物流程，并在末尾下降到中间高度。 */
  ctx->gp_mode = COMMAND_PRO_GP_MODE_M;
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = GP_3_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/*============================== 共用执行流程：按槽位表选择姿态与等待 ==============================*/
/** true 表示统一入口本周期继续分发；false 表示等待下一周期。 */
bool CommandActionPick_Process(CommandActionContext_t *ctx, uint32_t now)
{
  unsigned slot;
  const unsigned slot_count = sizeof(pick_profiles) / sizeof(pick_profiles[0]);
  float *const dm_targets[] = {&ctx->gp_1_dm_target, &ctx->gp_2_dm_target, &ctx->gp_3_dm_target};

  /* 先校验状态归属，再使用槽位目标；非本模块状态不产生任何机械动作。 */
  for (slot = 0U; slot < slot_count; ++slot)
  {
    if (ctx->state >= pick_profiles[slot].first_state &&
        ctx->state <= pick_profiles[slot].first_state + GP_1_STATE_WAIT_RESET - GP_1_STATE_LIFT_HOME)
    {
      break;
    }
  }
  if (slot == slot_count) return false;

  const CommandPickProfile_t *profile = &pick_profiles[slot];
  float *dm_target = dm_targets[slot];
  bool process_next_state = false;

  /* 只把 switch 键映射到槽位 1；上下文始终保存真实槽位的原阶段编号。 */
  switch (ctx->state - profile->first_state + GP_1_STATE_LIFT_HOME)
  {
    case GP_1_STATE_LIFT_HOME:
      /* 先回到本槽位取物安全高度，保留原阶段等待。 */
      if (!Arm_Lift_To(profile->return_position))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now + profile->lift_home_wait_ms;
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_LIFT_HOME);
      break;

    case GP_1_STATE_WAIT_LIFT_HOME:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_OPEN);
      process_next_state = true;
      break;

    case GP_1_STATE_OPEN:
      /* 第二步：打开夹爪、转盘转到位置 2，并设置伸缩和达妙目标。 */
      Steer_Claw_Work_Open();
      Steer_Turntable_Two();
      if (!Arm_Extend_To(profile->extend_position))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      *dm_target = profile->dm_position;
      /* 从自身转盘取物时，达妙斜坡与伸缩目标并行启动；下降前仍由
       * DM 到位和伸缩运动预算共同保护，避免机械臂抢跑。 */
      (void)DM_Position_Ramp(*dm_target);
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_DM);
      break;

    case GP_1_STATE_WAIT_DM:
      (void)DM_Position_Ramp(*dm_target);
      if (!DM_Position_Ramp_Is_At_Target(*dm_target))
      {
        break;
      }
      ctx->deadline_tick = now + profile->dm_wait_ms;
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_DM_DELAY);
      break;

    case GP_1_STATE_WAIT_DM_DELAY:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_LIFT_DOWN);
      process_next_state = true;
      break;

    case GP_1_STATE_LIFT_DOWN:
      /* 达妙软件斜坡和稳定等待结束后，下降到本槽位取物高度。 */
      if (Arm_Extend_Is_Motion_Pending())
      {
        break;
      }
      if (!Arm_Lift_To(profile->down_position))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now + profile->lift_down_wait_ms;
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_LIFT_DOWN);
      break;

    case GP_1_STATE_WAIT_LIFT_DOWN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_CLOSE);
      process_next_state = true;
      break;

    case GP_1_STATE_CLOSE:
      /* 第四步：执行 Close，夹取物块。 */
      Steer_Claw_Close();
      ctx->deadline_tick = now + profile->claw_close_wait_ms;
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_CLOSE);
      break;

    case GP_1_STATE_WAIT_CLOSE:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_LIFT_UP);
      process_next_state = true;
      break;

    case GP_1_STATE_LIFT_UP:
      /* 普通模式回到槽位安全高度；圆环模式保持原来的回零姿态。 */
      if ((ctx->gp_mode == COMMAND_PRO_GP_MODE_RING_G ||
           ctx->gp_mode == COMMAND_PRO_GP_MODE_RING_M) ?
          !Arm_Lift_To(0U) : !Arm_Lift_To(profile->return_position))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now + profile->lift_up_wait_ms;
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_LIFT_UP);
      break;

    case GP_1_STATE_WAIT_LIFT_UP:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }

      /* 普通及追加模式先复位；圆环模式交给圆环执行器继续。 */
      if (ctx->gp_mode == COMMAND_PRO_GP_MODE_RING_G ||
          ctx->gp_mode == COMMAND_PRO_GP_MODE_RING_M)
      {
        ctx->state = RING_STATE_LIFT_SAFE;
      }
      else
      {
        ctx->state = CommandActionPick_State(profile, GP_1_STATE_RESET);
      }
      process_next_state = true;
      break;

    case GP_1_STATE_EXTRA_EXTEND:
      /* 达妙和伸缩复位后，再伸出到本槽位的追加释放姿态。 */
      if (!Arm_Extend_To(profile->extra_extend_position))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now + profile->extra_extend_wait_ms;
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_EXTRA_EXTEND);
      break;

    case GP_1_STATE_WAIT_EXTRA_EXTEND:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_EXTRA_LIFT_DOWN);
      process_next_state = true;
      break;

    case GP_1_STATE_EXTRA_LIFT_DOWN:
      /* g/m 使用本槽位各自的追加释放高度和下降等待。 */
      if (ctx->gp_mode == COMMAND_PRO_GP_MODE_G)
      {
        if (!Arm_Lift_To(profile->g_down_position))
        {
          ctx->state = COMMAND_PRO_STATE_IDLE;
          break;
        }
      }
      else
      {
        if (!Arm_Lift_To(profile->m_down_position))
        {
          ctx->state = COMMAND_PRO_STATE_IDLE;
          break;
        }
      }

      if (ctx->gp_mode == COMMAND_PRO_GP_MODE_G)
      {
        ctx->deadline_tick = now + profile->g_lift_down_wait_ms;
      }
      else
      {
        ctx->deadline_tick = now + profile->m_lift_down_wait_ms;
      }
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_EXTRA_LIFT_DOWN);
      break;

    case GP_1_STATE_WAIT_EXTRA_LIFT_DOWN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }

      /* 追加下降等待结束后，g/m 都进入释放阶段。 */
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_EXTRA_OPEN);
      process_next_state = true;
      break;

    case GP_1_STATE_EXTRA_OPEN:
      /* g/m 沿用共用的追加张爪等待，来源仍是 G_CLAW_OPEN_WAIT_MS。 */
      /* 追加放置阶段使用 Work_Open；流程末尾再使用完整 Open。 */
      Steer_Claw_Work_Open();
      ctx->deadline_tick = now + profile->extra_claw_open_wait_ms;
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_EXTRA_OPEN);
      break;

    case GP_1_STATE_WAIT_EXTRA_OPEN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }

      ctx->state = CommandActionPick_State(profile, GP_1_STATE_EXTRA_LIFT_RETURN);
      process_next_state = true;
      break;

    case GP_1_STATE_EXTRA_LIFT_RETURN:
      /* g/m 共用追加返回高度和抬升等待，不在此重复复位达妙与伸缩。 */
      if (!Arm_Lift_To(profile->extra_return_position))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->deadline_tick = now + profile->lift_up_wait_ms;
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_EXTRA_LIFT_RETURN);
      break;

    case GP_1_STATE_WAIT_EXTRA_LIFT_RETURN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }
      /* 追加释放回升结束后，完整张爪并恢复普通模式。 */
      Steer_Claw_Open();
      ctx->gp_mode = COMMAND_PRO_GP_MODE_NORMAL;
      ctx->state = COMMAND_PRO_STATE_IDLE;
      process_next_state = true;
      break;

    case GP_1_STATE_RESET:
      /* 先启动达妙与伸缩复位，普通取物在复位后完整张爪收尾。 */
      if (!Arm_Extend_To(0U))
      {
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }

      *dm_target = 0.0f;
      ctx->deadline_tick = now + profile->reset_wait_ms;
      ctx->state = CommandActionPick_State(profile, GP_1_STATE_WAIT_RESET);
      break;

    case GP_1_STATE_WAIT_RESET:
      (void)DM_Position_Ramp(*dm_target);
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick) ||
          !DM_Position_Ramp_Is_At_Target(*dm_target))
      {
        break;
      }
      /* 追加下降保留达妙软件斜坡完成及复位等待双重门禁。 */
      if (ctx->gp_mode != COMMAND_PRO_GP_MODE_NORMAL)
      {
        ctx->state = CommandActionPick_State(profile, GP_1_STATE_EXTRA_EXTEND);
        process_next_state = true;
      }
      else
      {
        /* 普通取物复位结束；保留原结果与同周期续跑语义。 */
        Steer_Claw_Open();
        ctx->state = COMMAND_PRO_STATE_IDLE;
      }
      break;
    default:
      break;
  }
  return process_next_state;
}
