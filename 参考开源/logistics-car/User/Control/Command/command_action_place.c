/*============================== 转盘放置：pp,1/2/3 与末件安全交接 ==============================*/
#include "command_action_internal.h"
#include <stdio.h>

/*============================== 槽位参数映射：数值统一在 action_config.h 调整 ==============================*/
typedef struct
{
  Command_Pro_State_t first_state;                                                    // 本槽位首阶段；保持原枚举编号以兼容组合与圆环接续
  uint32_t home_position;                                                             // 开始动作时的升降安全位置，单位 pulse
  uint32_t return_position;                                                           // 物料放入槽位后返回的升降安全位置，单位 pulse
  uint32_t preopen_position;                                                          // 释放物块的升降位置，单位 pulse
  uint32_t extend_position;                                                           // 放置时的伸缩位置，单位 pulse
  float dm_position;                                                                  // 放置时的达妙目标，单位 rad
  uint32_t lift_home_wait_ms;                                                         // 初始安全升降的阶段等待，单位 ms
  uint32_t dm_wait_ms;                                                                // 达妙软件斜坡后的稳定等待，单位 ms
  uint32_t lift_preopen_wait_ms;                                                      // 下降至释放位置的阶段等待，单位 ms
  uint32_t claw_open_wait_ms;                                                         // 释放张爪后的稳定等待，单位 ms
  uint32_t lift_return_wait_ms;                                                       // 返回安全高度的阶段等待，单位 ms
  uint32_t reset_wait_ms;                                                             // 机构复位的阶段等待，单位 ms
  uint32_t raw_dm_wait_ms;                                                            // 原料模式的达妙稳定等待，单位 ms
  void (*set_turntable)(void);                                                        // 本槽位放置使用的转盘舵机姿态
  bool release_with_work_open;                                                        // 原槽位 2 专用工作开度与 gr_release 清理策略
  bool allow_travel_handoff;                                                          // 原槽位 3 专用末件交接策略
} CommandPlaceProfile_t;

static const CommandPlaceProfile_t place_profiles[] =
{
  /*============================== pp,1 槽位映射 ==============================*/
  {
    .first_state = PP_1_STATE_LIFT_HOME,                                              // 原槽位首阶段
    .home_position = PP_1_HOME_POSITION,                                              // 开始动作时的升降安全位置，单位 pulse
    .return_position = PP_1_RETURN_POSITION,                                          // 物料放入槽位 1 后返回的升降安全位置，单位 pulse
    .preopen_position = PP_1_PREOPEN_POSITION,                                        // 释放物块的升降位置，单位 pulse
    .extend_position = PP_1_EXTEND_POSITION,                                          // 放置时的伸缩位置，单位 pulse
    .dm_position = PP_1_DM_POSITION,                                                  // 放置时的达妙目标，单位 rad
    .lift_home_wait_ms = PP_1_LIFT_HOME_WAIT_MS,                                      // 初始安全升降的阶段等待，单位 ms
    .dm_wait_ms = PP_1_DM_WAIT_MS,                                                    // 达妙软件斜坡后的稳定等待，单位 ms
    .lift_preopen_wait_ms = PP_1_LIFT_PREOPEN_WAIT_MS,                                // 下降至释放位置的阶段等待，单位 ms
    .claw_open_wait_ms = PP_1_CLAW_OPEN_WAIT_MS,                                      // 释放张爪后的稳定等待，单位 ms
    .lift_return_wait_ms = PP_1_LIFT_RETURN_WAIT_MS,                                  // 返回安全高度的阶段等待，单位 ms
    .reset_wait_ms = PP_1_RESET_WAIT_MS,                                              // 机构复位的阶段等待，单位 ms
    .raw_dm_wait_ms = PP_1_DM_WAIT_MS,                                                // 原料模式的斜坡后等待；仅槽位 2 使用专用值，单位 ms
    .set_turntable = Steer_Turntable_One,                                             // 放置时的转盘舵机姿态
    .release_with_work_open = false,                                                  // 仅槽位 2 在 gr_release 时使用工作开度并在独立收尾清标志
    .allow_travel_handoff = false,                                                    // 仅槽位 3 支持末件释放事件和行驶目标后台交接
  },
  /*============================== pp,2 槽位映射 ==============================*/
  {
    .first_state = PP_2_STATE_LIFT_HOME,                                              // 原槽位首阶段
    .home_position = PP_2_HOME_POSITION,                                              // 开始动作时的升降安全位置，单位 pulse
    .return_position = PP_2_RETURN_POSITION,                                          // 物料放入槽位 2 后返回的升降安全位置，单位 pulse
    .preopen_position = PP_2_PREOPEN_POSITION,                                        // 释放物块的升降位置，单位 pulse
    .extend_position = PP_2_EXTEND_POSITION,                                          // 放置时的伸缩位置，单位 pulse
    .dm_position = PP_2_DM_POSITION,                                                  // 放置时的达妙目标，单位 rad
    .lift_home_wait_ms = PP_2_LIFT_HOME_WAIT_MS,                                      // 初始安全升降的阶段等待，单位 ms
    .dm_wait_ms = PP_2_DM_WAIT_MS,                                                    // 达妙软件斜坡后的稳定等待，单位 ms
    .lift_preopen_wait_ms = PP_2_LIFT_PREOPEN_WAIT_MS,                                // 下降至释放位置的阶段等待，单位 ms
    .claw_open_wait_ms = PP_2_CLAW_OPEN_WAIT_MS,                                      // 释放张爪后的稳定等待，单位 ms
    .lift_return_wait_ms = PP_2_LIFT_RETURN_WAIT_MS,                                  // 返回安全高度的阶段等待，单位 ms
    .reset_wait_ms = PP_2_RESET_WAIT_MS,                                              // 机构复位的阶段等待，单位 ms
    .raw_dm_wait_ms = RAW_PICK_P2_DM_SETTLE_WAIT_MS,                                  // 原料模式的斜坡后等待；仅槽位 2 使用专用值，单位 ms
    .set_turntable = Steer_Turntable_One,                                             // 放置时的转盘舵机姿态
    .release_with_work_open = true,                                                   // 仅槽位 2 在 gr_release 时使用工作开度并在独立收尾清标志
    .allow_travel_handoff = false,                                                    // 仅槽位 3 支持末件释放事件和行驶目标后台交接
  },
  /*============================== pp,3 槽位映射 ==============================*/
  {
    .first_state = PP_3_STATE_LIFT_HOME,                                              // 原槽位首阶段
    .home_position = PP_3_HOME_POSITION,                                              // 开始动作时的升降安全位置，单位 pulse
    .return_position = PP_3_RETURN_POSITION,                                          // 物料放入槽位 3 后返回的升降安全位置，单位 pulse
    .preopen_position = PP_3_PREOPEN_POSITION,                                        // 释放物块的升降位置，单位 pulse
    .extend_position = PP_3_EXTEND_POSITION,                                          // 放置时的伸缩位置，单位 pulse
    .dm_position = PP_3_DM_POSITION,                                                  // 放置时的达妙目标，单位 rad
    .lift_home_wait_ms = PP_3_LIFT_HOME_WAIT_MS,                                      // 初始安全升降的阶段等待，单位 ms
    .dm_wait_ms = PP_3_DM_WAIT_MS,                                                    // 达妙软件斜坡后的稳定等待，单位 ms
    .lift_preopen_wait_ms = PP_3_LIFT_PREOPEN_WAIT_MS,                                // 下降至释放位置的阶段等待，单位 ms
    .claw_open_wait_ms = PP_3_CLAW_OPEN_WAIT_MS,                                      // 释放张爪后的稳定等待，单位 ms
    .lift_return_wait_ms = PP_3_LIFT_RETURN_WAIT_MS,                                  // 返回安全高度的阶段等待，单位 ms
    .reset_wait_ms = PP_3_RESET_WAIT_MS,                                              // 机构复位的阶段等待，单位 ms
    .raw_dm_wait_ms = PP_3_DM_WAIT_MS,                                                // 原料模式的斜坡后等待；仅槽位 2 使用专用值，单位 ms
    .set_turntable = Steer_Turntable_Two,                                             // 放置时的转盘舵机姿态
    .release_with_work_open = false,                                                  // 仅槽位 2 在 gr_release 时使用工作开度并在独立收尾清标志
    .allow_travel_handoff = true,                                                     // 仅槽位 3 支持末件释放事件和行驶目标后台交接
  },
};

/*============================== 阶段布局校验：防止槽位偏移变化导致跳错动作 ==============================*/
#define ASSERT_PP_STAGE(stage) \
  _Static_assert(PP_2_STATE_##stage - PP_2_STATE_LIFT_HOME == \
                 PP_1_STATE_##stage - PP_1_STATE_LIFT_HOME, "PP slot 2 stage layout"); \
  _Static_assert(PP_3_STATE_##stage - PP_3_STATE_LIFT_HOME == \
                 PP_1_STATE_##stage - PP_1_STATE_LIFT_HOME, "PP slot 3 stage layout")
ASSERT_PP_STAGE(LIFT_HOME);
ASSERT_PP_STAGE(WAIT_LIFT_HOME);
ASSERT_PP_STAGE(SET_TARGET);
ASSERT_PP_STAGE(WAIT_DM);
ASSERT_PP_STAGE(WAIT_DM_DELAY);
ASSERT_PP_STAGE(LIFT_PREOPEN);
ASSERT_PP_STAGE(WAIT_LIFT_PREOPEN);
ASSERT_PP_STAGE(OPEN);
ASSERT_PP_STAGE(WAIT_OPEN);
ASSERT_PP_STAGE(LIFT_RETURN);
ASSERT_PP_STAGE(WAIT_LIFT_RETURN);
ASSERT_PP_STAGE(RESET);
ASSERT_PP_STAGE(WAIT_RESET);
#undef ASSERT_PP_STAGE

/** 把共用阶段转换回原槽位编号，外部接续仍能使用原枚举。 */
static Command_Pro_State_t CommandActionPlace_State(const CommandPlaceProfile_t *profile,
                                                   Command_Pro_State_t common_state)
{
  return (Command_Pro_State_t)(profile->first_state + common_state - PP_1_STATE_LIFT_HOME);
}

/** 启动指定转盘槽位放置，拒绝覆盖正在执行的动作。 */
bool CommandAction_Pp_1(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* 只把状态设置为第一步，具体动作由 Process 执行。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = PP_1_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动指定转盘槽位放置，拒绝覆盖正在执行的动作。 */
bool CommandAction_Pp_2(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* 只把状态设置为第一步，具体动作由 Process 执行。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->gr_release = false;
  ctx->state = PP_2_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 启动指定转盘槽位放置，拒绝覆盖正在执行的动作。 */
bool CommandAction_Pp_3(CommandActionContext_t *ctx)
{
  if (CommandAction_IsBusy(ctx))
  {
    /* 其他高级命令正在执行时，不允许覆盖当前状态。 */
    return false;
  }

  /* 只把状态设置为第一步，具体动作由 Process 执行。 */
  ctx->follow_state = COMMAND_PRO_STATE_IDLE;
  ctx->state = PP_3_STATE_LIFT_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/*============================== 共用执行流程：按槽位表选择姿态与等待 ==============================*/
/** true 表示统一入口本周期继续分发；false 表示等待下一周期。 */
bool CommandActionPlace_Process(CommandActionContext_t *ctx, uint32_t now)
{
  unsigned slot;
  const unsigned slot_count = sizeof(place_profiles) / sizeof(place_profiles[0]);
  float *const dm_targets[] = {&ctx->pp_1_dm_target, &ctx->pp_2_dm_target, &ctx->pp_3_dm_target};

  /* 先校验状态归属，再使用槽位目标；非本模块状态不产生任何机械动作。 */
  for (slot = 0U; slot < slot_count; ++slot)
  {
    if (ctx->state >= place_profiles[slot].first_state &&
        ctx->state <= place_profiles[slot].first_state + PP_1_STATE_WAIT_RESET - PP_1_STATE_LIFT_HOME)
    {
      break;
    }
  }
  if (slot == slot_count) return false;

  const CommandPlaceProfile_t *profile = &place_profiles[slot];
  float *dm_target = dm_targets[slot];
  bool process_next_state = false;

  /* 只把 switch 键映射到槽位 1；上下文始终保存真实槽位的原阶段编号。 */
  switch (ctx->state - profile->first_state + PP_1_STATE_LIFT_HOME)
  {
    case PP_1_STATE_LIFT_HOME:
      /* 先回到本槽位安全高度；等待同时受升降运动预算门禁约束。 */
      if (!Arm_Lift_To(profile->home_position))
      {
        Command_Pro_Mark_Failed(ctx);
        break;
      }

      ctx->deadline_tick = now + profile->lift_home_wait_ms;
      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_WAIT_LIFT_HOME);
      break;

    case PP_1_STATE_WAIT_LIFT_HOME:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }

      /* 安全高度到达后，同时设置转盘、伸缩和达妙目标。 */
      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_SET_TARGET);
      process_next_state = true;
      break;

    case PP_1_STATE_SET_TARGET:
      profile->set_turntable();
      if (!Arm_Extend_To(profile->extend_position))
      {
        Command_Pro_Mark_Failed(ctx);
        break;
      }

      *dm_target = profile->dm_position;
      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_WAIT_DM);
      break;

    case PP_1_STATE_WAIT_DM:
      (void)DM_Position_Ramp(*dm_target);
      if (!DM_Position_Ramp_Is_At_Target(*dm_target))
      {
        break;
      }

      ctx->deadline_tick = now + Command_Pro_Raw_Wait(ctx, profile->dm_wait_ms, profile->raw_dm_wait_ms);
      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_WAIT_DM_DELAY);
      break;

    case PP_1_STATE_WAIT_DM_DELAY:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }

      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_LIFT_PREOPEN);
      process_next_state = true;
      break;

    case PP_1_STATE_LIFT_PREOPEN:
      if (Command_Pro_Is_Raw_Pick(ctx) && Arm_Extend_Is_Motion_Pending()) break;
      /* 原料模式先确认伸缩运动预算结束，再下降到本槽位释放高度。 */
      if (!Arm_Lift_To(profile->preopen_position))
      {
        Command_Pro_Mark_Failed(ctx);
        break;
      }

      ctx->deadline_tick = now + Command_Pro_Raw_Wait(ctx, profile->lift_preopen_wait_ms, RAW_PICK_PLACE_DOWN_WAIT_MS);
      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_WAIT_LIFT_PREOPEN);
      break;

    case PP_1_STATE_WAIT_LIFT_PREOPEN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }

      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_OPEN);
      process_next_state = true;
      break;

    case PP_1_STATE_OPEN:
      /* 槽位 2 的 gr 回收使用工作开度；其他放置仍完全张开。 */
      /* pp,1/2/3 放到自身转盘后先半开，达妙回零确认后再完全张开。 */
      Steer_Claw_Work_Open();
      ctx->deadline_tick = now + Command_Pro_Raw_Wait(ctx, profile->claw_open_wait_ms, RAW_PICK_CLAW_WAIT_MS);
      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_WAIT_OPEN);
      break;

    case PP_1_STATE_WAIT_OPEN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }

      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_LIFT_RETURN);
      process_next_state = true;
      break;

    case PP_1_STATE_LIFT_RETURN:
      /* 释放后回到本槽位安全高度，原料模式沿用专用返回等待。 */
      if (!Arm_Lift_To(profile->return_position))
      {
        Command_Pro_Mark_Failed(ctx);
        break;
      }

      /* 末件张爪等待结束后报告释放事件；安全离开仍须等待后续升降与回缩。 */
      if (profile->allow_travel_handoff)
      {
        ctx->final_release_complete = ctx->direct_work_handoff;
        if (ctx->direct_work_handoff)
        {
          printf("[FINAL RELEASE] tick=%lu p3, lift returning\r\n", (unsigned long)now);
        }
      }
      ctx->deadline_tick = now + Command_Pro_Raw_Wait(ctx, profile->lift_return_wait_ms, 0U);
      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_WAIT_LIFT_RETURN);
      break;

    case PP_1_STATE_WAIT_LIFT_RETURN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }

      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_RESET);
      process_next_state = true;
      break;

    case PP_1_STATE_RESET:
      /* 第五步：启动达妙、伸缩复位；复位完成后再执行最后的完整 Open。 */
      if (!Arm_Extend_To(0U))
      {
        Command_Pro_Mark_Failed(ctx);
        break;
      }

      *dm_target = (profile->allow_travel_handoff && ctx->direct_work_handoff) ? ctx->travel_dm_target : 0.0f;
      ctx->deadline_tick = now + profile->reset_wait_ms;
      ctx->state = CommandActionPlace_State(profile, PP_1_STATE_WAIT_RESET);
      break;

    case PP_1_STATE_WAIT_RESET:
      if (profile->allow_travel_handoff && ctx->direct_work_handoff)
      {
        /* 先满足升降/回缩安全条件，再交给后台达妙服务；不等待行驶转角完成。 */
        if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
        if (!Command_Control_Set_Dm_Target_Position(*dm_target))
        {
          Command_Pro_Mark_Failed(ctx);
          break;
        }
        Steer_Turntable_Three();
        Steer_Claw_Open();
        ctx->direct_work_handoff = false;
        ctx->final_release_complete = false;
        ctx->follow_state = COMMAND_PRO_STATE_IDLE;
        ctx->result = COMMAND_PRO_RESULT_SUCCEEDED;
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      (void)DM_Position_Ramp(*dm_target);
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick) ||
          !DM_Position_Ramp_Is_At_Target(*dm_target))
      {
        break;
      }

      /* 伸缩、达妙复位全部完成后，最后将夹爪完全打开。 */
      Steer_Claw_Open();
      if (profile->allow_travel_handoff) ctx->direct_work_handoff = false;

      if (ctx->follow_state != COMMAND_PRO_STATE_IDLE)
      {
        ctx->state = ctx->follow_state;
        ctx->follow_state = COMMAND_PRO_STATE_IDLE;
        process_next_state = true;
      }
      else
      {
        if (ctx->result == COMMAND_PRO_RESULT_ACTIVE)
        {
          ctx->result = COMMAND_PRO_RESULT_SUCCEEDED;
        }
        if (profile->release_with_work_open) ctx->gr_release = false;
        ctx->state = COMMAND_PRO_STATE_IDLE;
      }
      break;
    default:
      break;
  }
  return process_next_state;
}
