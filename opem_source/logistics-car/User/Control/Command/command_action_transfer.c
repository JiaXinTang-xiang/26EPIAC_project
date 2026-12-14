/*============================== 搬运与堆叠：RT、RT_M、RG、预取和行驶交接 ==============================*/
#include "command_action_internal.h"
#include "../Mission/ring_target_mapper.h"
#include "../../Config/mission_config.h"

/* 摄像头公开只读接口；命令层只依赖快照，不访问相机私有状态。 */
bool Camera_Revice_GetRingResult(RingTargetVisionSample_t *result);
#include <stdio.h>

static uint32_t transfer_wait_reset_diag_tick;

static void Command_Transfer_Log_Reset_Wait(const CommandActionContext_t *ctx,
                                            uint32_t now,
                                            bool lift_pending,
                                            bool extend_pending,
                                            bool dm_at_target)
{
  if ((transfer_wait_reset_diag_tick != 0U) &&
      (uint32_t)(now - transfer_wait_reset_diag_tick) < 1000U)
    return;
  transfer_wait_reset_diag_tick = now;
  printf("[TRANSFER WAIT] tick=%lu state=%u mode=%u direct=%u final=%u "
         "travel_pending=%u lift_pending=%u extend_pending=%u dm_target=%.2f "
         "dm_at_target=%u deadline=%lu timeout=%lu result=%u\r\n",
         (unsigned long)now, (unsigned)ctx->state,
         (unsigned)ctx->transfer_mode, ctx->direct_work_handoff ? 1U : 0U,
         ctx->final_release_complete ? 1U : 0U,
         ctx->final_travel_target_pending ? 1U : 0U,
         lift_pending ? 1U : 0U, extend_pending ? 1U : 0U,
         (double)ctx->travel_dm_target, dm_at_target ? 1U : 0U,
         (unsigned long)ctx->deadline_tick,
         (unsigned long)ctx->transfer_handoff_timeout_tick,
         (unsigned)ctx->result);
}

/** RT/RT_M 从转盘取物，RG 从圆环取物。 */
bool Command_Transfer_UsesTurntableSource(CommandActionContext_t *ctx)
{
  return ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RT ||
         ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RT_M;
}

/** 只有 RT_M 使用堆叠释放高度和等待。 */
bool Command_Transfer_UsesStackRelease(CommandActionContext_t *ctx)
{
  return ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RT_M;
}

/** 下发升降目标；发送失败立即急停两轴，成功只表示命令发送成功。 */
bool Command_Transfer_Lift_To(const char *phase, uint32_t target)
{
  bool command_ok = Arm_Lift_To(target);
  /* 独立串口 RT/RG 没有区域执行器代为收尾，发送失败时立即停止两轴并使软件位置失效。 */
  if (!command_ok) (void)Arm_Emergency_Stop();
  printf("[TRANSFER LIFT] tick=%lu phase=%s target=%lu command_ok=%u wait=timer\r\n",
         (unsigned long)HAL_GetTick(), phase, (unsigned long)target, (unsigned)command_ok);
  return command_ok;
}

/** 校验并启动 RT/RT_M/RG，保持单动作控制权和源目标编号。 */
bool Command_Transfer_Start(CommandActionContext_t *ctx,
                            Command_Pro_Transfer_Mode_t mode,
                            uint8_t source_index,
                            uint8_t target_index)
{
  bool prefetched_source_matches =
      ctx->prefetched_source_valid &&
      ctx->prefetched_source_turntable ==
          (mode == COMMAND_PRO_TRANSFER_MODE_RT ||
           mode == COMMAND_PRO_TRANSFER_MODE_RT_M) &&
      ctx->prefetched_source_index == source_index;
  if (CommandAction_IsBusy(ctx) || source_index < 1U || source_index > 3U ||
      target_index < 1U || target_index > 3U)
  {
    return false;
  }
  transfer_wait_reset_diag_tick = 0U;
  if (!prefetched_source_matches)
  {
    Command_Control_Stop_Dm_Ramp();
    ctx->prefetched_source_valid = false;
    ctx->prefetched_source_turntable = false;
    ctx->prefetched_source_index = 0U;
  }
  ctx->result = COMMAND_PRO_RESULT_ACTIVE;
  ctx->transfer_mode = mode;
  ctx->transfer_source_index = source_index;
  ctx->transfer_target_index = target_index;
  ctx->transfer_source_lift_safe_position =
      ctx->pending_source_lift_safe_position;
  ctx->pending_source_lift_safe_position = TRANSFER_SOURCE_LIFT_SAFE_POSITION;
  ctx->direct_work_handoff = false;
  ctx->final_pick_complete = false;
  ctx->final_travel_target_pending = false;
  ctx->transfer_handoff_timeout_tick = 0U;
  ctx->next_source_valid = false;
  ctx->next_source_turntable = false;
  ctx->next_source_index = 0U;
  ctx->state = TRANSFER_STATE_SOURCE_HOME;
  ctx->deadline_tick = HAL_GetTick();
  return true;
}

/** 登记下一源位；仅在当前机械安全回缩后启动预取。 */
bool CommandAction_Queue_Next_Source(CommandActionContext_t *ctx,
                                     bool turntable_source,
                                     uint8_t source_index)
{
  if (!CommandAction_IsBusy(ctx) ||
      (ctx->transfer_mode != COMMAND_PRO_TRANSFER_MODE_RT &&
       ctx->transfer_mode != COMMAND_PRO_TRANSFER_MODE_RT_M &&
       ctx->transfer_mode != COMMAND_PRO_TRANSFER_MODE_RG) ||
      ctx->direct_work_handoff || source_index < 1U ||
      source_index > 3U)
  {
    return false;
  }
  ctx->next_source_valid = true;
  ctx->next_source_turntable = turntable_source;
  ctx->next_source_index = source_index;
  /* 下一源是圆环时，当前动作可能仍是 RT（粗加工第三件放完后
   * 立即切换到 RG）；此时也必须回到 RG 的中间安全高度，不能沿用
   * RT 的转盘安全高度，否则后续 RG 会再次插入多余的 2500 pulse。 */
  ctx->next_source_lift_safe_position = !turntable_source
      ? RG_NEXT_SOURCE_LIFT_POSITION
      : ctx->pending_source_lift_safe_position;
  ctx->next_source_lift_safe_position_valid = true;
  return true;
}

bool CommandAction_Set_Transfer_Source_Lift_Safe_Position(
    CommandActionContext_t *ctx, uint32_t position)
{
  if (position > ARM_LIFT_MAX_PULSES ||
      (CommandAction_IsBusy(ctx) &&
       (ctx->transfer_mode != COMMAND_PRO_TRANSFER_MODE_RT &&
        ctx->transfer_mode != COMMAND_PRO_TRANSFER_MODE_RT_M)))
  {
    return false;
  }
  ctx->pending_source_lift_safe_position = position;
  return true;
}

/** 按下一源类型和编号选择原配置中的达妙目标。 */
bool Command_Transfer_Select_Prefetch_Dm_Target(CommandActionContext_t *ctx,
                                                bool turntable_source,
                                                uint8_t source_index)
{
  if (turntable_source)
  {
    if (source_index == 1U) ctx->ring_dm_target = GP_1_DM_POSITION;
    else if (source_index == 2U) ctx->ring_dm_target = GP_2_DM_POSITION;
    else if (source_index == 3U) ctx->ring_dm_target = GP_3_DM_POSITION;
    else return false;
  }
  else
  {
    if (source_index == 1U) ctx->ring_dm_target = RING_1_DM_POSITION;
    else if (source_index == 2U) ctx->ring_dm_target = RING_2_DM_POSITION;
    else if (source_index == 3U) ctx->ring_dm_target = RING_3_DM_POSITION;
    else return false;
  }
  return true;
}

/** 在升降/回缩安全条件成立后将下一源位转交后台斜坡。 */
static void Command_Transfer_Get_Ring_Fixed_Target(uint8_t index,
                                                   float *dm,
                                                   uint32_t *extend);
static bool Command_Transfer_Try_Dynamic_Ring_Target(uint8_t index,
                                                     float fixed_dm,
                                                     uint32_t fixed_extend,
                                                     RingTargetMechanicalTarget_t *target);

bool Command_Transfer_Start_Prefetch(CommandActionContext_t *ctx)
{
  RingTargetMechanicalTarget_t dynamic_target;
  float fixed_dm;
  uint32_t fixed_extend;
  if (!ctx->next_source_valid ||
      !Command_Transfer_Select_Prefetch_Dm_Target(ctx,
          ctx->next_source_turntable, ctx->next_source_index))
  {
    return false;
  }
  if (ctx->next_source_turntable)
  {
    if (ctx->next_source_index == 1U) fixed_extend = GP_1_EXTEND_POSITION;
    else if (ctx->next_source_index == 2U) fixed_extend = GP_2_EXTEND_POSITION;
    else if (ctx->next_source_index == 3U) fixed_extend = GP_3_EXTEND_POSITION;
    else return false;
  }
  else
  {
    Command_Transfer_Get_Ring_Fixed_Target(ctx->next_source_index,
                                           &fixed_dm, &fixed_extend);
    if (Command_Transfer_Try_Dynamic_Ring_Target(ctx->next_source_index,
                                                 fixed_dm, fixed_extend,
                                                 &dynamic_target))
    {
      ctx->ring_dm_target = dynamic_target.dm;
      fixed_extend = dynamic_target.extend;
    }
  }
  ctx->prefetched_source_extend_position = fixed_extend;
  /* 调用前已满足原有升降/回缩安全条件，接着启动后台达妙目标。
   * 本次搬运报告成功后，MotorService 仍持续推进软件斜坡。 */
  if (!Command_Control_Set_Dm_Target_Position(ctx->ring_dm_target))
  {
    return false;
  }
  (void)DM_Position_Ramp(ctx->ring_dm_target);
  ctx->prefetched_source_valid = true;
  ctx->prefetched_source_turntable = ctx->next_source_turntable;
  ctx->prefetched_source_index = ctx->next_source_index;
  ctx->next_source_valid = false;
  return true;
}

static void Command_Transfer_Get_Ring_Fixed_Target(uint8_t index,
                                                   float *dm,
                                                   uint32_t *extend)
{
  if (index == 1U) { *dm = RING_1_DM_POSITION; *extend = RING_1_EXTEND_POSITION; }
  else if (index == 2U) { *dm = RING_2_DM_POSITION; *extend = RING_2_EXTEND_POSITION; }
  else { *dm = RING_3_DM_POSITION; *extend = RING_3_EXTEND_POSITION; }
}

static bool Command_Transfer_Try_Dynamic_Ring_Target(uint8_t index,
                                                     float fixed_dm,
                                                     uint32_t fixed_extend,
                                                     RingTargetMechanicalTarget_t *target)
{
  RingTargetVisionSample_t sample;
  RingTargetMapperConfig_t config = {
    .enabled = RING_TARGET_VISION_ENABLED,
    .min_confidence = RING_TARGET_VISION_MIN_CONFIDENCE,
    .max_stability_01px = RING_TARGET_VISION_MAX_STABILITY_01PX,
    .max_age_ms = RING_TARGET_VISION_MAX_AGE_MS,
    .reference_x_px = { RING_TARGET_VISION_R1_REFERENCE_X_PX,
                        RING_TARGET_VISION_R2_REFERENCE_X_PX,
                        RING_TARGET_VISION_R3_REFERENCE_X_PX },
    .reference_y_px = { RING_TARGET_VISION_R1_REFERENCE_Y_PX,
                        RING_TARGET_VISION_R2_REFERENCE_Y_PX,
                        RING_TARGET_VISION_R3_REFERENCE_Y_PX },
    .dm_per_x_px = RING_TARGET_VISION_DM_PER_X_PX,
    .dm_per_y_px = RING_TARGET_VISION_DM_PER_Y_PX,
    .extend_per_x_px = RING_TARGET_VISION_EXTEND_PER_X_PX,
    .extend_per_y_px = RING_TARGET_VISION_EXTEND_PER_Y_PX,
    .dm_min = RING_TARGET_VISION_DM_MIN,
    .dm_max = RING_TARGET_VISION_DM_MAX,
    .extend_min = RING_TARGET_VISION_EXTEND_MIN,
    .extend_max = RING_TARGET_VISION_EXTEND_MAX,
    .direct_enabled = RING_TARGET_VISION_DIRECT_ENABLED,
    .dm_bias = { RING_TARGET_VISION_R1_DM_BIAS,
                 RING_TARGET_VISION_R2_DM_BIAS,
                 RING_TARGET_VISION_R3_DM_BIAS },
    .dm_per_x_px_direct = { RING_TARGET_VISION_R1_DM_X,
                            RING_TARGET_VISION_R2_DM_X,
                            RING_TARGET_VISION_R3_DM_X },
    .dm_per_y_px_direct = { RING_TARGET_VISION_R1_DM_Y,
                            RING_TARGET_VISION_R2_DM_Y,
                            RING_TARGET_VISION_R3_DM_Y },
    .extend_bias = { RING_TARGET_VISION_R1_EXTEND_BIAS,
                     RING_TARGET_VISION_R2_EXTEND_BIAS,
                     RING_TARGET_VISION_R3_EXTEND_BIAS },
    .extend_per_x_px_direct = { RING_TARGET_VISION_R1_EXTEND_X,
                                RING_TARGET_VISION_R2_EXTEND_X,
                                RING_TARGET_VISION_R3_EXTEND_X },
    .extend_per_y_px_direct = { RING_TARGET_VISION_R1_EXTEND_Y,
                                RING_TARGET_VISION_R2_EXTEND_Y,
                                RING_TARGET_VISION_R3_EXTEND_Y }
  };

  if (!config.enabled || !Camera_Revice_GetRingResult(&sample)) return false;
  if (config.direct_enabled)
  {
    return RingTargetMapper_ComputeDirect(index, &sample, HAL_GetTick(),
                                          &config, target);
  }
  return RingTargetMapper_Compute(index, &sample, HAL_GetTick(), &config,
                                  fixed_dm, fixed_extend, target);
}

bool Command_Transfer_Set_Ring_Position(CommandActionContext_t *ctx, uint8_t index)
{
  float fixed_dm;
  uint32_t fixed_extend;
  RingTargetMechanicalTarget_t dynamic_target;

  if ((ctx == NULL) || (index < 1U) || (index > 3U)) return false;
  Command_Transfer_Get_Ring_Fixed_Target(index, &fixed_dm, &fixed_extend);
  ctx->ring_dm_target = fixed_dm;
  if (Command_Transfer_Try_Dynamic_Ring_Target(index, fixed_dm, fixed_extend,
                                               &dynamic_target))
  {
    ctx->ring_dm_target = dynamic_target.dm;
    fixed_extend = dynamic_target.extend;
  }
  return Arm_Extend_To(fixed_extend);
}

/** 按槽位/圆环和取放用途选择姿态，保留各分支的伸缩下发顺序。 */
bool Command_Transfer_Set_Position(CommandActionContext_t *ctx, uint8_t index, bool ring, bool gp)
{
  /* 预取阶段已经解析并下发了达妙目标；复用同一组伸缩目标，避免重复视觉计算。 */
  if (ctx->prefetched_source_valid &&
      ctx->prefetched_source_index == index &&
      ctx->prefetched_source_turntable == gp)
  {
    return Arm_Extend_To(ctx->prefetched_source_extend_position);
  }
  if (ring)
  {
    return Command_Transfer_Set_Ring_Position(ctx, index);
  }
  else if (gp)
  {
    if (index == 1U) { ctx->ring_dm_target = GP_1_DM_POSITION; return Arm_Extend_To(GP_1_EXTEND_POSITION); }
    if (index == 2U) { ctx->ring_dm_target = GP_2_DM_POSITION; return Arm_Extend_To(GP_2_EXTEND_POSITION); }
    if (index == 3U) { ctx->ring_dm_target = GP_3_DM_POSITION; return Arm_Extend_To(GP_3_EXTEND_POSITION); }
  }
  else
  {
    if (index == 1U) { ctx->ring_dm_target = PP_1_DM_POSITION; return Arm_Extend_To(PP_1_EXTEND_POSITION); }
    if (index == 2U) { ctx->ring_dm_target = PP_2_DM_POSITION; return Arm_Extend_To(PP_2_EXTEND_POSITION); }
    if (index == 3U) { ctx->ring_dm_target = PP_3_DM_POSITION; return Arm_Extend_To(PP_3_EXTEND_POSITION); }
  }
  return false;
}

/** 沿用转盘物理槽位映射，第三槽与其余槽采用不同转盘位置。 */
void Command_Transfer_Set_Turntable(uint8_t slot)
{
  /* 保持 pp,1/2/3 对应的原转盘物理位置映射。 */
  if (slot == 3U)
  {
    Steer_Turntable_Two();
  }
  else
  {
    Steer_Turntable_One();
  }
}

/** 启动转盘到圆环搬运，RT_M 使用堆叠释放规则。 */
bool CommandAction_Rt(CommandActionContext_t *ctx, uint8_t source_slot, uint8_t target_ring)
{
  return Command_Transfer_Start(ctx, COMMAND_PRO_TRANSFER_MODE_RT,
                                source_slot, target_ring);
}

/** 启动转盘到圆环搬运，RT_M 使用堆叠释放规则。 */
bool CommandAction_Rt_M(CommandActionContext_t *ctx, uint8_t source_slot, uint8_t target_ring)
{
  return Command_Transfer_Start(ctx, COMMAND_PRO_TRANSFER_MODE_RT_M,
                                source_slot, target_ring);
}

/** 为末次暂存登记行驶交接；与下一源位预取互斥。 */
bool CommandAction_Set_Travel_Handoff(CommandActionContext_t *ctx, float travel_dm_target)
{
  if (!isfinite(travel_dm_target) ||
      travel_dm_target < COMMAND_CONTROL_DM_POSITION_MIN ||
      travel_dm_target > COMMAND_CONTROL_DM_POSITION_MAX ||
      ctx->result != COMMAND_PRO_RESULT_ACTIVE ||
      (ctx->transfer_mode != COMMAND_PRO_TRANSFER_MODE_RT &&
       ctx->transfer_mode != COMMAND_PRO_TRANSFER_MODE_RT_M) ||
      ctx->direct_work_handoff || ctx->next_source_valid)
    return false;
  ctx->direct_work_handoff = true;
  ctx->final_pick_complete = false;
  ctx->final_release_complete = false;
  ctx->final_travel_target_pending = false;
  ctx->travel_dm_target = travel_dm_target;
  return true;
}

/** 启动圆环到转盘搬运，保持独立源位与目标位。 */
bool CommandAction_Rg(CommandActionContext_t *ctx, uint8_t source_ring, uint8_t target_slot)
{
  return Command_Transfer_Start(ctx, COMMAND_PRO_TRANSFER_MODE_RG,
                                source_ring, target_slot);
}

/** 末次圆环回收使用行驶交接，安全收尾后允许后台达妙继续运行。 */
bool CommandAction_Rg_Final(CommandActionContext_t *ctx,
                            uint8_t source_ring,
                            uint8_t target_slot,
                            float travel_dm_target)
{
  if (!isfinite(travel_dm_target) ||
      travel_dm_target < COMMAND_CONTROL_DM_POSITION_MIN ||
      travel_dm_target > COMMAND_CONTROL_DM_POSITION_MAX) return false;
  bool started = Command_Transfer_Start(ctx, COMMAND_PRO_TRANSFER_MODE_RG,
                                        source_ring, target_slot);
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

/* 仅达妙保留当前连续/末件节拍；升降和夹爪恢复提速前的等待分支。 */
static bool Command_Transfer_Continuous_Dm(const CommandActionContext_t *ctx)
{
  return ctx->next_source_valid || ctx->direct_work_handoff;
}

/** 推进组合搬运与堆叠的一个原有状态；true 表示同周期立即续跑，false 表示等待下一周期。 */
bool CommandActionTransfer_Process(CommandActionContext_t *ctx, uint32_t now)
{
  bool process_next_state = false;

  switch (ctx->state)
  {
    case TRANSFER_STATE_SOURCE_HOME:
      /* RT 与 RT_M 都从转盘取物，只有 RG 使用圆环取物姿态。 */
      if (Command_Transfer_UsesTurntableSource(ctx))
      {
        Steer_Claw_Work_Open();
      }
      else
      {
        Steer_Claw_Open();
      }
      /* 恢复提速前的安全高度衔接：仅原先匹配的安全预置可以跳过 HOME；
       * 堆叠零脉冲预置仍先完成原有 HOME 和等待，再进入夹取。 */
      bool prefetched_source_matches =
          ctx->prefetched_source_valid &&
          ctx->prefetched_source_turntable ==
              Command_Transfer_UsesTurntableSource(ctx) &&
          ctx->prefetched_source_index == ctx->transfer_source_index;
      bool prefetched_source_can_skip_home =
          prefetched_source_matches &&
          (!ctx->prefetched_source_turntable ||
           ctx->transfer_source_lift_safe_position >=
               TRANSFER_SOURCE_HOME_POSITION);
      if (prefetched_source_can_skip_home)
      {
        ctx->deadline_tick = now;
        ctx->state = TRANSFER_STATE_SOURCE_SET;
        process_next_state = true;
        break;
      }
      if (!Command_Transfer_Lift_To("source_home", 2500U))
      { Command_Pro_Mark_Failed(ctx); break; }
      ctx->deadline_tick = now + (ctx->next_source_valid
          ? TRANSFER_CONTINUOUS_HOME_WAIT_MS : 300U);
      ctx->state = TRANSFER_STATE_WAIT_SOURCE_HOME;
      break;

    case TRANSFER_STATE_WAIT_SOURCE_HOME:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = TRANSFER_STATE_SOURCE_SET;
      process_next_state = true;
      break;

    case TRANSFER_STATE_SOURCE_SET:
      /* 上一段连续搬运可能保留后台达妙目标；本段启动时
       * 先冻结旧后台斜坡，避免覆盖当前取物姿态。 */
      bool reuse_prefetched_source =
          ctx->prefetched_source_valid &&
          ctx->prefetched_source_turntable ==
              Command_Transfer_UsesTurntableSource(ctx) &&
          ctx->prefetched_source_index == ctx->transfer_source_index;
      if (!reuse_prefetched_source)
      {
        Command_Control_Stop_Dm_Ramp();
      }
      if (Command_Transfer_UsesTurntableSource(ctx))
      {
        /* gp,1/2/3 取自身转盘物块时，转盘统一置于状态 2。 */
        Steer_Turntable_Two();
        if (!Command_Transfer_Set_Position(ctx, ctx->transfer_source_index, false, true))
        { Command_Pro_Mark_Failed(ctx); break; }
      }
      else
      {
        if (!Command_Transfer_Set_Position(ctx, ctx->transfer_source_index, true, false))
        { Command_Pro_Mark_Failed(ctx); break; }
      }
      /* RT/RT_M 从自身转盘取物时，达妙斜坡与伸缩目标在同一状态启动；
       * 后续状态仍保留达妙、伸缩和升降的安全门槛。 */
      if (Command_Transfer_UsesTurntableSource(ctx))
      {
        (void)DM_Position_Ramp(ctx->ring_dm_target);
      }
      ctx->prefetched_source_valid = false;
      ctx->prefetched_source_turntable = false;
      ctx->prefetched_source_index = 0U;
      ctx->state = TRANSFER_STATE_SOURCE_WAIT_DM;
      break;

    case TRANSFER_STATE_SOURCE_WAIT_DM:
      (void)DM_Position_Ramp(ctx->ring_dm_target);
      if (!DM_Position_Ramp_Is_At_Target(ctx->ring_dm_target)) break;
      ctx->deadline_tick = now +
          (Command_Transfer_UsesTurntableSource(ctx)
           ? (Command_Transfer_Continuous_Dm(ctx)
              ? TRANSFER_CONTINUOUS_DM_SETTLE_WAIT_MS
              : TURNTABLE_PICK_DM_SETTLE_WAIT_MS) : 150U);
      ctx->state = TRANSFER_STATE_SOURCE_LIFT_DOWN;
      break;

    case TRANSFER_STATE_SOURCE_LIFT_DOWN:
      /* RT_M 沿用普通转盘取物的半开爪步骤，堆叠差异只作用于目标释放。 */
      /* 必须执行上一状态设置的等待，不能在下次 Process 中立即下降。 */
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      /* 达妙和伸缩可以并行启动，但夹取下降前必须确认伸缩已经到位。 */
      if (Arm_Extend_Is_Motion_Pending()) break;
      if (Command_Transfer_UsesTurntableSource(ctx))
      {
        /* 自身转盘取物：先半开夹爪，再下降到转盘高度。 */
        Steer_Claw_Work_Open();
      }
      if (!Command_Transfer_Lift_To("source_down", Command_Transfer_UsesTurntableSource(ctx)
                       ? TRANSFER_SOURCE_TURNTABLE_DOWN
                       : TRANSFER_SOURCE_RING_DOWN))
      { Command_Pro_Mark_Failed(ctx); break; }
      /* RT/RT_M 的转盘取物与原料区夹取共用下降后闭爪等待，避免到达
       * 转盘槽位后额外停留；RG 仍保留圆环取物自己的下降等待。 */
      ctx->deadline_tick = now + (ctx->next_source_valid
          ? 0U
          : (Command_Transfer_UsesTurntableSource(ctx)
             ? RAW_PICK_DOWN_WAIT_MS
             : TRANSFER_SOURCE_LIFT_DOWN_WAIT_MS));
      if (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG &&
          ctx->transfer_source_index <= 2U && ctx->next_source_valid)
        ctx->deadline_tick = now + RG_RING_12_DOWN_WAIT_MS;
      ctx->state = TRANSFER_STATE_SOURCE_WAIT_LIFT_DOWN;
      break;

    case TRANSFER_STATE_SOURCE_WAIT_LIFT_DOWN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = TRANSFER_STATE_SOURCE_CLOSE;
      process_next_state = true;
      break;

    case TRANSFER_STATE_SOURCE_CLOSE:
      Steer_Claw_Close();
      ctx->deadline_tick = now + (ctx->next_source_valid
          ? TRANSFER_CONTINUOUS_CLAW_WAIT_MS : TRANSFER_SOURCE_CLOSE_WAIT_MS);
      if (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG &&
          ctx->transfer_source_index <= 2U)
        ctx->deadline_tick = now + RG_RING_12_CLOSE_WAIT_MS;
      ctx->state = TRANSFER_STATE_SOURCE_WAIT_CLOSE;
      break;

    case TRANSFER_STATE_SOURCE_WAIT_CLOSE:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = TRANSFER_STATE_SOURCE_LIFT_SAFE;
      process_next_state = true;
      break;

    case TRANSFER_STATE_SOURCE_LIFT_SAFE:
      uint32_t source_safe_position =
          Command_Transfer_UsesTurntableSource(ctx)
              ? ctx->transfer_source_lift_safe_position
              : ((ctx->direct_work_handoff &&
                  ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG)
                  ? RG_FINAL_DEPARTURE_LIFT_POSITION
                  : TRANSFER_RING_SOURCE_LIFT_SAFE_POSITION);
      if (!Command_Transfer_Lift_To("source_safe", source_safe_position))
      { Command_Pro_Mark_Failed(ctx); break; }
      if (ctx->direct_work_handoff &&
          ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG)
      {
        /* RG 末件源圆环夹取完成不产生原料区的提前交接事件；
         * 粗加工离场必须等待自身转盘夹爪打开后的释放事件。 */
        ctx->final_pick_complete = false;
      }
      ctx->deadline_tick = now + (ctx->next_source_valid
          ? 0U
          : ((Command_Transfer_UsesTurntableSource(ctx) &&
              ctx->transfer_source_lift_safe_position !=
                  TRANSFER_SOURCE_LIFT_SAFE_POSITION)
              ? TRANSFER_SOURCE_LIFT_SAFE_SHORT_WAIT_MS
              : TRANSFER_SOURCE_LIFT_SAFE_WAIT_MS));
      ctx->state = TRANSFER_STATE_WAIT_SOURCE_LIFT_SAFE;
      break;

    case TRANSFER_STATE_WAIT_SOURCE_LIFT_SAFE:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = TRANSFER_STATE_TARGET_SET;
      process_next_state = true;
      break;

    case TRANSFER_STATE_TARGET_SET:
      if (Command_Transfer_UsesTurntableSource(ctx))
      {
        if (!Command_Transfer_Set_Position(ctx, ctx->transfer_target_index, true, false))
        { Command_Pro_Mark_Failed(ctx); break; }
      }
      else
      {
        Command_Transfer_Set_Turntable(ctx->transfer_target_index);
        if (!Command_Transfer_Set_Position(ctx, ctx->transfer_target_index, false, false))
        { Command_Pro_Mark_Failed(ctx); break; }
      }
      ctx->state = TRANSFER_STATE_TARGET_WAIT_DM;
      /* 源端已经抬升到安全高度，伸缩已下发；同周期启动达妙，
       * 后续仍等待伸缩和达妙稳定，避免单纯耗掉一个调度周期。 */
      process_next_state = true;
      break;

    case TRANSFER_STATE_TARGET_WAIT_DM:
      (void)DM_Position_Ramp(ctx->ring_dm_target);
      if (!DM_Position_Ramp_Is_At_Target(ctx->ring_dm_target)) break;
      ctx->deadline_tick = now + (Command_Transfer_Continuous_Dm(ctx)
          ? TRANSFER_CONTINUOUS_TARGET_DM_SETTLE_WAIT_MS
          : TRANSFER_TARGET_DM_SETTLE_WAIT_MS);
      ctx->state = TRANSFER_STATE_TARGET_LIFT_DOWN;
      break;

    case TRANSFER_STATE_TARGET_LIFT_DOWN:
      /* RG 连续搬运时，放料后的升降只抬到中间安全高度；下一次下降前
       * 必须确认该抬升动作已经结束，避免预取尚未完成时直接下压。 */
      if (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG &&
          ctx->next_source_valid && Arm_Lift_Is_Motion_Pending()) break;
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      /* 目标姿态的伸缩同样需要完成，才允许升降下降到释放高度。 */
      if (Arm_Extend_Is_Motion_Pending()) break;
      if (!Command_Transfer_Lift_To("target_down", Command_Transfer_UsesTurntableSource(ctx)
                       ? (Command_Transfer_UsesStackRelease(ctx)
                          ? TRANSFER_TARGET_RING_STACK_DOWN
                          : TRANSFER_TARGET_RING_DOWN)
                       : TRANSFER_TARGET_TURNTABLE_DOWN))
      { Command_Pro_Mark_Failed(ctx); break; }
      uint32_t target_down_wait_ms = TRANSFER_TARGET_LIFT_DOWN_WAIT_MS;
      if (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG)
        target_down_wait_ms = RG_TARGET_TURNTABLE_DOWN_WAIT_MS;
      ctx->deadline_tick = now + (ctx->next_source_valid
          ? 0U : target_down_wait_ms);
      if (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG &&
          ctx->transfer_target_index == 2U)
        ctx->deadline_tick = now + target_down_wait_ms;
      ctx->state = TRANSFER_STATE_TARGET_WAIT_LIFT_DOWN;
      break;

    case TRANSFER_STATE_TARGET_WAIT_LIFT_DOWN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = TRANSFER_STATE_TARGET_OPEN;
      process_next_state = true;
      break;

    case TRANSFER_STATE_TARGET_OPEN:
      Steer_Claw_Work_Open();
      ctx->deadline_tick = now + (ctx->next_source_valid
        ? TRANSFER_CONTINUOUS_CLAW_WAIT_MS
        : (Command_Transfer_UsesTurntableSource(ctx)
           ? TURNTABLE_PLACE_CLAW_OPEN_WAIT_MS : RG_PLACE_CLAW_OPEN_WAIT_MS));
      if (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RT_M)
        ctx->deadline_tick = now + STACK_PLACE_CLAW_OPEN_WAIT_MS;
      if (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG &&
          ctx->transfer_target_index == 2U)
        ctx->deadline_tick = now + RG_TURNTABLE_2_RELEASE_WAIT_MS;
      ctx->state = TRANSFER_STATE_TARGET_WAIT_OPEN;
      break;

    case TRANSFER_STATE_TARGET_WAIT_OPEN:
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick)) break;
      ctx->state = TRANSFER_STATE_TARGET_LIFT_RETURN;
      process_next_state = true;
      break;

    case TRANSFER_STATE_TARGET_LIFT_RETURN:
      uint32_t return_lift_position = 2500U;
      if (ctx->next_source_valid &&
          ctx->next_source_lift_safe_position_valid)
        return_lift_position = ctx->next_source_lift_safe_position;
      else if (ctx->direct_work_handoff &&
               ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG)
        return_lift_position = RG_FINAL_DEPARTURE_LIFT_POSITION;
      else if (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG)
        return_lift_position = RG_NEXT_SOURCE_LIFT_POSITION;
      if (!Command_Transfer_Lift_To("return_safe", return_lift_position))
      { Command_Pro_Mark_Failed(ctx); break; }
      if (ctx->direct_work_handoff)
      {
        ctx->final_release_complete = true;
        printf("[FINAL RELEASE] tick=%lu transfer, lift returning\r\n", (unsigned long)now);
        /* 通用计时门槛还要求升降 pending 清除；末件交接第一阶段单独保留
         * 墙上时钟超时，避免异常 pending 阻断后续超时处理。 */
        if (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG)
          ctx->transfer_handoff_timeout_tick =
              now + MISSION_AREA_DM_MOVE_TIMEOUT_MS;
      }
      /* RG 放回自身转盘的收尾等待与原料区 pp,1/2/3 保持一致；RT
       * 放置圆环仍使用搬运专用的目标回位等待。 */
      ctx->deadline_tick = now + (ctx->next_source_valid
          ? 0U
          : (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG
             ? PP_1_LIFT_RETURN_WAIT_MS
             : TRANSFER_TARGET_LIFT_RETURN_WAIT_MS));
      ctx->state = TRANSFER_STATE_WAIT_TARGET_LIFT_RETURN;
      break;

    case TRANSFER_STATE_WAIT_TARGET_LIFT_RETURN:
      /* RG 连续搬运在升降抬到中间安全高度的过程中就可以预置下一源；
       * 其他流程仍等待升降运动预算结束后再进入复位阶段。 */
      /* 末件回升阶段不能只调用 Command_Pro_Time_Reached()：该函数会把
       * pending 当作未到期条件，故此处先用独立截止时刻打破永久等待。 */
      if (ctx->direct_work_handoff &&
          ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG &&
          ctx->transfer_handoff_timeout_tick != 0U &&
          (int32_t)(now - ctx->transfer_handoff_timeout_tick) >= 0 &&
          Arm_Lift_Is_Motion_Pending())
      {
        printf("[TRANSFER TIMEOUT] tick=%lu RG handoff target lift pending\r\n",
               (unsigned long)now);
        Command_Pro_Mark_Failed(ctx);
        break;
      }
      if (ctx->next_source_valid)
      {
        /* 下一次达妙和伸缩目标必须等物块实际离开转盘；18000 pulse
         * 是机械净空门槛，不能只按软件计时预算放行。 */
        if (Arm_Lift_Is_Motion_Pending()) break;
        if ((int32_t)(now - ctx->deadline_tick) < 0) break;
      }
      else if (!Command_Pro_Time_Reached(now, ctx->deadline_tick))
      {
        break;
      }
      ctx->state = TRANSFER_STATE_RESET_EXTEND;
      process_next_state = true;
      break;

    case TRANSFER_STATE_RESET_EXTEND:
      if (ctx->next_source_valid)
      {
        /* 升降已回到安全高度后，先下发下一来源达妙目标，再启动伸缩轴；
         * 两者在同一状态周期内启动，且复用同一组视觉解析结果。 */
        if (!Command_Transfer_Start_Prefetch(ctx))
        {
          Command_Pro_Mark_Failed(ctx);
          break;
        }
        if (!Command_Transfer_Set_Position(
                ctx, ctx->prefetched_source_index,
                !ctx->prefetched_source_turntable,
                ctx->prefetched_source_turntable))
        {
          /* 达妙已经先启动时，伸缩下发失败必须立即撤销斜坡，避免机构
           * 只转达妙而未建立对应伸缩净空。 */
          Command_Control_Stop_Dm_Ramp();
          Command_Pro_Mark_Failed(ctx);
          break;
        }
      }
      else if (!Arm_Extend_To(0U))
      {
        Command_Pro_Mark_Failed(ctx);
        break;
      }
      ctx->deadline_tick = now +
          (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG
           ? PP_1_RESET_WAIT_MS : 300U);
      ctx->transfer_handoff_timeout_tick =
          (ctx->direct_work_handoff &&
           ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG)
              ? now + MISSION_AREA_DM_MOVE_TIMEOUT_MS : 0U;
      ctx->state = TRANSFER_STATE_WAIT_RESET_EXTEND;
      break;

    case TRANSFER_STATE_WAIT_RESET_EXTEND:
      /* 预置阶段达妙和伸缩必须真正并行：达妙斜坡在伸缩运动期间每周期
       * 继续推进，但只有两者都完成后才允许结束本次搬运。 */
      /* RG 末件离场改回 2500 pulse 后，不能再依赖升降长距离运动
       * 偶然覆盖伸缩复位等待；即使伸缩已经报告完成，也要保留 RG
       * 机构复位的最小等待，再把达妙和底盘交接给导航。 */
      bool rg_final_handoff_wait =
          ctx->direct_work_handoff &&
          ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG;
      bool lift_pending = Arm_Lift_Is_Motion_Pending();
      bool extend_pending = Arm_Extend_Is_Motion_Pending();
      bool dm_at_target = !rg_final_handoff_wait ||
          DM_Position_Ramp_Is_At_Target(ctx->travel_dm_target);
      if (rg_final_handoff_wait)
      {
        Command_Transfer_Log_Reset_Wait(ctx, now, lift_pending,
                                         extend_pending, dm_at_target);
        if (ctx->transfer_handoff_timeout_tick != 0U &&
            (int32_t)(now - ctx->transfer_handoff_timeout_tick) >= 0 &&
            (lift_pending || extend_pending))
        {
          printf("[TRANSFER TIMEOUT] tick=%lu RG handoff arm pending "
                 "lift=%u extend=%u\r\n",
                 (unsigned long)now, lift_pending ? 1U : 0U,
                 extend_pending ? 1U : 0U);
          Command_Pro_Mark_Failed(ctx);
          break;
        }
      }
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick) &&
          !ctx->prefetched_source_valid &&
          (!ctx->direct_work_handoff ||
           (rg_final_handoff_wait && !ctx->final_travel_target_pending))) break;
      if (ctx->prefetched_source_valid)
      {
        (void)DM_Position_Ramp(ctx->ring_dm_target);
        if (Arm_Extend_Is_Motion_Pending() ||
            !DM_Position_Ramp_Is_At_Target(ctx->ring_dm_target)) break;
      }
      else if ((ctx->next_source_valid || ctx->direct_work_handoff) &&
               Arm_Extend_Is_Motion_Pending()) break;
      /* RG 预取期间升降可能仍在中间高度运行；即使伸缩已经完成，
       * 也要等升降到位后才能结束本次动作并允许下一次下降。 */
      if (ctx->prefetched_source_valid && lift_pending) break;
      if (ctx->direct_work_handoff)
      {
        /* 满足原有抬升/回缩安全条件后，交接行驶达妙目标并切转盘行驶姿态；
         * 达妙软件斜坡可与路线行驶并行，不在此等待其结束。 */
        if (ctx->transfer_mode != COMMAND_PRO_TRANSFER_MODE_RG)
        {
          if (!Command_Control_Set_Dm_Target_Position(ctx->travel_dm_target))
          {
            Command_Pro_Mark_Failed(ctx);
            break;
          }
          Steer_Turntable_Three();
          Steer_Claw_Open();
          ctx->direct_work_handoff = false;
          ctx->final_release_complete = false;
          ctx->transfer_mode = COMMAND_PRO_TRANSFER_NONE;
          ctx->result = COMMAND_PRO_RESULT_SUCCEEDED;
          ctx->state = COMMAND_PRO_STATE_IDLE;
          break;
        }
        if (!ctx->final_travel_target_pending)
        {
          if (lift_pending ||
              extend_pending ||
              !Command_Control_Set_Dm_Target_Position(ctx->travel_dm_target))
          {
            if (!lift_pending && !extend_pending)
              Command_Pro_Mark_Failed(ctx);
            break;
          }
          /* Command_Pro remains busy during the final RG handoff, so
           * MotorService_Process() deliberately does not advance its
           * background DM ramp.  Advance this travel ramp here before
           * rotating the turntable; otherwise the turntable changes pose
           * while the route waits forever for the DM target. */
          if (!DM_Position_Ramp(ctx->travel_dm_target))
          {
            Command_Pro_Mark_Failed(ctx);
            break;
          }
          Steer_Turntable_Three();
          ctx->final_travel_target_pending = true;
          ctx->deadline_tick = now + MISSION_AREA_DM_MOVE_TIMEOUT_MS;
          break;
        }
        if (lift_pending || extend_pending)
          break;
        if (!DM_Position_Ramp(ctx->travel_dm_target))
        {
          Command_Pro_Mark_Failed(ctx);
          break;
        }
        if (DM_Position_Ramp_Is_At_Target(ctx->travel_dm_target))
        {
          ctx->final_travel_target_pending = false;
        }
        else if (Command_Pro_Time_Reached(now, ctx->deadline_tick))
        {
          Command_Pro_Mark_Failed(ctx);
          break;
        }
        else
        {
          break;
        }
        Steer_Claw_Open();
        ctx->direct_work_handoff = false;
        ctx->final_release_complete = false;
        ctx->transfer_mode = COMMAND_PRO_TRANSFER_NONE;
        ctx->result = COMMAND_PRO_RESULT_SUCCEEDED;
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      if (ctx->prefetched_source_valid)
      {
        ctx->transfer_mode = COMMAND_PRO_TRANSFER_NONE;
        ctx->result = COMMAND_PRO_RESULT_SUCCEEDED;
        ctx->state = COMMAND_PRO_STATE_IDLE;
        break;
      }
      ctx->ring_dm_target = 0.0f;
      ctx->state = TRANSFER_STATE_RESET_DM;
      process_next_state = true;
      break;

    case TRANSFER_STATE_RESET_DM:
      (void)DM_Position_Ramp(0.0f);
      ctx->deadline_tick = now +
          (ctx->transfer_mode == COMMAND_PRO_TRANSFER_MODE_RG
           ? PP_1_RESET_WAIT_MS : 800U);
      ctx->state = TRANSFER_STATE_WAIT_RESET_DM;
      break;

    case TRANSFER_STATE_WAIT_RESET_DM:
      (void)DM_Position_Ramp(0.0f);
      if (!Command_Pro_Time_Reached(now, ctx->deadline_tick) ||
          !DM_Position_Ramp_Is_At_Target(0.0f)) break;
      Steer_Claw_Open();
      ctx->transfer_mode = COMMAND_PRO_TRANSFER_NONE;
      ctx->result = COMMAND_PRO_RESULT_SUCCEEDED;
      ctx->state = COMMAND_PRO_STATE_IDLE;
      break;
    default:
      break;
  }
  return process_next_state;
}
