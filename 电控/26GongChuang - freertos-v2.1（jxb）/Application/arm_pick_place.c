#include "arm_pick_place.h"
#include "arm_motion.h"
#include "gimbal_control.h"
#include "servo_control.h"

typedef enum {
    STEP_IDLE,
    STEP_REOBSERVE_STOW,
    STEP_OBSERVE_TURN,
    STEP_OBSERVE_OPEN,
    STEP_OBSERVE_MOVE,
    STEP_OBSERVE_SETTLED,
    STEP_OBSERVED,
    STEP_PICK_LOWER,
    STEP_PICK_CLOSE,
    STEP_PICK_STOW,
    STEP_PLACE_TURN,
    STEP_PLACE_MOVE,
    STEP_PLACE_OPEN,
    STEP_PLACE_STOW,
    STEP_PLACE_TRAY,
    STEP_RETURN_TURN,
    STEP_RETURN_OBSERVE,
    STEP_PLACE_SETTLED,
    STEP_DONE,
    STEP_STOW_AXES,
    STEP_STOW_SETTLED,
    STEP_KEY2_RETURN_HOME,
    STEP_KEY2_HOME_SETTLED,
    STEP_STOWED,
    STEP_FAULT
} PickPlaceStep;

typedef struct {
    float pick_down_mm;
    float place_angle_deg;
    float place_out_mm;
    float place_down_mm;
} PickPlaceTargets;

static PickPlaceStep step;
static float observe_out_mm, observe_down_mm, observe_angle_deg;
static PickPlaceTargets pick_place_targets;
static uint32_t claw_command_tick, tray_command_tick;
static uint8_t overlap_active;
/* 转盘3个位置对应一次按键的3件物料。0表示当前没有按键批次。 */
enum { KEY2_BATCH_PIECES = 3 };
static uint8_t key2_pieces_remaining;
static float key2_start_gimbal_position_rad;

/* 低位抓放按指定伸出量作业，预先拒绝会触发底层自动避让的坐标。 */
static uint8_t ArmPickPlace_PositionValid(float out_mm, float down_mm)
{
    int32_t lift, extend;
    return Arm_MmToCounts(1U, down_mm, &lift) == HAL_OK &&
           Arm_MmToCounts(2U, out_mm, &extend) == HAL_OK &&
           (lift > ARM_CLEARANCE_ENTER_COUNTS + ARM_MOTION_ARRIVAL_COUNTS ||
            extend <= ARM_CLEARANCE_TARGET_COUNTS);
}

/* 单板一键抓放和底盘联动使用相同的抓取、放置坐标检查。 */
static uint8_t ArmPickPlace_TargetsValid(float out_mm, float down_mm,
                                         const PickPlaceTargets *targets)
{
    return targets->pick_down_mm >= down_mm &&
           ArmPickPlace_PositionValid(out_mm, targets->pick_down_mm) &&
           ArmPickPlace_PositionValid(targets->place_out_mm, targets->place_down_mm) &&
           targets->place_angle_deg >= -GIMBAL_MAX_TARGET_DEG &&
           targets->place_angle_deg <= GIMBAL_MAX_TARGET_DEG;
}

HAL_StatusTypeDef ArmPickPlace_Observe(float out_mm, float down_mm, float angle_deg)
{
    if (step != STEP_IDLE && step != STEP_DONE)
        return HAL_BUSY;
    if (!ArmPickPlace_PositionValid(out_mm, down_mm) ||
        !(angle_deg >= -GIMBAL_MAX_TARGET_DEG && angle_deg <= GIMBAL_MAX_TARGET_DEG))
        return HAL_ERROR;

    /* 放回同一观测位后的下一次抓放可以直接开始观测。换观测位时先收起。 */
    PickPlaceStep next = STEP_OBSERVE_TURN;
    if (step == STEP_DONE)
    {
        next = STEP_REOBSERVE_STOW;
        if (observe_out_mm == out_mm && observe_down_mm == down_mm && observe_angle_deg == angle_deg)
            next = STEP_OBSERVED;
    }
    observe_out_mm = out_mm;
    observe_down_mm = down_mm;
    observe_angle_deg = angle_deg;
    step = next;
    return HAL_OK;
}

HAL_StatusTypeDef ArmPickPlace_Stow(void)
{
    if (step != STEP_DONE) return HAL_BUSY;
    step = STEP_STOW_AXES;
    return HAL_OK;
}

HAL_StatusTypeDef ArmPickPlace_Execute(float pick_down_mm, float target_angle_deg,
                                      float target_out_mm, float target_down_mm)
{
    if (step != STEP_OBSERVED)
        return HAL_BUSY;
    const PickPlaceTargets targets = {pick_down_mm, target_angle_deg, target_out_mm, target_down_mm};
    if (!ArmPickPlace_TargetsValid(observe_out_mm, observe_down_mm, &targets))
        return HAL_ERROR;

    pick_place_targets = targets;
    step = STEP_PICK_LOWER;
    return HAL_OK;
}

ArmPickPlaceState ArmPickPlace_GetState(void)
{
    if (step == STEP_IDLE) return ARM_PICK_PLACE_IDLE;
    if (step < STEP_OBSERVED) return ARM_PICK_PLACE_OBSERVING;
    if (step == STEP_OBSERVED) return ARM_PICK_PLACE_OBSERVED;
    if (step < STEP_DONE) return ARM_PICK_PLACE_RUNNING;
    if (step == STEP_DONE) return ARM_PICK_PLACE_DONE;
    if (step < STEP_STOWED) return ARM_PICK_PLACE_STOWING;
    if (step == STEP_STOWED) return ARM_PICK_PLACE_STOWED;
    return ARM_PICK_PLACE_FAULT;
}

HAL_StatusTypeDef ArmPickPlace_StartKey2Cycle(void)
{
    if (step != STEP_IDLE && step != STEP_DONE)
        return HAL_BUSY;

    /* 开始运动前检查整轮预设，避免夹起物料后才发现放置坐标无效。 */
    const PickPlaceTargets targets = {
        ARM_PICK_PLACE_PICK_DOWN_MM,
        ARM_PICK_PLACE_PLACE_ANGLE_DEG,
        ARM_PICK_PLACE_PLACE_OUT_MM,
        ARM_PICK_PLACE_PLACE_DOWN_MM
    };
    if (!ArmPickPlace_TargetsValid(ARM_PICK_PLACE_OBSERVE_OUT_MM, ARM_PICK_PLACE_OBSERVE_DOWN_MM,
                                  &targets))
        return HAL_ERROR;

    HAL_StatusTypeDef result = ArmPickPlace_Observe(ARM_PICK_PLACE_OBSERVE_OUT_MM,
                                                   ARM_PICK_PLACE_OBSERVE_DOWN_MM,
                                                   ARM_PICK_PLACE_KEY2_ANGLE_DEG);
    if (result != HAL_OK)
        return result;

    pick_place_targets = targets;
    key2_pieces_remaining = KEY2_BATCH_PIECES;
    /* 保存本批起点在驱动器中的位置，用原来的圈数回到初始角。 */
    key2_start_gimbal_position_rad = g_gimbal_motion.target_pos;
    /* 每批结束都收起并回到初始角。下一批的第一件从转向观测位开始。 */
    step = STEP_OBSERVE_TURN;
    return HAL_OK;
}

const char *ArmPickPlace_Key2Status(void)
{
    if (step == STEP_FAULT) return "FAULT";
    if (step == STEP_IDLE) return "KEY2_READY";
    if (step == STEP_DONE) return "KEY2_DONE";
    return "KEY2_BUSY";
}

/* 只在云台接近目标且下降目标高于防撞区时，允许两轴提前启动。 */
static uint8_t ArmPickPlace_CanStartWhileTurning(void)
{
    float down_mm;
    switch (step)
    {
    case STEP_OBSERVE_OPEN:
        return 1U;
    case STEP_OBSERVE_MOVE:
    case STEP_RETURN_OBSERVE:
        down_mm = observe_down_mm;
        break;
    case STEP_PLACE_MOVE:
        down_mm = pick_place_targets.place_down_mm;
        break;
    default:
        return 0U;
    }

    int32_t lift_target;
    return Gimbal_IsApproachingTarget(ARM_PICK_PLACE_KEY2_OVERLAP_DEG) &&
           Arm_MmToCounts(1U, down_mm, &lift_target) == HAL_OK &&
           lift_target > ARM_CLEARANCE_ENTER_COUNTS + ARM_MOTION_ARRIVAL_COUNTS;
}

void ArmPickPlace_Poll(uint8_t motion_allowed)
{
    if (step == STEP_IDLE || step == STEP_FAULT)
        return;
    if (!motion_allowed || arm_motion_state == ARM_MOTION_ERROR ||
        g_gimbal_home.error != 0U || g_gimbal_motion.error != GIMBAL_MOTION_OK)
    {
        if (overlap_active)
        {
            if (Arm_IsBusy())
                Arm_RequestMotionStop();
            if (g_gimbal_motion.error == GIMBAL_MOTION_OK)
                Gimbal_RequestMotionStop();
            overlap_active = 0U;
        }
        /* 完成后的正常离站可直接清空本轮。中断中的动作保持故障状态。 */
        step = step == STEP_STOWED ? STEP_IDLE : STEP_FAULT;
        return;
    }
    if (Arm_IsBusy() || g_gimbal_motion_request != 0U)
        return;

    uint8_t gimbal_turning = g_gimbal_motion.phase != GIMBAL_MOTION_KEEP_POSITION;
    if (!gimbal_turning)
        overlap_active = 0U;
    else if (key2_pieces_remaining == 0U || !ArmPickPlace_CanStartWhileTurning())
        return;

    uint32_t now = HAL_GetTick();
    uint32_t claw_wait_ms = ARM_PICK_PLACE_CLAW_WAIT_MS;
    if (key2_pieces_remaining != 0U)
        claw_wait_ms = ARM_PICK_PLACE_KEY2_CLAW_WAIT_MS;

    /* 舵机没有位置反馈，夹紧和释放仍按指令时间保留动作窗口。 */
    if ((step == STEP_OBSERVE_MOVE || step == STEP_PICK_STOW || step == STEP_PLACE_STOW) &&
        now - claw_command_tick < claw_wait_ms)
        return;
    /* 一键模式中转盘与云台同时启动，伸出前等转盘换位时间完成。 */
    if ((step == STEP_RETURN_OBSERVE || (step == STEP_RETURN_TURN && key2_pieces_remaining == 0U)) &&
        now - tray_command_tick < TRAY_AFTER_PLACE_WAIT_MS)
        return;

    if (step == STEP_OBSERVED)
    {
        /* 一键模式从观测位直接开始抓取。联动模式仍等上位机下发抓取。 */
        if (key2_pieces_remaining != 0U)
            step = STEP_PICK_LOWER;
        return;
    }
    if (step == STEP_DONE || step == STEP_STOWED)
        return;

    HAL_StatusTypeDef result = HAL_ERROR;
    switch (step)
    {
    case STEP_OBSERVE_TURN:
    case STEP_RETURN_TURN:
        result = Gimbal_MoveTo(observe_angle_deg, ARM_PICK_PLACE_GIMBAL_DEG_S) ? HAL_OK : HAL_ERROR;
        break;
    case STEP_OBSERVE_OPEN:
        /* 开机和上一件释放时已张开，沿用现有指令与原动作时间。 */
        if (key2_pieces_remaining != 0U && Claw_GetState() == CLAW_STATE_OPEN)
        {
            result = HAL_OK;
            break;
        }
        /* 需要实际打开时，和释放步骤使用相同的舵机指令。 */
        result = Claw_Open();
        claw_command_tick = now;
        break;
    case STEP_PLACE_OPEN:
        result = Claw_Open();
        claw_command_tick = now;
        break;
    case STEP_OBSERVE_MOVE:
    case STEP_RETURN_OBSERVE:
        /* 目标在普通高度时两轴同时走，低位由运动模块按避让顺序执行。 */
        result = Arm_MoveBothToMm(observe_down_mm, observe_out_mm, ARM_PICK_PLACE_DESCENT_RPM,
                                  ARM_PICK_PLACE_EXTEND_RPM);
        break;
    case STEP_PICK_LOWER:
        result = Arm_LiftToMm(pick_place_targets.pick_down_mm, ARM_PICK_PLACE_DESCENT_RPM);
        break;
    case STEP_PICK_CLOSE:
        result = Claw_Close();
        claw_command_tick = now;
        break;
    case STEP_PICK_STOW:
    case STEP_PLACE_STOW:
    case STEP_REOBSERVE_STOW:
    case STEP_STOW_AXES:
        /* 两轴一起回到收起位置。低位时由运动模块保证先离开防撞区。 */
        result = Arm_MoveBothToMm(0.0f, 0.0f, ARM_PICK_PLACE_LIFT_RPM, ARM_PICK_PLACE_EXTEND_RPM);
        break;
    case STEP_PLACE_TRAY:
        /* 夹爪已抬升并缩回。一键批次使用转盘的0、90、180度三个位置。 */
        if (key2_pieces_remaining != 0U)
            result = Tray_AdvanceAfterPick();
        else
            result = Tray_Step90();
        tray_command_tick = now;
        /* 第三件放完后两轴已收起，云台直接回起始角，与转盘归位并行。 */
        if (result == HAL_OK && key2_pieces_remaining == 1U)
        {
            step = STEP_KEY2_RETURN_HOME;
            return;
        }
        break;
    case STEP_PLACE_TURN:
        result = Gimbal_MoveTo(pick_place_targets.place_angle_deg, ARM_PICK_PLACE_GIMBAL_DEG_S) ? HAL_OK : HAL_ERROR;
        break;
    case STEP_PLACE_MOVE:
        result = Arm_MoveBothToMm(pick_place_targets.place_down_mm, pick_place_targets.place_out_mm,
                                  ARM_PICK_PLACE_DESCENT_RPM, ARM_PICK_PLACE_EXTEND_RPM);
        break;
    case STEP_OBSERVE_SETTLED:
        result = HAL_OK;
        break;
    case STEP_PLACE_SETTLED:
        /* 回观测位时已经张开夹爪并到位，下一件从下降抓取继续。 */
        if (key2_pieces_remaining > 1U)
        {
            --key2_pieces_remaining;
            step = STEP_PICK_LOWER;
            return;
        }
        result = HAL_OK;
        break;
    case STEP_STOW_SETTLED:
        step = STEP_STOWED;
        return;
    case STEP_KEY2_RETURN_HOME:
        result = Gimbal_MoveToRecordedPosition(key2_start_gimbal_position_rad,
                                               ARM_PICK_PLACE_GIMBAL_DEG_S) ? HAL_OK : HAL_ERROR;
        break;
    case STEP_KEY2_HOME_SETTLED:
        if (now - tray_command_tick < TRAY_STARTUP_SETTLE_MS)
            return;
        key2_pieces_remaining = 0U;
        step = STEP_DONE;
        return;
    default:
        break;
    }

    if (result == HAL_OK)
    {
        if (gimbal_turning && (step == STEP_OBSERVE_MOVE || step == STEP_PLACE_MOVE || step == STEP_RETURN_OBSERVE))
            overlap_active = 1U;
        step = (PickPlaceStep)(step + 1);
    }
    else if (result != HAL_BUSY)
        step = STEP_FAULT;
}
