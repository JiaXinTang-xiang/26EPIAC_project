#include "arm_bench.h"
#include "arm_config.h"
#include "arm_motion.h"
#include "gimbal_control.h"
#include "alg_pid.h"
#include "servo_control.h"
#include <stdlib.h>
#include <math.h>

static ArmBenchStatus status = {.vision = {.status = VISION_WAITING}};
typedef struct {
    Struct_PID pid;
    uint32_t last_ms;
    uint8_t started;
} BenchPid;
static BenchPid yaw_pid, out_pid;
#define BENCH_RAD_TO_DEG 57.2957795f
static float yaw_turn_offset_deg;
static uint32_t last_receive, last_frame_id, settled_ms;
static uint8_t selected_axes, seen_frame, was_settled;
static uint8_t yaw_chasing, out_chasing;
static float z_target_mm, z_return_mm, trial_origin_mm;
static uint8_t Bench_UpdateTargets(float yaw_delta, float out_delta);
static uint32_t z_step_ms, host_ms, still_ms, pick_request_ms;
static int16_t still_du, still_dv;
static int16_t track_previous_du, track_previous_dv;
static uint8_t z_grab, still_started;
static enum { BENCH_PREP_STOW, BENCH_PREP_TURN, BENCH_PREP_AXES } prepare_step;
static enum { SETUP_IDLE, SETUP_STOW, SETUP_TURN, SETUP_MOVE, SETUP_LOWER, SETUP_WAIT, SETUP_RAISE,
              SETUP_POINT_EXTEND, SETUP_POINT_LOWER, SETUP_GRAB_RETRACT, SETUP_STORE_TRAY, SETUP_STORE_NEXT,
              SETUP_SELECT_TRAY, SETUP_WAIT_TRAY } setup_step;
static uint8_t setup_action, setup_result = SETUP_DONE, setup_tray_slot;
static float setup_yaw, setup_out, setup_down;
static float next_yaw, next_out, next_down;
static float grab_lift_down;
static float setup_transfer_down;
static float setup_turn_deg;
static uint8_t setup_tray_turning;
static uint32_t setup_tick, tray_tick;
static uint8_t fixed_load;

static float Bench_Clamp(float value, float low, float high)
{
    return fminf(fmaxf(value, low), high);
}

static uint8_t Bench_LinearReady(void)
{
    return arm_motion_state == ARM_MOTION_IDLE || arm_motion_state == ARM_MOTION_DONE;
}

static uint8_t Bench_YawReady(void)
{
    return g_gimbal_motion.phase == GIMBAL_MOTION_KEEP_POSITION &&
           g_gimbal_motion_request == 0U;
}

static uint8_t Bench_Settled(void)
{
    return Bench_LinearReady() && Bench_YawReady();
}

static uint8_t Bench_MoveYaw(float yaw_deg, float *turn_deg)
{
    const float current_yaw = -g_gimbal_motion.actual_pos * BENCH_RAD_TO_DEG;
    const float held_yaw = -g_gimbal_motion.target_pos * BENCH_RAD_TO_DEG;
    float turn = remainderf(yaw_deg - current_yaw, 360.0f);

    /* 从初始位起步时沿逻辑角递减，用连续角度避免走正方向的近路。 */
    if (fabsf(held_yaw - GIMBAL_INITIAL_ANGLE_DEG) <= GIMBAL_ARRIVAL_TOLERANCE_DEG)
    {
        if (fabsf(turn) <= GIMBAL_ARRIVAL_TOLERANCE_DEG)
        {
            if (turn_deg != NULL) *turn_deg = 0.0f;
            return 1U;
        }
        if (turn > 0.0f) turn -= 360.0f;
        if (turn_deg != NULL) *turn_deg = -turn;
        return Gimbal_MoveToRecordedPosition(-(current_yaw + turn) / BENCH_RAD_TO_DEG,
                                              ARM_BENCH_OBSERVE_SPEED_DEG_S);
    }

    if (turn_deg != NULL) *turn_deg = fabsf(turn);
    return Gimbal_MoveTo(yaw_deg, ARM_BENCH_OBSERVE_SPEED_DEG_S);
}

static void Bench_ReadPose(void)
{
    float yaw = -g_gimbal_motion.actual_pos * BENCH_RAD_TO_DEG;
    float out, down;
    /* 先取反馈时间。中断在 HAL_GetTick() 后刷新时间会让无符号帧龄下溢。 */
    const uint32_t yaw_feedback_tick = g_gimbal_can.rx.last_feedback_tick;
    status.pose_valid = Arm_GetPositionMm(2U, &out) == HAL_OK &&
                        Arm_GetPositionMm(1U, &down) == HAL_OK &&
                        g_gimbal_home.phase == 2U && g_gimbal_motion.error == GIMBAL_MOTION_OK &&
                        g_gimbal_can.rx.feedback_count != 0U &&
                        HAL_GetTick() - yaw_feedback_tick <= 300U &&
                        isfinite(yaw);
    if (status.pose_valid)
    {
        status.yaw_deg = remainderf(yaw, 360.0f);
        status.out_mm = out;
        status.down_mm = down;
    }
}

static void Bench_ResetPid(void)
{
    PID_Init(&yaw_pid.pid, ARM_BENCH_YAW_KP, ARM_BENCH_YAW_KI, ARM_BENCH_YAW_KD, 0.0f,
             ARM_BENCH_YAW_KI > 0.0f ? ARM_BENCH_YAW_I_MAX_DEG : 0.0f,
             0.0f, 0.1f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_DISABLE);
    PID_Init(&out_pid.pid, ARM_BENCH_OUT_KP, ARM_BENCH_OUT_KI, ARM_BENCH_OUT_KD, 0.0f,
             ARM_BENCH_OUT_KI > 0.0f ? ARM_BENCH_OUT_I_MAX_MM : 0.0f,
             0.0f, 0.1f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_DISABLE);
    yaw_pid.started = out_pid.started = 0U;
    status.aligned_frames = 0U;
    still_started = 0U;
}

static uint8_t Bench_MovingZ(void)
{
    return status.state == ARM_BENCH_DESCENDING || status.state == ARM_BENCH_AT_DEPTH ||
           status.state == ARM_BENCH_RAISING || status.state == ARM_BENCH_RELEASING ||
           status.state == ARM_BENCH_Z_RESET_WAIT;
}

uint8_t ArmBench_Active(void)
{
    return setup_result == SETUP_BUSY ||
           (status.state >= ARM_BENCH_ARMED && status.state <= ARM_BENCH_ALIGNED) ||
           Bench_MovingZ() || status.state == ARM_BENCH_PICK_DONE || status.z_held || fixed_load;
}

uint8_t ArmBench_Tracking(void)
{
    return status.state == ARM_BENCH_FOLLOW || status.state == ARM_BENCH_ALIGNED;
}

uint8_t ArmBench_Arm(void)
{
    Bench_ReadPose();
    if (ArmBench_Active() || !Bench_Settled() || !status.pose_valid) return 0U;
    status.state = ARM_BENCH_ARMED;
    status.reason = ARM_BENCH_NO_REASON;
    status.z_error = status.pick_pending = 0U;
    status.z_held = 0U;
    status.vision = (VisionTrackSample){0U, 0U, 0, 0, VISION_WAITING};
    return 1U;
}

static uint8_t Bench_AtObserveAngle(void)
{
    return fabsf(remainderf(status.yaw_deg - ARM_BENCH_OBSERVE_ANGLE_DEG, 360.0f)) <=
           GIMBAL_ARRIVAL_TOLERANCE_DEG;
}

static uint8_t Bench_AxesStowed(void)
{
    return status.down_mm <= 1.0f && status.out_mm <= 1.0f;
}

static uint8_t Bench_MoveObserveAxes(void)
{
    if (Arm_MoveBothToMm(ARM_BENCH_DOWN_MM, ARM_BENCH_OUT_MM,
                        ARM_BENCH_LIFT_RPM, ARM_BENCH_EXTEND_RPM) != HAL_OK)
        return 0U;
    prepare_step = BENCH_PREP_AXES;
    return 1U;
}

static uint8_t Bench_TurnToObserve(void)
{
    if (!Bench_MoveYaw(ARM_BENCH_OBSERVE_ANGLE_DEG, NULL))
        return 0U;
    prepare_step = BENCH_PREP_TURN;
    return 1U;
}

uint8_t ArmBench_Prepare(void)
{
    int32_t height;
    Bench_ReadPose();
    if (status.state != ARM_BENCH_ARMED || !Bench_Settled() || !status.pose_valid ||
        !Arm_PositionValid(ARM_BENCH_OUT_MM, ARM_BENCH_DOWN_MM) ||
        !(fabsf(ARM_BENCH_OBSERVE_ANGLE_DEG) <= GIMBAL_MAX_TARGET_DEG) ||
        Arm_MmToCounts(1U, ARM_BENCH_DOWN_MM, &height) != HAL_OK ||
        height <= ARM_CLEARANCE_RELEASE_COUNTS + ARM_MOTION_ARRIVAL_COUNTS)
        return 0U;
    if (Bench_AtObserveAngle())
    {
        if (!Bench_MoveObserveAxes()) return 0U;
    }
    else if (Bench_AxesStowed())
    {
        if (!Bench_TurnToObserve()) return 0U;
    }
    else
    {
        /* 离开观察方向前先收起两轴，与原抓放的换方向顺序一致。 */
        if (Arm_MoveBothToMm(0.0f, 0.0f, ARM_BENCH_LIFT_RPM, ARM_BENCH_EXTEND_RPM) != HAL_OK)
            return 0U;
        prepare_step = BENCH_PREP_STOW;
    }
    status.state = ARM_BENCH_PREPARING;
    return 1U;
}

static void Bench_PollPrepare(void)
{
    if (!status.pose_valid || !Bench_Settled()) return;
    switch (prepare_step)
    {
    case BENCH_PREP_STOW:
        if (!Bench_AxesStowed() || !Bench_TurnToObserve())
            ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        break;
    case BENCH_PREP_TURN:
        if (!Bench_AtObserveAngle() || !Bench_MoveObserveAxes())
            ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        break;
    case BENCH_PREP_AXES:
        if (!Bench_AtObserveAngle() || fabsf(status.down_mm - ARM_BENCH_DOWN_MM) > 0.1f ||
            fabsf(status.out_mm - ARM_BENCH_OUT_MM) > 1.0f)
        {
            ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
            break;
        }
        status.state = ARM_BENCH_READY;
        break;
    }
}

static void Bench_StartTracking(uint8_t axes, uint32_t now)
{
    selected_axes = axes;
    /* 按跟随开始时的驱动器圈数限制云台目标，避免越过角度边界时换圈。 */
    const float yaw_absolute = -g_gimbal_motion.target_pos * BENCH_RAD_TO_DEG;
    yaw_turn_offset_deg = yaw_absolute - remainderf(yaw_absolute, 360.0f);
    last_receive = settled_ms = now;
    seen_frame = yaw_chasing = out_chasing = 0U;
    was_settled = 1U;
    status.state = ARM_BENCH_FOLLOW;
    status.reason = ARM_BENCH_NO_REASON;
    status.z_error = 0U;
    status.vision = (VisionTrackSample){0U, 0U, 0, 0, VISION_WAITING};
    Bench_ResetPid();
}

uint8_t ArmBench_Start(uint8_t axes, uint32_t now)
{
    Bench_ReadPose();
    if (axes > ARM_BENCH_YAW_ONLY ||
        (status.state != ARM_BENCH_READY && status.state != ARM_BENCH_Z_HELD) ||
        !Bench_Settled() || !status.pose_valid) return 0U;
    Bench_StartTracking(axes, now);
    return 1U;
}

static uint8_t Bench_StartDescent(float down_mm, uint8_t grab, uint32_t now)
{
    if (down_mm < status.down_mm - 0.1f) return ARM_BENCH_Z_RANGE;
    if (!Arm_PositionValid(status.out_mm, down_mm)) return ARM_BENCH_Z_CLEARANCE;
    if (Claw_GetState() != CLAW_STATE_OPEN) return ARM_BENCH_CLAW_CLOSED;
    if (fabsf(down_mm - status.down_mm) > 0.1f &&
        Arm_LiftOnlyToMm(down_mm, ARM_BENCH_LIFT_RPM) != HAL_OK)
        return ARM_BENCH_NOT_READY;
    z_return_mm = status.down_mm;
    if (!grab) trial_origin_mm = status.down_mm;
    z_target_mm = down_mm;
    z_grab = grab;
    z_step_ms = host_ms = now;
    status.state = ARM_BENCH_DESCENDING;
    status.reason = ARM_BENCH_NO_REASON;
    status.pick_pending = 0U;
    return ARM_BENCH_NO_REASON;
}

uint8_t ArmBench_RequestZ(float down_mm, uint8_t grab, uint32_t now)
{
    Bench_ReadPose();
    /* 观察位可直接试降或抓取，跟随中的抓取仍等待双轴对准。 */
    const uint8_t manual = (status.state == ARM_BENCH_READY ||
                            (grab && status.state == ARM_BENCH_Z_HELD)) && Bench_Settled();
    const uint8_t follow_pick = grab && ArmBench_Tracking() && selected_axes == ARM_BENCH_XY;
    if (!status.pose_valid || status.pick_pending || (!manual && !follow_pick))
        return ARM_BENCH_NOT_READY;
    int32_t counts;
    if (down_mm < status.down_mm + (grab ? -0.1f : 0.1f) ||
        Arm_MmToCounts(1U, down_mm, &counts) != HAL_OK)
        return ARM_BENCH_Z_RANGE;
    if (Claw_GetState() != CLAW_STATE_OPEN) return ARM_BENCH_CLAW_CLOSED;
    status.z_error = 0U;
    if (manual) return Bench_StartDescent(down_mm, grab, now);

    if (now - last_receive + (uint32_t)status.vision.age_ms > ARM_BENCH_SAMPLE_MAX_AGE_MS ||
        status.vision.status != VISION_OK)
        return ARM_BENCH_LOST;
    z_target_mm = down_mm;
    pick_request_ms = now;
    status.pick_pending = 1U;
    status.aligned_frames = still_started = 0U;
    status.state = ARM_BENCH_FOLLOW;
    return ARM_BENCH_NO_REASON;
}

uint8_t ArmBench_ResetZ(uint32_t now)
{
    Bench_ReadPose();
    if (!status.z_held || !status.pose_valid || Bench_MovingZ())
        return ARM_BENCH_NOT_READY;
    if (ArmBench_Tracking() && !Bench_UpdateTargets(0.0f, 0.0f))
        return ARM_BENCH_MOTION_FAULT;
    z_return_mm = trial_origin_mm;
    z_grab = Claw_GetState() == CLAW_STATE_CLOSED;
    z_step_ms = host_ms = now;
    status.state = ARM_BENCH_Z_RESET_WAIT;
    status.pick_pending = status.z_error = status.reason = 0U;
    return ARM_BENCH_NO_REASON;
}

uint8_t ArmBench_Release(uint32_t now)
{
    Bench_ReadPose();
    if ((status.state != ARM_BENCH_PICK_DONE && status.state != ARM_BENCH_READY &&
         status.state != ARM_BENCH_Z_HELD) || !Bench_Settled() || !status.pose_valid)
        return ARM_BENCH_NOT_READY;
    if (Claw_Open() != HAL_OK) return ARM_BENCH_MOTION_FAULT;
    z_step_ms = host_ms = now;
    status.state = ARM_BENCH_RELEASING;
    status.reason = status.z_error = 0U;
    return ARM_BENCH_NO_REASON;
}

void ArmBench_Heartbeat(uint32_t now)
{
    if (Bench_MovingZ() && now - host_ms > ARM_BENCH_Z_HEARTBEAT_MS)
        ArmBench_Stop(ARM_BENCH_TIMEOUT);
    else
        host_ms = now;
}

/* 固定点位台架使用原运动接口。每次转云台前收起两轴，抓放的最后一程只动 Z。 */
uint8_t ArmBench_SetupReady(void)
{
    return setup_result != SETUP_BUSY && !status.z_held && !ArmBench_Tracking() && !Bench_MovingZ() &&
           status.state != ARM_BENCH_PREPARING && status.pose_valid && Bench_Settled();
}

uint8_t ArmBench_SetupStatus(void)
{
    return setup_result;
}

uint8_t ArmBench_FixedLoad(void)
{
    return fixed_load;
}

static uint8_t Bench_AtSetupXY(float yaw, float out)
{
    return fabsf(remainderf(yaw - status.yaw_deg, 360.0f)) <= GIMBAL_ARRIVAL_TOLERANCE_DEG &&
           fabsf(out - status.out_mm) <= 1.0f;
}

uint8_t ArmBench_AtParkingView(void)
{
    return setup_action == SETUP_PARK_VIEW && setup_result == SETUP_DONE &&
           status.pose_valid && Bench_Settled() && Bench_AtSetupXY(setup_yaw, setup_out) &&
           fabsf(setup_down - status.down_mm) <= 0.2f;
}

void ArmBench_SetupStop(void)
{
    if (setup_result != SETUP_BUSY) return;
    if (Arm_IsBusy()) Arm_RequestMotionStop();
    if (!Bench_YawReady()) Gimbal_RequestMotionStop();
    if (ArmBench_Tracking())
    {
        status.state = ARM_BENCH_STOPPED;
        status.vision = (VisionTrackSample){0U, 0U, 0, 0, VISION_WAITING};
        Bench_ResetPid();
    }
    setup_step = SETUP_IDLE;
    setup_result = SETUP_STOPPED;
}

uint8_t ArmBench_SetClaw(uint8_t open)
{
    const uint32_t phase = g_gimbal_motion.phase;
    if (setup_result == SETUP_BUSY || Arm_IsBusy() || ArmBench_Tracking() ||
        Bench_MovingZ() || status.state == ARM_BENCH_PREPARING ||
        g_gimbal_motion_request != 0U ||
        (phase != GIMBAL_MOTION_KEEP_POSITION && phase != GIMBAL_MOTION_ERROR &&
         phase != GIMBAL_MOTION_IDLE && phase != GIMBAL_MOTION_DONE))
        return SETUP_REJECTED;
    HAL_StatusTypeDef result = open ? Claw_Open() : Claw_Close();
    if (result != HAL_OK) return SETUP_FAULT;
    if (open) fixed_load = 0U;
    return SETUP_DONE;
}

uint8_t ArmBench_SetupStart(uint8_t action, float yaw, float out, float down,
                           const ArmBenchPose *custom, uint8_t tray_slot, uint32_t now)
{
    Bench_ReadPose();
    const uint8_t tray_action = action >= SETUP_TRAY_SELECT && action <= SETUP_TRAY_STORE;
    const uint8_t store_preview = action == SETUP_FIXED_STORE_PREVIEW;
    const uint8_t store_view = action == SETUP_FIXED_STORE_VIEW;
    const uint8_t storing = action == SETUP_FIXED_STORE || store_view;
    const uint8_t store_motion = storing || store_preview;
    const uint8_t fixed_view = action == SETUP_FIXED_VIEW || action == SETUP_FIXED_VIEW_CUSTOM;
    const uint8_t track_grab = action == SETUP_FIXED_TRACK_GRAB;
    const uint8_t grabbing = action == SETUP_FIXED_GRAB || track_grab;
    const uint8_t recover_view = fixed_view && arm_motion_state == ARM_MOTION_ERROR &&
                                 setup_result != SETUP_BUSY && status.pose_valid && Bench_YawReady() &&
                                 !status.z_held && !ArmBench_Tracking() && !Bench_MovingZ() &&
                                 status.state != ARM_BENCH_PREPARING && Claw_GetState() == CLAW_STATE_OPEN;
    if ((!ArmBench_SetupReady() && !recover_view) || action < SETUP_VIEW || action == SETUP_NUDGE ||
        (action > SETUP_FIXED_VIEW_CUSTOM && action != SETUP_PARK_VIEW && !tray_action && !store_motion &&
         !track_grab) ||
        (fixed_load && !store_motion && action != SETUP_TRAY_STORE && action != SETUP_CLAW) ||
        (tray_action && (tray_slot < 1U || tray_slot > 3U)))
        return SETUP_REJECTED;
    if (action == SETUP_VIEW)
    {
        yaw = ARM_BENCH_OBSERVE_ANGLE_DEG;
        out = down = 0.0f;
    }
    else if (action == SETUP_ABOVE)
        down = ARM_PICK_PLACE_OBSERVE_DOWN_MM;
    else if (fixed_view)
    {
        yaw = ARM_BENCH_OBSERVE_ANGLE_DEG;
        if (action == SETUP_FIXED_VIEW) out = ARM_BENCH_OUT_MM;
    }
    else if (action == SETUP_TRAY_SELECT)
    {
        yaw = status.yaw_deg;
        out = down = 0.0f;
    }
    if (action == SETUP_CLAW)
    {
        if (Claw_Toggle() != HAL_OK) return SETUP_FAULT;
        fixed_load = 0U;
        setup_step = SETUP_WAIT;
    }
    else
    {
        if (!(fabsf(yaw) <= GIMBAL_MAX_TARGET_DEG) || !Arm_PositionValid(out, down) ||
            (action >= SETUP_TRY && action <= SETUP_PICK &&
             (down <= ARM_PICK_PLACE_OBSERVE_DOWN_MM ||
              !Arm_PositionValid(out, ARM_PICK_PLACE_OBSERVE_DOWN_MM))) ||
            ((action == SETUP_PLACE || action == SETUP_TRAY_STORE) && Claw_GetState() != CLAW_STATE_CLOSED) ||
            ((action == SETUP_PICK || action == SETUP_FIXED_POINT || grabbing ||
              action == SETUP_PARK_VIEW || action == SETUP_TRAY_SELECT || action == SETUP_TRAY_PICK) &&
             Claw_GetState() != CLAW_STATE_OPEN))
            return SETUP_REJECTED;
        if (recover_view && !Arm_TryRecoverStoppedMotion())
            return SETUP_REJECTED;
        setup_step = SETUP_MOVE;
        if (fabsf(remainderf(yaw - status.yaw_deg, 360.0f)) > GIMBAL_ARRIVAL_TOLERANCE_DEG)
            setup_step = SETUP_STOW;
        if (tray_action)
            setup_step = SETUP_SELECT_TRAY;
        else if (grabbing)
        {
            const float lift = custom != NULL ? custom->down : 0.0f;
            if (!Bench_AtSetupXY(yaw, out) || status.down_mm > down + 0.2f ||
                lift > down || !Arm_PositionValid(0.0f, lift))
                return SETUP_REJECTED;
            if (track_grab && (setup_action != SETUP_FIXED_POINT || setup_result != SETUP_DONE ||
                               fabsf(status.down_mm - setup_down) > 0.2f))
                return SETUP_REJECTED;
            grab_lift_down = lift;
            setup_step = SETUP_LOWER;
        }
        else if (storing)
        {
            const ArmBenchPose target = custom != NULL ? *custom :
                (ArmBenchPose){ARM_PICK_PLACE_PLACE_ANGLE_DEG, ARM_PICK_PLACE_PLACE_OUT_MM,
                               ARM_PICK_PLACE_PLACE_DOWN_MM};
            if (!fixed_load || Claw_GetState() != CLAW_STATE_CLOSED ||
                !(fabsf(target.yaw) <= GIMBAL_MAX_TARGET_DEG) ||
                !Arm_PositionValid(target.out, target.down))
                return SETUP_REJECTED;
            next_yaw = store_view ? ARM_BENCH_OBSERVE_ANGLE_DEG : yaw;
            next_out = out;
            next_down = down;
            yaw = target.yaw;
            out = target.out;
            down = target.down;
            if (Bench_AtSetupXY(yaw, out))
                setup_step = fabsf(status.down_mm - down) <= 0.2f ? SETUP_WAIT : SETUP_POINT_LOWER;
            else
                setup_step = SETUP_STOW;
        }
    }
    status.state = ARM_BENCH_STOPPED;
    status.pick_pending = status.reason = status.z_error = 0U;
    setup_action = action;
    setup_tray_slot = tray_slot;
    setup_yaw = yaw;
    setup_out = out;
    setup_down = down;
    /* 固定抓取后带料转运沿用示教高度，重新试走仓口时仍回到该高度。 */
    setup_transfer_down = store_motion && fixed_load ? grab_lift_down : 0.0f;
    setup_tray_turning = 0U;
    setup_tick = host_ms = now;
    setup_result = SETUP_BUSY;
    if (track_grab) Bench_StartTracking(ARM_BENCH_XY, now);
    return setup_result;
}

static void Bench_PollSetup(uint32_t now)
{
    uint8_t failure = ARM_BENCH_NO_REASON;
    if (!status.pose_valid || arm_motion_state == ARM_MOTION_ERROR)
        failure = ARM_BENCH_MOTION_FAULT;
    else if (now - host_ms > ARM_BENCH_Z_HEARTBEAT_MS)
        failure = ARM_BENCH_TIMEOUT;
    if (failure != ARM_BENCH_NO_REASON)
    {
        ArmBench_SetupStop();
        status.reason = failure;
        setup_result = SETUP_FAULT;
        return;
    }
    const uint8_t table_action = setup_action >= SETUP_TRY && setup_action <= SETUP_PICK;
    const uint8_t storing = setup_action == SETUP_FIXED_STORE || setup_action == SETUP_FIXED_STORE_VIEW;
    const uint8_t grabbing = setup_action == SETUP_FIXED_GRAB;
    const uint8_t store_preview = setup_action == SETUP_FIXED_STORE_PREVIEW;
    const uint8_t store_motion = storing || store_preview;
    const uint8_t tray_action = setup_action >= SETUP_TRAY_SELECT && setup_action <= SETUP_TRAY_STORE;
    const uint8_t retract_after_claw = grabbing || tray_action;
    const float above = table_action ? ARM_PICK_PLACE_OBSERVE_DOWN_MM : setup_down;
    const float retract_down = grabbing ? grab_lift_down : 0.0f;
    const float transfer_down = setup_transfer_down;
    const uint8_t transfer_ready = status.out_mm <= 1.0f && status.down_mm <= transfer_down + 0.2f;
    const uint8_t overlap = store_motion || setup_tray_turning;
    const uint8_t wait_tray = setup_tray_turning && now - tray_tick < TRAY_AFTER_PLACE_WAIT_MS;
    if (!Bench_LinearReady() || (!Bench_YawReady() && !(overlap && setup_step == SETUP_MOVE)))
        return;
    HAL_StatusTypeDef result = HAL_OK;
    switch (setup_step)
    {
    case SETUP_STOW:
        if (store_motion)
        {
            if (status.down_mm > transfer_down + 0.2f)
                result = Arm_LiftOnlyToMm(transfer_down, ARM_PICK_PLACE_LIFT_RPM);
            else if (status.out_mm > 1.0f)
                result = Arm_ExtendToMm(0.0f, ARM_PICK_PLACE_EXTEND_RPM);
            else
                setup_step = SETUP_TURN;
            break;
        }
        result = Arm_MoveBothToMm(0, 0, ARM_BENCH_LIFT_RPM, ARM_BENCH_EXTEND_RPM);
        setup_step = SETUP_TURN;
        break;
    case SETUP_SELECT_TRAY:
        /* 从低位试走也先抬升，再缩回并旋转托盘。 */
        if (status.down_mm > 0.2f)
            result = Arm_LiftOnlyToMm(0.0f, ARM_BENCH_LIFT_RPM);
        else if (status.out_mm > 1.0f)
            result = Arm_ExtendToMm(0.0f, ARM_BENCH_EXTEND_RPM);
        else
        {
            result = Tray_SelectSlot(setup_tray_slot);
            tray_tick = now;
            setup_step = SETUP_WAIT_TRAY;
        }
        break;
    case SETUP_WAIT_TRAY:
        if (now - tray_tick < TRAY_AFTER_PLACE_WAIT_MS) return;
        if (setup_action == SETUP_TRAY_SELECT)
            setup_result = SETUP_DONE;
        else
            setup_step = SETUP_TURN;
        break;
    case SETUP_TURN:
        result = (store_motion || setup_action == SETUP_FIXED_POINT ? transfer_ready : Bench_AxesStowed()) &&
                 Bench_MoveYaw(setup_yaw, &setup_turn_deg)
            ? HAL_OK : HAL_ERROR;
        setup_step = SETUP_MOVE;
        break;
    case SETUP_MOVE:
        if (wait_tray) return;
        if (!Bench_YawReady())
        {
            if (status.down_mm > transfer_down + 0.2f) return;
            if (Gimbal_IsApproachingTarget(ARM_BENCH_OVERLAP_FINAL_DEG))
            {
                /* 只有上升可以与剩余转向、伸出一起走，最终下降留到 XY 到位。 */
                if (setup_down < status.down_mm - 0.2f)
                    result = Arm_MoveBothToMm(setup_down, setup_out,
                                              ARM_BENCH_LIFT_RPM, ARM_BENCH_EXTEND_RPM);
                else if (fabsf(setup_out - status.out_mm) > 1.0f)
                    result = Arm_ExtendToMm(setup_out, ARM_BENCH_EXTEND_RPM);
                setup_step = SETUP_POINT_LOWER;
                setup_tick = now;
            }
            else if (setup_turn_deg >= ARM_BENCH_OVERLAP_LARGE_TURN_DEG &&
                     Gimbal_IsApproachingTarget(setup_turn_deg * 0.5f))
            {
                const float early_out = fminf(setup_out, ARM_BENCH_OVERLAP_EARLY_OUT_MM);
                if (early_out > status.out_mm + 1.0f)
                    result = Arm_ExtendToMm(early_out, ARM_BENCH_EXTEND_RPM);
            }
            break;
        }
        else if (fabsf(remainderf(setup_yaw - status.yaw_deg, 360.0f)) > GIMBAL_ARRIVAL_TOLERANCE_DEG)
            result = HAL_ERROR;
        else if (setup_action == SETUP_FIXED_POINT || setup_action == SETUP_PARK_VIEW ||
                 storing || tray_action || store_preview)
        {
            /* 保持转运高度完成伸缩，XY 到位后再走到最终 Z。 */
            if (!Bench_AtSetupXY(setup_yaw, setup_out) && status.down_mm > transfer_down + 0.2f)
                result = Arm_LiftOnlyToMm(transfer_down, ARM_BENCH_LIFT_RPM);
            setup_step = SETUP_POINT_EXTEND;
            setup_tick = now;
            break;
        }
        else
            result = Arm_MoveBothToMm(above, setup_out, ARM_BENCH_LIFT_RPM, ARM_BENCH_EXTEND_RPM);
        setup_step = table_action ? SETUP_LOWER : SETUP_RAISE;
        break;
    case SETUP_POINT_EXTEND:
        if (!Bench_AtSetupXY(setup_yaw, setup_out))
        {
            if (status.down_mm > transfer_down + 0.2f)
                result = HAL_ERROR;
            else
                result = Arm_ExtendToMm(setup_out, ARM_BENCH_EXTEND_RPM);
        }
        setup_step = SETUP_POINT_LOWER;
        setup_tick = now;
        break;
    case SETUP_POINT_LOWER:
        if (!Bench_AtSetupXY(setup_yaw, setup_out))
            result = HAL_ERROR;
        else if (fabsf(status.down_mm - setup_down) > 0.2f)
            result = Arm_LiftOnlyToMm(setup_down, ARM_BENCH_LIFT_RPM);
        setup_step = (storing || tray_action) ? SETUP_WAIT : SETUP_RAISE;
        setup_tick = now;
        break;
    case SETUP_LOWER:
        if (grabbing)
        {
            if (!Bench_AtSetupXY(setup_yaw, setup_out) || status.down_mm > setup_down + 0.2f)
                result = HAL_ERROR;
            else if (fabsf(status.down_mm - setup_down) > 0.2f)
                result = Arm_LiftOnlyToMm(setup_down, ARM_BENCH_LIFT_RPM);
        }
        else if (fabsf(status.out_mm - setup_out) > 1.0f || fabsf(status.down_mm - above) > 0.2f)
            result = HAL_ERROR;
        else
            result = Arm_LiftOnlyToMm(setup_down, ARM_BENCH_LIFT_RPM);
        setup_step = SETUP_WAIT;
        break;
    case SETUP_WAIT:
        if (setup_action == SETUP_CLAW)
        {
            if (now - setup_tick >= ARM_PICK_PLACE_CLAW_WAIT_MS) setup_result = SETUP_DONE;
            return;
        }
        if (fabsf(status.down_mm - setup_down) > 0.2f ||
            ((storing || grabbing || tray_action) && !Bench_AtSetupXY(setup_yaw, setup_out)))
            result = HAL_ERROR;
        else if (setup_action == SETUP_PLACE || setup_action == SETUP_TRAY_STORE || storing)
        {
            result = Claw_Open();
            if (result == HAL_OK && (storing || setup_action == SETUP_TRAY_STORE)) fixed_load = 0U;
        }
        else if (setup_action == SETUP_PICK || setup_action == SETUP_TRAY_PICK || grabbing)
        {
            result = Claw_Close();
            if (result == HAL_OK && grabbing) fixed_load = 1U;
        }
        setup_step = SETUP_IDLE;
        setup_tick = now;
        break;
    case SETUP_IDLE:
        if (now - setup_tick < ARM_PICK_PLACE_CLAW_WAIT_MS) return;
        if (retract_after_claw)
        {
            /* 料先垂直离开仓口，再收伸缩臂。 */
            if (fabsf(status.down_mm - retract_down) > 0.2f)
                result = Arm_LiftOnlyToMm(retract_down, ARM_PICK_PLACE_LIFT_RPM);
            setup_step = SETUP_GRAB_RETRACT;
            setup_tick = now;
        }
        else if (storing)
        {
            /* 仓口高于转运位时维持仓口高度，退出时只抬升或保持。 */
            setup_transfer_down = fminf(setup_down, transfer_down);
            result = Arm_MoveBothToMm(setup_transfer_down, 0.0f,
                                      ARM_PICK_PLACE_LIFT_RPM, ARM_PICK_PLACE_EXTEND_RPM);
            setup_step = SETUP_STORE_TRAY;
            setup_tick = now;
        }
        else
        {
            result = Arm_LiftOnlyToMm(above, ARM_BENCH_LIFT_RPM);
            setup_step = SETUP_RAISE;
        }
        break;
    case SETUP_GRAB_RETRACT:
        if (fabsf(status.down_mm - retract_down) > 0.2f)
            result = HAL_ERROR;
        else if (status.out_mm > 1.0f)
            result = Arm_ExtendToMm(0.0f, ARM_PICK_PLACE_EXTEND_RPM);
        setup_step = SETUP_RAISE;
        setup_tick = now;
        break;
    case SETUP_RAISE:
        if (fabsf(status.down_mm - (retract_after_claw ? retract_down : above)) > 0.2f ||
            fabsf(status.out_mm - (retract_after_claw ? 0.0f : setup_out)) > 1.0f)
            result = HAL_ERROR;
        else
            setup_result = SETUP_DONE;
        break;
    case SETUP_STORE_TRAY:
        result = transfer_ready ? Tray_AdvanceAfterPick() : HAL_ERROR;
        tray_tick = now;
        setup_tray_turning = 1U;
        setup_step = SETUP_STORE_NEXT;
        break;
    case SETUP_STORE_NEXT:
        setup_action = SETUP_FIXED_POINT;
        setup_yaw = next_yaw;
        setup_out = next_out;
        setup_down = next_down;
        setup_tick = now;
        setup_step = SETUP_TURN;
        break;
    }
    if (result != HAL_OK)
    {
        ArmBench_SetupStop();
        status.reason = ARM_BENCH_MOTION_FAULT;
        setup_result = SETUP_FAULT;
    }
}

void ArmBench_Stop(uint8_t reason)
{
    if (setup_result == SETUP_BUSY)
    {
        ArmBench_SetupStop();
        if (reason != ARM_BENCH_NO_REASON)
        {
            status.reason = reason;
            setup_result = SETUP_FAULT;
        }
        return;
    }
    if (!ArmBench_Active()) return;
    const uint8_t axes_busy = Arm_IsBusy();
    const uint8_t gimbal_moving = g_gimbal_motion.phase != GIMBAL_MOTION_KEEP_POSITION ||
                                  g_gimbal_motion_request != 0U;
    if (reason == ARM_BENCH_NO_REASON && (axes_busy || gimbal_moving || Bench_MovingZ()))
        reason = ARM_BENCH_MOTION_FAULT;
    if (axes_busy) Arm_RequestMotionStop();
    if (gimbal_moving) Gimbal_RequestMotionStop();
    status.state = axes_busy || gimbal_moving || reason == ARM_BENCH_MOTION_FAULT ||
                   arm_motion_state == ARM_MOTION_ERROR ||
                   g_gimbal_motion.error != GIMBAL_MOTION_OK || Bench_MovingZ()
        ? ARM_BENCH_FAULT : ARM_BENCH_STOPPED;
    status.reason = reason;
    status.pick_pending = status.z_error = status.z_held = 0U;
    status.vision = (VisionTrackSample){0U, 0U, 0, 0, VISION_WAITING};
    Bench_ResetPid();
}

static void Bench_PollZ(uint32_t now)
{
    if (now - host_ms > ARM_BENCH_Z_HEARTBEAT_MS)
    {
        ArmBench_Stop(ARM_BENCH_TIMEOUT);
        return;
    }
    if (!status.pose_valid ||
        (status.state != ARM_BENCH_Z_RESET_WAIT && !Bench_YawReady()))
    {
        ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        return;
    }
    if (!Bench_Settled()) return;

    switch (status.state)
    {
    case ARM_BENCH_DESCENDING:
        if (fabsf(status.down_mm - z_target_mm) > 0.1f ||
            (z_grab && Claw_Close() != HAL_OK))
        {
            ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
            return;
        }
        if (!z_grab)
        {
            status.z_held = 1U;
            status.state = ARM_BENCH_Z_HELD;
            break;
        }
        status.state = ARM_BENCH_AT_DEPTH;
        z_step_ms = now;
        break;
    case ARM_BENCH_AT_DEPTH:
    case ARM_BENCH_Z_RESET_WAIT:
        if (status.state == ARM_BENCH_AT_DEPTH && now - z_step_ms < ARM_PICK_PLACE_CLAW_WAIT_MS)
            return;
        if (status.state == ARM_BENCH_Z_RESET_WAIT) status.z_held = 0U;
        if (fabsf(status.down_mm - z_return_mm) > 0.1f &&
            Arm_LiftOnlyToMm(z_return_mm, ARM_BENCH_LIFT_RPM) != HAL_OK)
        {
            ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
            return;
        }
        status.state = ARM_BENCH_RAISING;
        z_step_ms = now;
        break;
    case ARM_BENCH_RAISING:
        if (fabsf(status.down_mm - z_return_mm) > 0.1f)
        {
            ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
            return;
        }
        status.state = z_grab ? ARM_BENCH_PICK_DONE :
                       status.z_held ? ARM_BENCH_Z_HELD : ARM_BENCH_READY;
        status.vision = (VisionTrackSample){0U, 0U, 0, 0, VISION_WAITING};
        Bench_ResetPid();
        break;
    case ARM_BENCH_RELEASING:
        if (now - z_step_ms >= ARM_PICK_PLACE_CLAW_WAIT_MS)
            status.state = status.z_held ? ARM_BENCH_Z_HELD : ARM_BENCH_READY;
        break;
    default:
        break;
    }
}

static void Bench_ExpirePick(uint32_t now)
{
    if (status.pick_pending && now - pick_request_ms >= ARM_BENCH_PICK_WAIT_MS)
    {
        status.pick_pending = still_started = 0U;
        status.z_error = ARM_BENCH_PICK_TIMEOUT;
    }
}

/* PID输出位置修正。低位跟随沿用原有行程和防撞条件。 */
static uint8_t Bench_UpdateTargets(float yaw_delta, float out_delta)
{
    if (!status.pose_valid) return 1U;
    const float out_target = Bench_Clamp(status.out_mm + out_delta, 0.0f, ARM_EXTEND_MAX_OUT_MM);
    const uint8_t extend = out_delta != 0.0f && out_target != status.out_mm;
    if ((extend || out_chasing) && Arm_PositionValid(out_target, status.down_mm))
    {
        const HAL_StatusTypeDef sent = Arm_TrackExtendToMm(out_target);
        if (sent == HAL_ERROR) return 0U;
        if (sent == HAL_OK) out_chasing = extend;
    }

    const float current = -g_gimbal_motion.actual_pos * BENCH_RAD_TO_DEG - yaw_turn_offset_deg;
    const float yaw_target = Bench_Clamp(current + yaw_delta, -GIMBAL_MAX_TARGET_DEG, GIMBAL_MAX_TARGET_DEG);
    const uint8_t turn = yaw_delta != 0.0f && yaw_target != current;
    if (turn || yaw_chasing)
    {
        if (!Gimbal_TrackPosition(-(yaw_target + yaw_turn_offset_deg) / BENCH_RAD_TO_DEG,
                                  ARM_BENCH_YAW_DEG_S))
            return 0U;
        yaw_chasing = turn;
    }
    return 1U;
}

void ArmBench_Poll(uint32_t now)
{
    Bench_ReadPose();
    if (setup_result == SETUP_BUSY && !ArmBench_Tracking())
    {
        Bench_PollSetup(now);
        return;
    }
    if (ArmBench_Active() &&
        (arm_motion_state == ARM_MOTION_ERROR || g_gimbal_motion.error != GIMBAL_MOTION_OK))
    {
        ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        return;
    }
    if (status.state == ARM_BENCH_PREPARING)
    {
        Bench_PollPrepare();
        return;
    }
    if (Bench_MovingZ())
    {
        Bench_PollZ(now);
        return;
    }
    if (!ArmBench_Tracking()) return;
    if (setup_result == SETUP_BUSY && (!status.pose_valid || now - host_ms > ARM_BENCH_Z_HEARTBEAT_MS))
    {
        ArmBench_Stop(status.pose_valid ? ARM_BENCH_TIMEOUT : ARM_BENCH_MOTION_FAULT);
        return;
    }
    Bench_ExpirePick(now);
    if (status.vision.status == VISION_OK &&
        now - last_receive + (uint32_t)status.vision.age_ms > ARM_BENCH_SAMPLE_MAX_AGE_MS)
    {
        status.vision.status = VISION_STALE;
        status.state = ARM_BENCH_FOLLOW;
        status.reason = ARM_BENCH_LOST;
        Bench_ResetPid();
    }
    /* 丢失图像时撤回旧目标，当前位置成为保持目标。 */
    if (status.vision.status != VISION_OK && !Bench_UpdateTargets(0.0f, 0.0f))
    {
        ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        return;
    }
    const uint8_t settled = Bench_Settled();
    if (settled && !was_settled) settled_ms = now;
    was_settled = settled;
}

static float Bench_PidStep(BenchPid *axis, float error, uint32_t now)
{
    Struct_PID *pid = &axis->pid;
    if (fabsf(error) <= ARM_BENCH_DEADBAND_PX)
    {
        pid->Integral_Error = 0.0f;
        axis->started = 0U;
        return 0.0f;
    }
    if (!axis->started) pid->Pre_Error = error;
    pid->D_T = axis->started ? Bench_Clamp((now - axis->last_ms) * 0.001f, 0.001f, 0.5f) : 0.1f;
    axis->started = 1U;
    axis->last_ms = now;
    PID_Set_Target(pid, error);
    PID_TIM_Calculate_PeriodElapsedCallback(pid);
    return PID_Get_Out(pid);
}

static void Bench_CheckPendingPick(const VisionTrackSample *sample, uint32_t now)
{
    Bench_ExpirePick(now);
    if (!status.pick_pending || now - pick_request_ms < sample->age_ms) return;
    const uint32_t capture_ms = now - sample->age_ms;
    if (!still_started || abs(sample->du - still_du) > ARM_BENCH_STILL_PX ||
        abs(sample->dv - still_dv) > ARM_BENCH_STILL_PX)
    {
        still_started = 1U;
        still_ms = capture_ms;
        still_du = sample->du;
        still_dv = sample->dv;
        return;
    }
    const uint32_t elapsed = capture_ms - still_ms;
    if (status.state == ARM_BENCH_ALIGNED && elapsed >= ARM_BENCH_STILL_MS &&
        elapsed < 0x80000000UL)
    {
        status.z_error = Bench_StartDescent(z_target_mm, 1U, now);
        status.pick_pending = 0U;
    }
}

static void Bench_CheckFixedTrackPick(const VisionTrackSample *sample, uint32_t now)
{
    const int du = sample->du - still_du;
    const int dv = sample->dv - still_dv;
    const int prev_du = sample->du - track_previous_du;
    const int prev_dv = sample->dv - track_previous_dv;
    const int tolerance_sq = ARM_BENCH_STILL_PX * ARM_BENCH_STILL_PX;
    if (!status.aligned_frames || du * du + dv * dv > tolerance_sq ||
        prev_du * prev_du + prev_dv * prev_dv > tolerance_sq)
    {
        still_du = sample->du;
        still_dv = sample->dv;
        status.aligned_frames = 0U;
    }
    track_previous_du = sample->du;
    track_previous_dv = sample->dv;
    if (++status.aligned_frames < 3U) return;
    if (!Arm_PositionValid(status.out_mm, setup_down) ||
        status.down_mm > setup_down + 0.2f || Claw_GetState() != CLAW_STATE_OPEN)
    {
        ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        return;
    }

    /* 用追踪后的实际 XY，沿用固定抓取的 Z、夹爪和收臂流程。 */
    setup_yaw = status.yaw_deg;
    setup_out = status.out_mm;
    setup_action = SETUP_FIXED_GRAB;
    setup_step = SETUP_LOWER;
    setup_tick = now;
    status.state = ARM_BENCH_STOPPED;
}

void ArmBench_Sample(const VisionTrackSample *sample, uint32_t now)
{
    if (!ArmBench_Tracking()) return;
    if (sample == NULL || sample->status != VISION_OK || sample->age_ms > ARM_BENCH_SAMPLE_MAX_AGE_MS ||
        sample->du < -639 || sample->du > 639 || sample->dv < -479 || sample->dv > 479)
    {
        uint8_t vision_status = VISION_CAMERA_ERROR;
        if (sample != NULL)
        {
            vision_status = VISION_INVALID;
            if (sample->status != VISION_OK)
                vision_status = sample->status;
            else if (sample->age_ms > ARM_BENCH_SAMPLE_MAX_AGE_MS)
                vision_status = VISION_STALE;
        }
        status.vision = (VisionTrackSample){0U, 0U, 0, 0, vision_status};
        status.state = ARM_BENCH_FOLLOW;
        status.reason = ARM_BENCH_LOST;
        Bench_ResetPid();
        return;
    }
    const uint32_t advance = sample->frame_id - last_frame_id;
    if (seen_frame && (advance == 0U || advance >= 0x80000000UL)) return;
    seen_frame = 1U;
    last_frame_id = sample->frame_id;
    last_receive = now;
    status.vision = *sample;
    Bench_ReadPose();
    if (!status.pose_valid)
    {
        Bench_ResetPid();
        return;
    }
    float yaw_error = ARM_BENCH_YAW_U * sample->du + ARM_BENCH_YAW_V * sample->dv;
    float out_error = ARM_BENCH_OUT_U * sample->du + ARM_BENCH_OUT_V * sample->dv;
    if (selected_axes == ARM_BENCH_EXTEND_ONLY) yaw_error = 0.0f;
    if (selected_axes == ARM_BENCH_YAW_ONLY) out_error = 0.0f;
    status.reason = ARM_BENCH_NO_REASON;
    const float yaw_delta = Bench_PidStep(&yaw_pid, yaw_error, now);
    const float out_delta = Bench_PidStep(&out_pid, out_error, now);
    if (!isfinite(yaw_delta) || !isfinite(out_delta) ||
        !Bench_UpdateTargets(yaw_delta, out_delta))
    {
        ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        return;
    }
    if (!Bench_Settled()) was_settled = 0U;

    if (fabsf(yaw_error) <= ARM_BENCH_DEADBAND_PX && fabsf(out_error) <= ARM_BENCH_DEADBAND_PX)
    {
        if (!was_settled || now - settled_ms < sample->age_ms)
        {
            if (setup_action == SETUP_FIXED_TRACK_GRAB && setup_result == SETUP_BUSY)
                Bench_ResetPid();
            return;
        }
        if (setup_action == SETUP_FIXED_TRACK_GRAB && setup_result == SETUP_BUSY)
        {
            Bench_CheckFixedTrackPick(sample, now);
            return;
        }
        if (status.aligned_frames < 3U) ++status.aligned_frames;
        if (status.aligned_frames >= 3U) status.state = ARM_BENCH_ALIGNED;
        Bench_CheckPendingPick(sample, now);
        return;
    }
    status.state = ARM_BENCH_FOLLOW;
    status.aligned_frames = 0U;
    still_started = 0U;
}

const ArmBenchStatus *ArmBench_GetStatus(void)
{
    return &status;
}
