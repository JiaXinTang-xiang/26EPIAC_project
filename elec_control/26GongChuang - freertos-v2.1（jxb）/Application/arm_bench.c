#include "arm_bench.h"
#include "arm_config.h"
#include "arm_motion.h"
#include "gimbal_control.h"
#include "alg_pid.h"
#include "servo_control.h"
#include <stdlib.h>
#include <math.h>

static ArmBenchStatus status = {.vision = {.status = VISION_WAITING}};
static Struct_PID yaw_pid, out_pid;
static float anchor_yaw, anchor_out;
static uint32_t last_receive, settled_ms, last_pid_ms, step_ms, last_frame_id;
static uint8_t selected_axes, step_active, seen_frame, pid_started;
static float z_target_mm;
static uint32_t z_step_ms, host_ms, still_ms, pick_request_ms;
static int16_t still_du, still_dv;
static uint8_t z_grab, still_started;
static enum { BENCH_PREP_STOW, BENCH_PREP_TURN, BENCH_PREP_AXES } prepare_step;

static float Bench_Clamp(float value, float low, float high)
{
    return fminf(fmaxf(value, low), high);
}

static uint8_t Bench_Settled(void)
{
    return (arm_motion_state == ARM_MOTION_IDLE || arm_motion_state == ARM_MOTION_DONE) &&
           g_gimbal_motion.phase == GIMBAL_MOTION_KEEP_POSITION &&
           g_gimbal_motion_request == 0U;
}

static void Bench_ReadPose(void)
{
    float yaw = -g_gimbal_motion.actual_pos * 57.2957795f;
    float out, down;
    status.pose_valid = Arm_GetPositionMm(2U, &out) == HAL_OK &&
                        Arm_GetPositionMm(1U, &down) == HAL_OK &&
                        g_gimbal_home.phase == 2U && g_gimbal_motion.error == GIMBAL_MOTION_OK &&
                        g_gimbal_can.rx.feedback_count != 0U &&
                        HAL_GetTick() - g_gimbal_can.rx.last_feedback_tick <= 300U &&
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
    PID_Init(&yaw_pid, ARM_BENCH_YAW_KP, ARM_BENCH_YAW_KI, ARM_BENCH_YAW_KD, 0.0f,
             ARM_BENCH_YAW_KI > 0.0f ? ARM_BENCH_YAW_STEP_DEG * 0.5f : 0.0f,
             ARM_BENCH_YAW_STEP_DEG, 0.1f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_DISABLE);
    PID_Init(&out_pid, ARM_BENCH_OUT_KP, ARM_BENCH_OUT_KI, ARM_BENCH_OUT_KD, 0.0f,
             ARM_BENCH_OUT_KI > 0.0f ? ARM_BENCH_OUT_STEP_MM * 0.5f : 0.0f,
             ARM_BENCH_OUT_STEP_MM, 0.1f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_DISABLE);
    pid_started = 0U;
    status.aligned_frames = 0U;
    still_started = 0U;
}

static uint8_t Bench_MovingZ(void)
{
    return status.state == ARM_BENCH_DESCENDING || status.state == ARM_BENCH_AT_DEPTH ||
           status.state == ARM_BENCH_RAISING || status.state == ARM_BENCH_RELEASING;
}

uint8_t ArmBench_Active(void)
{
    return (status.state >= ARM_BENCH_ARMED && status.state <= ARM_BENCH_ALIGNED) ||
           Bench_MovingZ() || status.state == ARM_BENCH_PICK_DONE;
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
    if (!Gimbal_MoveTo(ARM_BENCH_OBSERVE_ANGLE_DEG, ARM_BENCH_OBSERVE_SPEED_DEG_S))
        return 0U;
    prepare_step = BENCH_PREP_TURN;
    return 1U;
}

uint8_t ArmBench_Prepare(uint32_t now)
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
    host_ms = now;
    status.state = ARM_BENCH_PREPARING;
    return 1U;
}

static void Bench_PollPrepare(void)
{
    if (!Bench_Settled()) return;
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
        anchor_yaw = status.yaw_deg;
        anchor_out = status.out_mm;
        status.state = ARM_BENCH_READY;
        break;
    }
}

uint8_t ArmBench_Start(uint8_t axes, uint32_t now)
{
    Bench_ReadPose();
    if (axes > ARM_BENCH_YAW_ONLY || status.state != ARM_BENCH_READY ||
        !Bench_Settled() || !status.pose_valid) return 0U;
    selected_axes = axes;
    last_receive = settled_ms = now;
    seen_frame = step_active = 0U;
    status.state = ARM_BENCH_FOLLOW;
    status.reason = ARM_BENCH_NO_REASON;
    status.z_error = 0U;
    Bench_ResetPid();
    return 1U;
}

static uint8_t Bench_StartDescent(float down_mm, uint8_t grab, uint32_t now)
{
    if (fabsf(status.down_mm - ARM_BENCH_DOWN_MM) > 1.0f) return ARM_BENCH_NOT_READY;
    if (down_mm <= status.down_mm) return ARM_BENCH_Z_RANGE;
    if (!Arm_PositionValid(status.out_mm, down_mm)) return ARM_BENCH_Z_CLEARANCE;
    if (Claw_GetState() != CLAW_STATE_OPEN) return ARM_BENCH_CLAW_CLOSED;
    if (Arm_LiftOnlyToMm(down_mm, ARM_BENCH_LIFT_RPM) != HAL_OK)
        return ARM_BENCH_NOT_READY;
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
    if (!status.pose_valid || status.pick_pending ||
        (grab ? !ArmBench_Tracking() || selected_axes != ARM_BENCH_XY
              : status.state != ARM_BENCH_READY || !Bench_Settled()))
        return ARM_BENCH_NOT_READY;
    int32_t counts;
    if (!(down_mm > ARM_BENCH_DOWN_MM) || Arm_MmToCounts(1U, down_mm, &counts) != HAL_OK)
        return ARM_BENCH_Z_RANGE;
    if (Claw_GetState() != CLAW_STATE_OPEN) return ARM_BENCH_CLAW_CLOSED;
    status.z_error = 0U;
    if (!grab) return Bench_StartDescent(down_mm, 0U, now);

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

uint8_t ArmBench_Release(uint32_t now)
{
    Bench_ReadPose();
    if ((status.state != ARM_BENCH_PICK_DONE && status.state != ARM_BENCH_READY) ||
        !Bench_Settled() || !status.pose_valid ||
        fabsf(status.down_mm - ARM_BENCH_DOWN_MM) > 1.0f)
        return ARM_BENCH_NOT_READY;
    if (Claw_Open() != HAL_OK) return ARM_BENCH_MOTION_FAULT;
    z_step_ms = host_ms = now;
    status.state = ARM_BENCH_RELEASING;
    status.reason = status.z_error = 0U;
    return ARM_BENCH_NO_REASON;
}

void ArmBench_Heartbeat(uint32_t now)
{
    if ((status.state == ARM_BENCH_PREPARING || Bench_MovingZ()) &&
        now - host_ms > ARM_BENCH_STREAM_TIMEOUT_MS)
        ArmBench_Stop(ARM_BENCH_TIMEOUT);
    else
        host_ms = now;
}

void ArmBench_Stop(uint8_t reason)
{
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
                   g_gimbal_motion.error != GIMBAL_MOTION_OK || Bench_MovingZ() ||
                   status.state == ARM_BENCH_PREPARING
        ? ARM_BENCH_FAULT : ARM_BENCH_STOPPED;
    status.reason = reason;
    status.pick_pending = status.z_error = 0U;
    status.vision = (VisionTrackSample){0U, 0U, 0, 0, VISION_WAITING};
    Bench_ResetPid();
}

static void Bench_PollZ(uint32_t now)
{
    if (now - host_ms > ARM_BENCH_STREAM_TIMEOUT_MS)
    {
        ArmBench_Stop(ARM_BENCH_TIMEOUT);
        return;
    }
    if (!status.pose_valid || g_gimbal_motion.phase != GIMBAL_MOTION_KEEP_POSITION ||
        g_gimbal_motion_request != 0U || now - z_step_ms > ARM_BENCH_Z_TIMEOUT_MS)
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
        status.state = ARM_BENCH_AT_DEPTH;
        z_step_ms = now;
        break;
    case ARM_BENCH_AT_DEPTH:
        if (now - z_step_ms < ARM_PICK_PLACE_CLAW_WAIT_MS) return;
        if (Arm_LiftOnlyToMm(ARM_BENCH_DOWN_MM, ARM_BENCH_LIFT_RPM) != HAL_OK)
        {
            ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
            return;
        }
        status.state = ARM_BENCH_RAISING;
        z_step_ms = now;
        break;
    case ARM_BENCH_RAISING:
        if (fabsf(status.down_mm - ARM_BENCH_DOWN_MM) > 0.1f)
        {
            ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
            return;
        }
        status.state = z_grab ? ARM_BENCH_PICK_DONE : ARM_BENCH_READY;
        status.vision = (VisionTrackSample){0U, 0U, 0, 0, VISION_WAITING};
        Bench_ResetPid();
        break;
    case ARM_BENCH_RELEASING:
        if (now - z_step_ms >= ARM_PICK_PLACE_CLAW_WAIT_MS)
            status.state = ARM_BENCH_READY;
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

void ArmBench_Poll(uint32_t now)
{
    Bench_ReadPose();
    if (ArmBench_Active() &&
        (arm_motion_state == ARM_MOTION_ERROR || g_gimbal_motion.error != GIMBAL_MOTION_OK))
    {
        ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        return;
    }
    if (status.state == ARM_BENCH_PREPARING)
    {
        if (now - host_ms > ARM_BENCH_STREAM_TIMEOUT_MS)
            ArmBench_Stop(ARM_BENCH_TIMEOUT);
        else if (!status.pose_valid)
            ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        else
            Bench_PollPrepare();
        return;
    }
    if (Bench_MovingZ())
    {
        Bench_PollZ(now);
        return;
    }
    if (!ArmBench_Tracking()) return;
    Bench_ExpirePick(now);
    if (now - last_receive > ARM_BENCH_SAMPLE_MAX_AGE_MS)
    {
        status.vision.status = VISION_STALE;
        status.state = ARM_BENCH_FOLLOW;
        status.reason = ARM_BENCH_LOST;
        Bench_ResetPid();
    }
    if (step_active && now - step_ms > ARM_BENCH_STEP_TIMEOUT_MS && !Bench_Settled())
    {
        ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        return;
    }
    if (now - last_receive > ARM_BENCH_STREAM_TIMEOUT_MS)
    {
        ArmBench_Stop(ARM_BENCH_TIMEOUT);
        return;
    }
    if (step_active && Bench_Settled())
    {
        step_active = 0U;
        settled_ms = now;
    }
}

static float Bench_PidStep(Struct_PID *pid, float error, float dt)
{
    if (fabsf(error) <= ARM_BENCH_DEADBAND_PX)
    {
        pid->Integral_Error = pid->Pre_Error = 0.0f;
        return 0.0f;
    }
    if (!pid_started) pid->Pre_Error = error;
    pid->D_T = dt;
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

void ArmBench_Sample(const VisionTrackSample *sample, uint32_t now)
{
    if (!ArmBench_Tracking()) return;
    if (now - last_receive > ARM_BENCH_STREAM_TIMEOUT_MS)
    {
        ArmBench_Stop(ARM_BENCH_TIMEOUT);
        return;
    }
    if (sample->status != VISION_OK || sample->age_ms > ARM_BENCH_SAMPLE_MAX_AGE_MS ||
        sample->du < -639 || sample->du > 639 || sample->dv < -479 || sample->dv > 479)
    {
        status.vision = (VisionTrackSample){0U, 0U, 0, 0,
            sample->status != VISION_OK ? sample->status
            : sample->age_ms > ARM_BENCH_SAMPLE_MAX_AGE_MS ? VISION_STALE : VISION_INVALID};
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
    if (step_active || !Bench_Settled() || now - settled_ms <= (uint32_t)sample->age_ms + 30U) return;

    Bench_ReadPose();
    if (!status.pose_valid)
    {
        Bench_ResetPid();
        return;
    }
    if (fabsf(status.down_mm - ARM_BENCH_DOWN_MM) > 1.0f)
    {
        ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        return;
    }
    float yaw_error = ARM_BENCH_YAW_U * sample->du + ARM_BENCH_YAW_V * sample->dv;
    float out_error = ARM_BENCH_OUT_U * sample->du + ARM_BENCH_OUT_V * sample->dv;
    if (selected_axes == ARM_BENCH_EXTEND_ONLY) yaw_error = 0.0f;
    if (selected_axes == ARM_BENCH_YAW_ONLY) out_error = 0.0f;
    status.reason = ARM_BENCH_NO_REASON;
    if (fabsf(yaw_error) <= ARM_BENCH_DEADBAND_PX && fabsf(out_error) <= ARM_BENCH_DEADBAND_PX)
    {
        if (status.aligned_frames < 3U) ++status.aligned_frames;
        if (status.aligned_frames >= 3U) status.state = ARM_BENCH_ALIGNED;
        yaw_pid.Integral_Error = out_pid.Integral_Error = 0.0f;
        pid_started = 0U;
        Bench_CheckPendingPick(sample, now);
        return;
    }
    status.state = ARM_BENCH_FOLLOW;
    status.aligned_frames = 0U;
    still_started = 0U;
    const float dt = pid_started ? Bench_Clamp((now - last_pid_ms) * 0.001f, 0.05f, 0.5f) : 0.1f;
    float yaw_step = Bench_PidStep(&yaw_pid, yaw_error, dt);
    float out_step = Bench_PidStep(&out_pid, out_error, dt);
    pid_started = 1U;
    last_pid_ms = now;

    float current_yaw = anchor_yaw + remainderf(status.yaw_deg - anchor_yaw, 360.0f);
    float yaw = Bench_Clamp(current_yaw + yaw_step, anchor_yaw - ARM_BENCH_YAW_RANGE_DEG,
                            anchor_yaw + ARM_BENCH_YAW_RANGE_DEG);
    float out = Bench_Clamp(status.out_mm + out_step, fmaxf(0.0f, anchor_out - ARM_BENCH_OUT_RANGE_MM),
                            anchor_out + ARM_BENCH_OUT_RANGE_MM);
    int32_t counts;
    if (!isfinite(yaw_step) || !isfinite(out_step) || Arm_MmToCounts(2U, out, &counts) != HAL_OK)
    {
        ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        return;
    }
    uint8_t move_out = fabsf(out - status.out_mm) >= 0.25f;
    uint8_t move_yaw = fabsf(yaw - current_yaw) >= 0.12f;
    if (!move_out && !move_yaw)
    {
        status.reason = (fabsf(yaw_step) >= 0.12f || fabsf(out_step) >= 0.25f)
            ? ARM_BENCH_LIMIT : ARM_BENCH_NO_REASON;
        return;
    }
    if ((move_out && Arm_ExtendToMm(out, ARM_BENCH_EXTEND_RPM) != HAL_OK) ||
        (move_yaw && !Gimbal_MoveTo(remainderf(yaw, 360.0f), ARM_BENCH_YAW_DEG_S)))
    {
        ArmBench_Stop(ARM_BENCH_MOTION_FAULT);
        return;
    }
    step_active = 1U;
    step_ms = now;
}

const ArmBenchStatus *ArmBench_GetStatus(void)
{
    return &status;
}
