/* 上电回零由 arm_homing.inc 管理，普通任务仅接收毫米绝对目标。 */
#include "arm_motion.h"

#include "arm_homing.inc"

volatile ArmMotionState arm_motion_state = ARM_MOTION_WAIT_HOME;
volatile ArmMotionError arm_motion_error = ARM_MOTION_ERROR_NONE;

#define ARM_MOVE_BOTH_AXES 3U

typedef struct {
    uint8_t addr;
    int32_t target;
    uint16_t speed;
    int32_t extend_target;
    uint16_t extend_speed;
    uint8_t hold_extend;
} ArmMoveRequest;

typedef struct {
    int32_t last_position;
    uint32_t last_progress;
} ArmMoveProgress;

/* 所有请求共用一个槽，发布 PENDING 前写完两轴参数。 */
static ArmMoveRequest motion_request;
static uint32_t motion_request_tick;
static volatile uint8_t motion_stop_requested;
static uint32_t motion_fault_tick;
static uint8_t clearance_locked;
static uint8_t extend_tracking, extend_target_pending;

typedef struct {
    uint32_t magnitude_counts;
    float distance_mm;
} MotorDistancePoint;

/* 位置计数用正的大小表示，真正下发时取负号。
 * 1号按丝杆导程用两个端点线性换算，2号按实测点分段插值。
 * 两轴正向和反向换算共用各自的表。 */
static const MotorDistancePoint lift_distance_points[] = {
    ARM_LIFT_DISTANCE_POINTS
};
static const MotorDistancePoint extend_distance_points[] = {
    ARM_EXTEND_DISTANCE_POINTS
};

static const MotorDistancePoint *Arm_GetDistancePoints(uint8_t addr, uint8_t *count)
{
    if (addr == 1)
    {
        *count = sizeof(lift_distance_points) / sizeof(lift_distance_points[0]);
        return lift_distance_points;
    }
    if (addr == 2)
    {
        *count = sizeof(extend_distance_points) / sizeof(extend_distance_points[0]);
        return extend_distance_points;
    }
    return NULL;
}

HAL_StatusTypeDef Arm_MmToCounts(uint8_t addr, float distance_mm, int32_t *counts)
{
    if (counts == NULL)
        return HAL_ERROR;
    uint8_t count = 0;
    const MotorDistancePoint *points = Arm_GetDistancePoints(addr, &count);
    if (points == NULL)
        return HAL_ERROR;
    /* 这种比较同时拒绝负值、超量程、非数和无穷大，不静默截断运动目标。 */
    float max_distance_mm = points[count - 1].distance_mm;
    if (addr == 2)
        max_distance_mm = ARM_EXTEND_MAX_OUT_MM;
    if (!(distance_mm >= 0.0f && distance_mm <= max_distance_mm))
        return HAL_ERROR;

    for (uint8_t i = 1; i < count; i++)
    {
        if (distance_mm > points[i].distance_mm)
            continue;
        float ratio = (distance_mm - points[i - 1].distance_mm) /
                      (points[i].distance_mm - points[i - 1].distance_mm);
        float magnitude = points[i - 1].magnitude_counts +
                          ratio * (points[i].magnitude_counts - points[i - 1].magnitude_counts);
        int32_t target = -(int32_t)(magnitude + 0.5f);
        int32_t lower_limit = STEP_MOTOR1_RIGHT_LIMIT_COUNTS;
        if (addr == 2)
            lower_limit = STEP_MOTOR2_RIGHT_LIMIT_COUNTS;
        if (target < lower_limit || target > STEP_MOTOR_LEFT_LIMIT_COUNTS)
            return HAL_ERROR;
        *counts = target;
        return HAL_OK;
    }
    return HAL_ERROR;
}

uint8_t Arm_PositionValid(float out_mm, float down_mm)
{
    int32_t lift, extend;
    return Arm_MmToCounts(1U, down_mm, &lift) == HAL_OK &&
           Arm_MmToCounts(2U, out_mm, &extend) == HAL_OK &&
           (lift > ARM_CLEARANCE_ENTER_COUNTS + ARM_MOTION_ARRIVAL_COUNTS ||
            extend <= ARM_CLEARANCE_TARGET_COUNTS);
}

static HAL_StatusTypeDef Arm_QueueMove(const ArmMoveRequest *request)
{
    HAL_StatusTypeDef result = HAL_OK;
    taskENTER_CRITICAL();
    if (Arm_GetHomeStatus() != ARM_HOME_DONE ||
        arm_motion_state == ARM_MOTION_ERROR)
        result = HAL_ERROR;
    else if (Arm_HomingIsActive() ||
             (arm_motion_state != ARM_MOTION_IDLE &&
              arm_motion_state != ARM_MOTION_DONE))
        result = HAL_BUSY;
    else
    {
        motion_request = *request;
        extend_tracking = extend_target_pending = 0U;
        motion_request_tick = HAL_GetTick();
        arm_motion_error = ARM_MOTION_ERROR_NONE;
        arm_motion_state = ARM_MOTION_PENDING;
    }
    taskEXIT_CRITICAL();
    return result;
}

static HAL_StatusTypeDef Arm_RequestMoveMm(uint8_t addr, float distance_mm, uint16_t speed_rpm,
                                          uint8_t hold_extend)
{
    ArmMoveRequest request = {addr, 0, speed_rpm, 0, 0U, hold_extend};
    if (speed_rpm == 0 || Arm_MmToCounts(addr, distance_mm, &request.target) != HAL_OK)
        return HAL_ERROR;
    return Arm_QueueMove(&request);
}

HAL_StatusTypeDef Arm_LiftToMm(float down_mm, uint16_t speed_rpm)
{
    return Arm_RequestMoveMm(1, down_mm, speed_rpm, 0U);
}

HAL_StatusTypeDef Arm_LiftOnlyToMm(float down_mm, uint16_t speed_rpm)
{
    return Arm_RequestMoveMm(1, down_mm, speed_rpm, 1U);
}

HAL_StatusTypeDef Arm_ExtendToMm(float out_mm, uint16_t speed_rpm)
{
    return Arm_RequestMoveMm(2, out_mm, speed_rpm, 0U);
}

HAL_StatusTypeDef Arm_TrackExtendToMm(float out_mm)
{
    int32_t target;
    if (Arm_MmToCounts(2U, out_mm, &target) != HAL_OK) return HAL_ERROR;

    HAL_StatusTypeDef result = HAL_BUSY;
    taskENTER_CRITICAL();
    if (Arm_GetHomeStatus() != ARM_HOME_DONE || arm_motion_state == ARM_MOTION_ERROR)
        result = HAL_ERROR;
    else if (!motion_stop_requested && !Arm_HomingIsActive())
    {
        if (arm_motion_state == ARM_MOTION_IDLE || arm_motion_state == ARM_MOTION_DONE)
        {
            motion_request = (ArmMoveRequest){2U, target, ARM_BENCH_EXTEND_RPM, 0, 0U, 0U};
            motion_request_tick = HAL_GetTick();
            extend_tracking = 1U;
            extend_target_pending = 0U;
            arm_motion_error = ARM_MOTION_ERROR_NONE;
            arm_motion_state = ARM_MOTION_PENDING;
            result = HAL_OK;
        }
        else if (extend_tracking && (arm_motion_state == ARM_MOTION_PENDING ||
                                     arm_motion_state == ARM_MOTION_MOVING))
        {
            /* 单槽覆盖，运动任务只消费最新目标。 */
            motion_request.target = target;
            extend_target_pending = 1U;
            result = HAL_OK;
        }
    }
    taskEXIT_CRITICAL();
    return result;
}

HAL_StatusTypeDef Arm_MoveBothToMm(float down_mm, float out_mm,
                                  uint16_t lift_rpm, uint16_t extend_rpm)
{
    ArmMoveRequest request = {ARM_MOVE_BOTH_AXES, 0, lift_rpm, 0, extend_rpm, 0U};
    if (lift_rpm == 0U || extend_rpm == 0U ||
        Arm_MmToCounts(1U, down_mm, &request.target) != HAL_OK ||
        Arm_MmToCounts(2U, out_mm, &request.extend_target) != HAL_OK ||
        (request.target <= ARM_CLEARANCE_ENTER_COUNTS + ARM_MOTION_ARRIVAL_COUNTS &&
         request.extend_target > ARM_CLEARANCE_TARGET_COUNTS))
        return HAL_ERROR;
    return Arm_QueueMove(&request);
}

uint8_t Arm_IsBusy(void)
{
    uint8_t busy;
    taskENTER_CRITICAL();
    busy = Arm_HomingIsActive() ||
           (Arm_GetHomeStatus() != ARM_HOME_FAILED &&
            arm_motion_state == ARM_MOTION_WAIT_HOME) ||
           arm_motion_state == ARM_MOTION_PENDING ||
           arm_motion_state == ARM_MOTION_CLEARANCE ||
           arm_motion_state == ARM_MOTION_MOVING ||
           arm_motion_state == ARM_MOTION_MOVING_BOTH;
    taskEXIT_CRITICAL();
    return busy;
}

HAL_StatusTypeDef Arm_GetPositionMm(uint8_t addr, float *distance_mm)
{
    if (distance_mm == NULL || Arm_GetHomeStatus() != ARM_HOME_DONE)
        return HAL_ERROR;
    uint8_t count = 0;
    const MotorDistancePoint *points = Arm_GetDistancePoints(addr, &count);
    if (points == NULL)
        return HAL_ERROR;
    StepMotorMotionFeedback feedback;
    HAL_StatusTypeDef result = StepMotor_GetMotionFeedback(addr, &feedback);
    if (result != HAL_OK)
        return result;

    /* 仅反馈显示允许零点/标定端点附近的到位余量，避免几计数波动导致读数无效。
     * 发出的运动目标在上面的换算函数中严格检查，不靠这个余量扩大行程。 */
    int64_t magnitude = -(int64_t)feedback.position;
    uint32_t maximum = points[count - 1].magnitude_counts;
    if (magnitude < -ARM_MOTION_ARRIVAL_COUNTS ||
        magnitude > (int64_t)maximum + ARM_MOTION_ARRIVAL_COUNTS)
        return HAL_ERROR;
    if (magnitude < 0)
        magnitude = 0;
    if (magnitude > maximum)
        magnitude = maximum;

    for (uint8_t i = 1; i < count; i++)
    {
        if (magnitude > points[i].magnitude_counts)
            continue;
        float ratio = (float)(magnitude - points[i - 1].magnitude_counts) /
                      (points[i].magnitude_counts - points[i - 1].magnitude_counts);
        *distance_mm = points[i - 1].distance_mm +
                       ratio * (points[i].distance_mm - points[i - 1].distance_mm);
        return HAL_OK;
    }
    return HAL_ERROR;
}

void Arm_RequestMotionStop(void)
{
    motion_stop_requested = 1U;
}

/* 停止两轴，避让失败时也不能留下另一轴继续运动。 */
static HAL_StatusTypeDef Arm_StopBoth(void)
{
    HAL_StatusTypeDef lift_result = StepMotor_SpeedMode_Run(1, 0, 1, 0.0f);
    HAL_StatusTypeDef extend_result = StepMotor_SpeedMode_Run(2, 0, 1, 0.0f);
    if (lift_result != HAL_OK)
        return lift_result;
    return extend_result;
}

static void Arm_MotionFail(ArmMotionError error)
{
    HAL_StatusTypeDef stopped = Arm_StopBoth();
    motion_fault_tick = HAL_GetTick();
    arm_motion_error = error;
    if (stopped != HAL_OK)
        arm_motion_error = ARM_MOTION_ERROR_STOP;
    arm_motion_state = ARM_MOTION_ERROR;
}

uint8_t Arm_TryRecoverStoppedMotion(void)
{
    StepMotorMotionFeedback lift, extend;
    if (!Arm_HomingSucceeded() || arm_motion_state != ARM_MOTION_ERROR ||
        StepMotor_GetMotionFeedback(1U, &lift) != HAL_OK ||
        StepMotor_GetMotionFeedback(2U, &extend) != HAL_OK ||
        (int32_t)(lift.position_tick_ms - motion_fault_tick) <= 0 ||
        (int32_t)(extend.position_tick_ms - motion_fault_tick) <= 0 ||
        (int32_t)(lift.speed_tick_ms - motion_fault_tick) <= 0 ||
        (int32_t)(extend.speed_tick_ms - motion_fault_tick) <= 0 ||
        lift.speed_rpm != 0 || extend.speed_rpm != 0 ||
        lift.position < STEP_MOTOR1_RIGHT_LIMIT_COUNTS || lift.position > STEP_MOTOR_LEFT_LIMIT_COUNTS ||
        extend.position < STEP_MOTOR2_RIGHT_LIMIT_COUNTS || extend.position > STEP_MOTOR_LEFT_LIMIT_COUNTS ||
        (lift.position <= ARM_CLEARANCE_RELEASE_COUNTS && extend.position > ARM_CLEARANCE_EXTEND_COUNTS))
        return 0U;

    uint8_t recovered = 0U;
    taskENTER_CRITICAL();
    if (arm_motion_state == ARM_MOTION_ERROR &&
        (arm_motion_error == ARM_MOTION_ERROR_ABORTED ||
         arm_motion_error == ARM_MOTION_ERROR_FEEDBACK_LOST ||
         arm_motion_error == ARM_MOTION_ERROR_NOT_SETTLED))
    {
        motion_stop_requested = 0U;
        extend_tracking = extend_target_pending = 0U;
        clearance_locked = lift.position <= ARM_CLEARANCE_RELEASE_COUNTS;
        arm_motion_error = ARM_MOTION_ERROR_NONE;
        arm_motion_state = ARM_MOTION_IDLE;
        recovered = 1U;
    }
    taskEXIT_CRITICAL();
    return recovered;
}

/* 移动许可和目标范围由调用方检查，再转成驱动器方向和脉冲数。 */
static ArmMotionError Arm_SendPosition(uint8_t addr, int32_t target, uint16_t speed)
{
    uint8_t direction = target < 0 ? 1U : 0U;
    uint32_t magnitude = target < 0 ? (uint32_t)(-(int64_t)target) : (uint32_t)target;
    uint8_t acceleration = 1U;
    if (addr == 1U)
        acceleration = ARM_LIFT_POSITION_ACCELERATION;
    if (StepMotor_AbPositionMode_AbRun(addr, direction, acceleration, speed, magnitude) != HAL_OK)
        return ARM_MOTION_ERROR_SEND;
    return ARM_MOTION_ERROR_NONE;
}

/* 发送前沿用本周期已校验的新鲜反馈，避免再次读取造成前后判断不一致。 */
static ArmMotionError Arm_SendCheckedPosition(uint8_t addr, int32_t target, uint16_t speed,
                                             const StepMotorMotionFeedback *lift,
                                             const StepMotorMotionFeedback *extend,
                                             uint8_t tracking_update)
{
    /* 仅视觉伸缩续发允许2号仍在运动，1号必须保持观察高度。 */
    if (lift->speed_rpm != 0 || (!tracking_update && extend->speed_rpm != 0))
        return ARM_MOTION_ERROR_NOT_SETTLED;

    int32_t lower_limit;
    if (addr == 1)
        lower_limit = STEP_MOTOR1_RIGHT_LIMIT_COUNTS;
    else if (addr == 2)
        lower_limit = STEP_MOTOR2_RIGHT_LIMIT_COUNTS;
    else
        return ARM_MOTION_ERROR_LIMIT;
    if (target < lower_limit || target > STEP_MOTOR_LEFT_LIMIT_COUNTS)
        return ARM_MOTION_ERROR_LIMIT;
    if (addr == 1 && target <= ARM_CLEARANCE_ENTER_COUNTS &&
        extend->position > ARM_CLEARANCE_EXTEND_COUNTS)
        return ARM_MOTION_ERROR_COLLISION_GUARD;
    if (addr == 2 && target > ARM_CLEARANCE_EXTEND_COUNTS &&
        (lift->position <= ARM_CLEARANCE_RELEASE_COUNTS || clearance_locked))
        return ARM_MOTION_ERROR_COLLISION_GUARD;

    return Arm_SendPosition(addr, target, speed);
}

/* 两类反馈都须晚于发令。两轴同时走时各自判断到位和无进展。 */
static uint8_t Arm_PositionArrived(uint8_t addr, const StepMotorMotionFeedback *feedback, int32_t target,
                                   uint32_t start, uint32_t now, ArmMoveProgress *progress)
{
    /* 跟随目标可能比反馈更新得快。有效位置变化计入运动进展，
     * 只有确认到位才要求位置和转速都晚于最近一次发令。 */
    if (feedback->position != progress->last_position)
    {
        progress->last_position = feedback->position;
        progress->last_progress = now;
    }
    if ((int32_t)(feedback->position_tick_ms - start) <= 0 ||
        (int32_t)(feedback->speed_tick_ms - start) <= 0)
        return 0U;
    int64_t error = (int64_t)feedback->position - target;
    int32_t outside_tolerance = ARM_MOTION_ARRIVAL_COUNTS;
    /* 回缩后允许伸缩轴留在原有运输姿态范围内。其他方向仍使用普通位置容差。 */
    if (addr == 2U && target == 0)
        outside_tolerance = ARM_EXTEND_RETRACT_TOLERANCE_COUNTS;
    return error >= -outside_tolerance && error <= ARM_MOTION_ARRIVAL_COUNTS &&
           feedback->speed_rpm == 0;
}

void Arm_MotionTask(void *pvParameters)
{
    (void)pvParameters;
    TickType_t last_wake = xTaskGetTickCount();
    uint8_t active_addr = 0;
    int32_t active_target = 0;
    uint32_t operation_start = 0;
    uint32_t target_sent_tick = 0;
    uint32_t track_wait_start = 0;
    uint8_t track_waiting_for_lift = 0U;
    ArmMoveProgress progress = {0};
    ArmMoveProgress extend_progress = {0};
    uint32_t handoff_start = 0;
    uint8_t handoff_started = 0;

    for (;;)
    {
        /* 回零内部独立控制1号20ms、2号5ms查询节拍。 */
        Arm_HomingPoll();
        uint32_t period_ms = 20U;
        if (Arm_HomingIsActive())
            period_ms = 5U;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(period_ms));
        if (Arm_GetHomeStatus() == ARM_HOME_FAILED)
        {
            /* 回零失败的停机由回零模块负责，不向驱动器叠加普通运动命令。 */
            arm_motion_error = ARM_MOTION_ERROR_HOME_FAILED;
            arm_motion_state = ARM_MOTION_ERROR;
            continue;
        }
        if (Arm_HomingIsActive() || Arm_GetHomeStatus() != ARM_HOME_DONE)
            continue;
        if (arm_motion_state == ARM_MOTION_ERROR)
            continue;
        if (motion_stop_requested)
        {
            motion_stop_requested = 0U;
            Arm_MotionFail(ARM_MOTION_ERROR_ABORTED);
            continue;
        }

        StepMotorMotionFeedback lift;
        StepMotorMotionFeedback extend;
        if (arm_motion_state == ARM_MOTION_WAIT_HOME)
        {
            /* 2号回零期间1号反馈会过期。让后台重新轮询两轴，不固定延时，
             * 交接中没有普通运动，不发送停止命令，也不立即报反馈丢失。 */
            uint32_t handoff_now = HAL_GetTick();
            if (!handoff_started)
            {
                handoff_started = 1;
                handoff_start = handoff_now;
            }
            if (handoff_now - handoff_start >= ARM_MOTION_HANDOFF_TIMEOUT_MS)
            {
                arm_motion_error = ARM_MOTION_ERROR_HANDOFF_TIMEOUT;
                arm_motion_state = ARM_MOTION_ERROR;
            }
            else if (StepMotor_GetMotionFeedback(1, &lift) == HAL_OK &&
                     StepMotor_GetMotionFeedback(2, &extend) == HAL_OK &&
                     (int32_t)(lift.position_tick_ms - handoff_start) > 0 &&
                     (int32_t)(lift.speed_tick_ms - handoff_start) > 0 &&
                     (int32_t)(extend.position_tick_ms - handoff_start) > 0 &&
                     (int32_t)(extend.speed_tick_ms - handoff_start) > 0 &&
                     lift.speed_rpm == 0 && extend.speed_rpm == 0)
            {
                /* 交接也检查当前低位姿态，异常只锁定，不插入普通Stop命令。 */
                if (lift.position <= ARM_CLEARANCE_ENTER_COUNTS &&
                    extend.position > ARM_CLEARANCE_EXTEND_COUNTS)
                {
                    arm_motion_error = ARM_MOTION_ERROR_COLLISION_GUARD;
                    arm_motion_state = ARM_MOTION_ERROR;
                }
                else
                {
                    clearance_locked = 0;
                    if (lift.position <= ARM_CLEARANCE_ENTER_COUNTS)
                        clearance_locked = 1;
                    arm_motion_state = ARM_MOTION_IDLE;
                }
            }
            continue;
        }
        if (StepMotor_GetMotionFeedback(1, &lift) != HAL_OK ||
            StepMotor_GetMotionFeedback(2, &extend) != HAL_OK)
        {
            Arm_MotionFail(ARM_MOTION_ERROR_FEEDBACK_LOST);
            continue;
        }
        if (lift.position <= ARM_CLEARANCE_ENTER_COUNTS)
            clearance_locked = 1;
        else if (lift.position > ARM_CLEARANCE_RELEASE_COUNTS)
            clearance_locked = 0;
        uint8_t low_descent = arm_motion_state == ARM_MOTION_MOVING && active_addr == 1 &&
                              active_target <= ARM_CLEARANCE_ENTER_COUNTS;
        /* 空闲时仍检查低位防撞，不依赖已删除的测试步数。 */
        if ((clearance_locked || low_descent) && extend.position > ARM_CLEARANCE_EXTEND_COUNTS)
        {
            Arm_MotionFail(ARM_MOTION_ERROR_COLLISION_GUARD);
            continue;
        }
        uint32_t now = HAL_GetTick();
        uint8_t axes_stopped = lift.speed_rpm == 0 && extend.speed_rpm == 0;
        if (arm_motion_state == ARM_MOTION_PENDING)
        {
            /* 反馈偶尔会在停稳后短暂跳动。等新的零转速反馈，再启动下一段。 */
            if (!axes_stopped)
            {
                if (now - motion_request_tick >= ARM_MOTION_SETTLE_TIMEOUT_MS)
                    Arm_MotionFail(ARM_MOTION_ERROR_NOT_SETTLED);
                continue;
            }

            taskENTER_CRITICAL();
            active_addr = motion_request.addr;
            active_target = motion_request.target;
            uint16_t active_speed = motion_request.speed;
            extend_target_pending = 0U;
            taskEXIT_CRITICAL();
            if (motion_request.hold_extend &&
                active_target <= ARM_CLEARANCE_ENTER_COUNTS + ARM_MOTION_ARRIVAL_COUNTS &&
                extend.position > ARM_CLEARANCE_TARGET_COUNTS)
            {
                Arm_MotionFail(ARM_MOTION_ERROR_COLLISION_GUARD);
                continue;
            }
            if (active_addr == ARM_MOVE_BOTH_AXES)
            {
                uint8_t low_target = active_target <= ARM_CLEARANCE_ENTER_COUNTS + ARM_MOTION_ARRIVAL_COUNTS;
                uint8_t lift_before_retract = clearance_locked &&
                                              motion_request.extend_target > ARM_CLEARANCE_EXTEND_COUNTS;
                if ((clearance_locked && low_target) ||
                    (lift_before_retract && active_target <= ARM_CLEARANCE_RELEASE_COUNTS + ARM_MOTION_ARRIVAL_COUNTS))
                {
                    Arm_MotionFail(ARM_MOTION_ERROR_COLLISION_GUARD);
                    continue;
                }
                if (low_target)
                {
                    /* 进入低位时，先到指定伸出量再下降。 */
                    active_addr = 2U;
                    active_target = motion_request.extend_target;
                    active_speed = motion_request.extend_speed;
                    arm_motion_state = ARM_MOTION_CLEARANCE;
                }
                else if (lift_before_retract)
                {
                    /* 已在低位时，保持伸出量，先抬到可缩回的高度。 */
                    active_addr = 1U;
                    arm_motion_state = ARM_MOTION_CLEARANCE;
                }
                else
                {
                    /* 普通高度同一周期发两轴目标，任一发送失败就停止两轴。 */
                    operation_start = now;
                    progress.last_position = lift.position;
                    progress.last_progress = now;
                    extend_progress.last_position = extend.position;
                    extend_progress.last_progress = now;
                    arm_motion_state = ARM_MOTION_MOVING_BOTH;
                    ArmMotionError sent = Arm_SendPosition(2U, motion_request.extend_target,
                                                          motion_request.extend_speed);
                    if (sent == ARM_MOTION_ERROR_NONE)
                        sent = Arm_SendPosition(1U, active_target, active_speed);
                    if (sent != ARM_MOTION_ERROR_NONE) Arm_MotionFail(sent);
                    continue;
                }
            }
            else if (!motion_request.hold_extend &&
                active_addr == 1 && active_target <= ARM_CLEARANCE_ENTER_COUNTS &&
                extend.position > ARM_CLEARANCE_EXTEND_COUNTS)
            {
                active_addr = 2;
                active_target = ARM_CLEARANCE_TARGET_COUNTS;
                active_speed = ARM_CLEARANCE_SPEED_RPM;
                arm_motion_state = ARM_MOTION_CLEARANCE;
            }
            else
                arm_motion_state = ARM_MOTION_MOVING;
            progress.last_position = lift.position;
            if (active_addr == 2)
                progress.last_position = extend.position;
            operation_start = now;
            target_sent_tick = now;
            track_waiting_for_lift = 0U;
            progress.last_progress = now;
            ArmMotionError error = Arm_SendCheckedPosition(active_addr, active_target, active_speed, &lift, &extend, 0U);
            if (error != ARM_MOTION_ERROR_NONE)
                Arm_MotionFail(error);
            continue;
        }
        if (arm_motion_state == ARM_MOTION_MOVING_BOTH)
        {
            uint8_t lift_arrived = Arm_PositionArrived(1U, &lift, motion_request.target,
                                                      operation_start, now, &progress);
            uint8_t extend_arrived = Arm_PositionArrived(2U, &extend, motion_request.extend_target,
                                                        operation_start, now, &extend_progress);
            if (lift_arrived && extend_arrived)
                arm_motion_state = ARM_MOTION_DONE;
            else if (now - operation_start >= ARM_MOTION_TIMEOUT_MS)
                Arm_MotionFail(ARM_MOTION_ERROR_MOVE_TIMEOUT);
            else if ((!lift_arrived && now - progress.last_progress >= ARM_MOTION_NO_PROGRESS_MS) ||
                     (!extend_arrived && now - extend_progress.last_progress >= ARM_MOTION_NO_PROGRESS_MS))
                Arm_MotionFail(ARM_MOTION_ERROR_NO_PROGRESS);
            continue;
        }
        if (arm_motion_state != ARM_MOTION_CLEARANCE &&
            arm_motion_state != ARM_MOTION_MOVING)
            continue;

        StepMotorMotionFeedback feedback = lift;
        if (active_addr == 2)
            feedback = extend;
        if (extend_tracking && arm_motion_state == ARM_MOTION_MOVING)
        {
            /* 1号速度反馈短暂跳动时保留最新伸缩目标，等下一次零转速反馈再发。
             * 持续不停稳仍按原超时停机，防撞和反馈有效检查在这之前执行。 */
            if (extend_target_pending && lift.speed_rpm != 0)
            {
                if (!track_waiting_for_lift)
                {
                    track_waiting_for_lift = 1U;
                    track_wait_start = now;
                }
                if (now - track_wait_start >= ARM_MOTION_SETTLE_TIMEOUT_MS)
                    Arm_MotionFail(ARM_MOTION_ERROR_NOT_SETTLED);
                continue;
            }
            track_waiting_for_lift = 0U;
            taskENTER_CRITICAL();
            int32_t target = active_target;
            if (extend_target_pending)
            {
                target = motion_request.target;
                extend_target_pending = 0U;
            }
            taskEXIT_CRITICAL();
            if (target != active_target)
            {
                ArmMotionError sent = Arm_SendCheckedPosition(2U, target, ARM_BENCH_EXTEND_RPM, &lift, &extend, 1U);
                if (sent != ARM_MOTION_ERROR_NONE)
                {
                    Arm_MotionFail(sent);
                    continue;
                }
                active_target = target;
                target_sent_tick = now;
            }
        }
        if (Arm_PositionArrived(active_addr, &feedback, active_target, target_sent_tick, now, &progress))
        {
            if (arm_motion_state != ARM_MOTION_CLEARANCE)
            {
                arm_motion_state = ARM_MOTION_DONE;
                continue;
            }
            /* 第一轴到位后复核防撞条件，再启动另一轴。 */
            uint8_t clearance_ready = feedback.position <= ARM_CLEARANCE_EXTEND_COUNTS;
            if (active_addr == 1U)
                clearance_ready = !clearance_locked;

            if (clearance_ready && axes_stopped)
            {
                uint16_t speed;
                if (active_addr == 1U)
                {
                    active_addr = 2U;
                    active_target = motion_request.extend_target;
                    progress.last_position = extend.position;
                    speed = motion_request.extend_speed;
                }
                else
                {
                    active_addr = 1U;
                    active_target = motion_request.target;
                    progress.last_position = lift.position;
                    speed = motion_request.speed;
                }
                operation_start = now;
                target_sent_tick = now;
                progress.last_progress = now;
                arm_motion_state = ARM_MOTION_MOVING;
                ArmMotionError sent = Arm_SendCheckedPosition(active_addr, active_target, speed, &lift, &extend, 0U);
                if (sent != ARM_MOTION_ERROR_NONE) Arm_MotionFail(sent);
                continue;
            }
        }
        /* 不足避让量也会落到超时检查，不能在到位分支无限等待。 */
        if (now - operation_start >= ARM_MOTION_TIMEOUT_MS)
            Arm_MotionFail(ARM_MOTION_ERROR_MOVE_TIMEOUT);
        else if (now - progress.last_progress >= ARM_MOTION_NO_PROGRESS_MS)
            Arm_MotionFail(ARM_MOTION_ERROR_NO_PROGRESS);
    }
}
