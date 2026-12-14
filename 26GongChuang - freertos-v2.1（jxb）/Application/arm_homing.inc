/* 自动回零实现，由 arm_motion.c 包含；保留文件名以免修改工程及包含关系。
 * 一次上电只运行一次；CAN接收解析始终保留，主动查询由本流程独占。
 * 不含手动请求、退开、按键、版本、电流记录或轨迹诊断。 */
volatile Arm_HomeStatus arm_home_status = ARM_HOME_WAITING;
volatile Arm_HomeError arm_home_error = ARM_HOME_ERROR_NONE;
volatile Arm_HomeAxisResult arm_home_axis_result[2] = {
    {.send_result = HAL_BUSY, .stop_result = HAL_BUSY, .zero_result = HAL_BUSY},
    {.send_result = HAL_BUSY, .stop_result = HAL_BUSY, .zero_result = HAL_BUSY}
};

/* 失败停稳阶段仍占有CAN，退出后才发布FAILED。 */
typedef enum {
    HOME_WAIT_READY = 0,
    HOME_WAIT_TORQUE_ACK = 1,
    HOME_WAIT_TIMEOUT_ACK = 2,
    HOME_WAIT_PARAMS = 3,
    HOME_WAIT_FRESH_MOTION = 4,
    HOME_SEEK = 5,
    HOME_WAIT_SNAPSHOT = 6,
    HOME_WAIT_STOPPED = 7,
    HOME_ZERO = 8,
    HOME_FAILURE_STOP = 9,
    HOME_FINISHED = 10
} HomingPhase;
/* 运行上下文只由回零任务访问，不对外提供监测布局。 */
static struct {
    HomingPhase phase;
    uint8_t axis;
    int32_t hold_target;
} home_context = {.axis = 1U};
static bool home_initialized;
static uint32_t home_phase_tick;
static uint32_t home_seek_tick;
static uint32_t home_last_reply_tick;
static uint32_t home_reply_count;
static uint32_t home_torque_ack;
static uint32_t home_timeout_ack;
static uint32_t home_params_count;
static uint32_t home_last_query;
static uint32_t home_query_phase;
static uint32_t home_snapshot_count;
static uint32_t home_hold_last_tick;
static uint32_t home_hold_stable_since;
static bool home_hold_stable;

Arm_HomeStatus Arm_GetHomeStatus(void)
{
    return arm_home_status;
}

bool Arm_HomingIsActive(void)
{
    return arm_home_status != ARM_HOME_DONE && arm_home_status != ARM_HOME_FAILED;
}

bool Arm_HomingSucceeded(void)
{
    return arm_home_status == ARM_HOME_DONE;
}

bool Arm_HomingFailed(void)
{
    return arm_home_status == ARM_HOME_FAILED;
}

bool Arm_HomingAxisZeroConfirmed(uint8_t addr)
{
    return addr >= 1U && addr <= 2U && arm_home_axis_result[addr - 1U].zero_confirmed != 0U;
}

static void Homing_Enter(HomingPhase phase)
{
    home_phase_tick = HAL_GetTick();
    home_context.phase = phase;
    home_query_phase = 0U;
}

/* 尚未运动或已确认停稳的失败，直接锁定；运动中失败沿用原停止策略。
 * 特别是清零失败不追加运动/停止指令，不自动重发清零。 */
static void Homing_Fail(Arm_HomeError error, bool stop_required)
{
    uint8_t addr = (uint8_t)home_context.axis;
    volatile Arm_HomeAxisResult *axis = &arm_home_axis_result[addr - 1U];
    arm_home_error = error;
    axis->error = error;
    if (!stop_required)
    {
        Homing_Enter(HOME_FINISHED);
        arm_home_status = ARM_HOME_FAILED;
        return;
    }
    HAL_StatusTypeDef abort_result = HAL_OK;
    if (addr != 2U || (home_context.phase != HOME_WAIT_SNAPSHOT &&
                       home_context.phase != HOME_WAIT_STOPPED))
        abort_result = StepMotor_AbortHoming(addr);
    /* 1号承重轴Abort+Stop；2号水平轴失败失能，避免长期刹车。 */
    HAL_StatusTypeDef stop_result;
    if (addr == 2U) stop_result = StepMotor_Disable(addr);
    else stop_result = StepMotor_StopNow(addr);
    axis->stop_result = abort_result;
    if (abort_result == HAL_OK) axis->stop_result = stop_result;
    axis->stopped = 0U;
    Homing_Enter(HOME_FAILURE_STOP);
}

void Arm_HomingPoll(void)
{
    if (!Arm_HomingIsActive()) return;
    uint32_t now = HAL_GetTick();
    if (!home_initialized)
    {
        home_initialized = true;
        Homing_Enter(HOME_WAIT_READY);
        home_last_query = now - 20U;
    }
    uint8_t addr = (uint8_t)home_context.axis;
    volatile Arm_HomeAxisResult *axis = &arm_home_axis_result[addr - 1U];
    uint16_t speed = ARM_HOME1_SPEED_RPM;
    uint16_t current = ARM_HOME1_CURRENT_MA;
    uint16_t torque = ARM_HOME1_TORQUE_MA;
    uint8_t direction = ARM_HOME1_DIRECTION;
    if (addr == 2U)
    {
        speed = ARM_HOME2_SPEED_RPM;
        current = ARM_HOME2_CURRENT_MA;
        torque = ARM_HOME2_TORQUE_MA;
        direction = ARM_HOME2_DIRECTION;
    }
    StepMotorMotionFeedback motion;
    bool fresh_motion = StepMotor_GetMotionFeedback(addr, &motion) == HAL_OK;
    bool new_stopped = fresh_motion && motion.speed_rpm == 0 &&
        (int32_t)(motion.speed_tick_ms - home_phase_tick) > 0 &&
        (int32_t)(motion.position_tick_ms - home_phase_tick) > 0;
    StepMotorSetupReply reply;
    StepMotorHomeParams params;

    switch ((HomingPhase)home_context.phase)
    {
        case HOME_WAIT_READY:
            /* 取消固定启动延时：只接纳首次Poll/本次选轴之后的新速度和位置。
             * 驱动器启动时查询可能暂时失败，在10秒期限内继续等，不提前报发送错误。 */
            if (now - home_phase_tick >= ARM_HOME_READY_TIMEOUT_MS)
                Homing_Fail(ARM_HOME_ERROR_READY_TIMEOUT, false);
            else if (new_stopped)
            {
                arm_home_status = ARM_HOME_AXIS1;
                if (addr == 2U) arm_home_status = ARM_HOME_AXIS2;
                home_torque_ack = 0U;
                if (StepMotor_GetSetupReply(addr, 0x64, &reply) == HAL_OK)
                    home_torque_ack = reply.reply_count;
                Homing_Enter(HOME_WAIT_TORQUE_ACK);
                axis->send_result = StepMotor_SetTorqueLimit(addr, torque);
                if (axis->send_result != HAL_OK) Homing_Fail(ARM_HOME_ERROR_SEND, false);
            }
            break;

        case HOME_WAIT_TORQUE_ACK:
            if (StepMotor_GetSetupReply(addr, 0x64, &reply) == HAL_OK && reply.reply_count != home_torque_ack)
            {
                if (reply.result != 1U || reply.value != torque)
                    Homing_Fail(ARM_HOME_ERROR_PROFILE, false);
                else
                {
                    home_timeout_ack = 0U;
                    home_params_count = 0U;
                    if (StepMotor_GetSetupReply(addr, 0x95, &reply) == HAL_OK)
                        home_timeout_ack = reply.reply_count;
                    if (StepMotor_GetHomeParams(addr, &params) == HAL_OK)
                        home_params_count = params.reply_count;
                    /* 保持整组配置共用1500ms截止，ACK到达前绝不插入查询。 */
                    home_context.phase = HOME_WAIT_TIMEOUT_ACK;
                    axis->send_result = StepMotor_SetHomeTimeout(addr, ARM_HOME_DRIVER_TIMEOUT_MS);
                    if (axis->send_result != HAL_OK) Homing_Fail(ARM_HOME_ERROR_SEND, false);
                }
            }
            break;

        case HOME_WAIT_TIMEOUT_ACK:
            if (StepMotor_GetSetupReply(addr, 0x95, &reply) == HAL_OK && reply.reply_count != home_timeout_ack)
            {
                if (reply.result != 1U || reply.value < 0 || (uint32_t)reply.value != ARM_HOME_DRIVER_TIMEOUT_MS)
                    Homing_Fail(ARM_HOME_ERROR_PROFILE, false);
                else home_context.phase = HOME_WAIT_PARAMS;
            }
            break;

        case HOME_WAIT_PARAMS:
            if (StepMotor_GetHomeParams(addr, &params) == HAL_OK && params.reply_count != home_params_count &&
                params.timeout_ms == ARM_HOME_DRIVER_TIMEOUT_MS)
                Homing_Enter(HOME_WAIT_FRESH_MOTION);
            break;

        case HOME_WAIT_FRESH_MOTION:
            /* 配置过程中缓存可能过期；必须重新确认配置后的速度和位置。 */
            if (now - home_phase_tick > 1000U)
                Homing_Fail(ARM_HOME_ERROR_FEEDBACK, false);
            else if (new_stopped)
            {
                home_reply_count = StepMotor_GetHomingReplyCount(addr);
                home_last_reply_tick = now;
                Homing_Enter(HOME_SEEK);
                home_seek_tick = home_phase_tick;
                axis->send_result = Homing(addr, 0, direction, speed, current);
                if (axis->send_result != HAL_OK) Homing_Fail(ARM_HOME_ERROR_SEND, true);
            }
            break;

        case HOME_SEEK:
        {
            uint8_t status;
            uint32_t count = StepMotor_GetHomingReplyCount(addr);
            if (count != home_reply_count && StepMotor_GetHomingStatus(addr, &status) == HAL_OK)
            {
                home_reply_count = count;
                home_last_reply_tick = now;
                if (status == STEP_MOTOR_HOMING_RUNNING) axis->saw_running = 1U;
                if (status == STEP_MOTOR_HOMING_FAILED)
                    Homing_Fail(ARM_HOME_ERROR_DRIVER, true);
                else if (status == STEP_MOTOR_HOMING_COMPLETED && axis->saw_running)
                {
                    axis->home_completed = 1U;
                    if (addr == 1U)
                    {
                        HAL_StatusTypeDef abort_result = StepMotor_AbortHoming(addr);
                        HAL_StatusTypeDef stop_result = StepMotor_StopNow(addr);
                        axis->stop_result = abort_result;
                        if (abort_result == HAL_OK) axis->stop_result = stop_result;
                        Homing_Enter(HOME_WAIT_STOPPED);
                        if (axis->stop_result != HAL_OK) Homing_Fail(ARM_HOME_ERROR_STOP, true);
                    }
                    else
                    {
                        StepMotorSystemSnapshot snapshot;
                        home_snapshot_count = 0U;
                        if (StepMotor_GetSystemSnapshot(addr, &snapshot) == HAL_OK)
                            home_snapshot_count = snapshot.frame_count;
                        Homing_Enter(HOME_WAIT_SNAPSHOT);
                    }
                }
            }
            if (home_context.phase == HOME_SEEK &&
                (now - home_seek_tick > ARM_HOME_TIMEOUT_MS || now - home_last_reply_tick > 500U))
                Homing_Fail(ARM_HOME_ERROR_TIMEOUT, true);
            break;
        }

        case HOME_WAIT_SNAPSHOT:
        {
            StepMotorSystemSnapshot snapshot;
            if (now - home_phase_tick > 300U)
                Homing_Fail(ARM_HOME_ERROR_FEEDBACK, true);
            else if (StepMotor_GetSystemSnapshot(addr, &snapshot) == HAL_OK &&
                snapshot.frame_count != 0U && snapshot.frame_count != home_snapshot_count &&
                (int32_t)(snapshot.frame_tick_ms - home_phase_tick) > 0 && now - snapshot.frame_tick_ms <= 100U)
            {
                home_context.hold_target = snapshot.actual_position;
                uint8_t hold_direction = 0U;
                uint32_t magnitude = (uint32_t)snapshot.actual_position;
                if (snapshot.actual_position < 0)
                {
                    hold_direction = 1U;
                    magnitude = (uint32_t)(-(int64_t)snapshot.actual_position);
                }
                home_snapshot_count = snapshot.frame_count;
                home_hold_stable = false;
                Homing_Enter(HOME_WAIT_STOPPED);
                /* 唯一一次F2：以新实际位置覆盖旧目标，绝不退开或重发保持。 */
                axis->send_result = StepMotor_AbPositionMode_AbRun(addr, hold_direction, 0, speed, magnitude);
                if (axis->send_result != HAL_OK) Homing_Fail(ARM_HOME_ERROR_SEND, true);
            }
            break;
        }

        case HOME_WAIT_STOPPED:
            if (addr == 1U)
            {
                if (new_stopped)
                {
                    axis->stopped = 1U;
                    Homing_Enter(HOME_ZERO);
                }
                else if (now - home_seek_tick > ARM_HOME_TIMEOUT_MS + 1000U)
                    Homing_Fail(ARM_HOME_ERROR_STOP, true);
            }
            else
            {
                StepMotorSystemSnapshot hold;
                if (now - home_phase_tick > 3000U)
                    Homing_Fail(ARM_HOME_ERROR_STOP, true);
                else if (StepMotor_GetSystemSnapshot(addr, &hold) == HAL_OK && hold.frame_count != 0U &&
                    (int32_t)(hold.frame_tick_ms - home_phase_tick) > 0 && now - hold.frame_tick_ms <= 100U)
                {
                    if (hold.frame_count != home_snapshot_count)
                    {
                        home_snapshot_count = hold.frame_count;
                        int64_t error = (int64_t)hold.actual_position - home_context.hold_target;
                        bool stable = hold.rpm == 0 && hold.target_position == home_context.hold_target &&
                            error >= -(int64_t)ARM_HOME_HOLD_TOLERANCE_COUNTS &&
                            error <= (int64_t)ARM_HOME_HOLD_TOLERANCE_COUNTS;
                        if (home_hold_stable && hold.frame_tick_ms - home_hold_last_tick > 100U)
                            home_hold_stable = false;
                        home_hold_last_tick = hold.frame_tick_ms;
                        if (!stable) home_hold_stable = false;
                        else
                        {
                            if (!home_hold_stable) home_hold_stable_since = hold.frame_tick_ms;
                            home_hold_stable = true;
                            if (hold.frame_tick_ms - home_hold_stable_since >= 240U)
                            {
                                axis->stopped = 1U;
                                Homing_Enter(HOME_ZERO);
                            }
                        }
                    }
                }
                else home_hold_stable = false;
            }
            break;

        case HOME_ZERO:
            /* 此接口内部保留100ms停稳观察、一次清零、真实ACK及新位置±64确认。 */
            axis->stopped = 0U;
            axis->zero_result = StepMotor_ZeroAndConfirm(addr, 1000U);
            if (axis->zero_result != HAL_OK)
                Homing_Fail(ARM_HOME_ERROR_ZERO, false);
            else
            {
                axis->stopped = 1U;
                axis->zero_confirmed = 1U;
                if (addr == 1U)
                {
                    home_context.axis = 2U;
                    arm_home_status = ARM_HOME_AXIS2;
                    Homing_Enter(HOME_WAIT_READY);
                    return; /* 下一次Poll重新选择2号，不能沿用本次1号局部变量查询。 */
                }
                Homing_Enter(HOME_FINISHED);
                arm_home_status = ARM_HOME_DONE;
            }
            break;

        case HOME_FAILURE_STOP:
            if (fresh_motion && motion.speed_rpm == 0 &&
                (int32_t)(motion.speed_tick_ms - home_phase_tick) > 0)
            {
                axis->stopped = 1U;
                Homing_Enter(HOME_FINISHED);
                arm_home_status = ARM_HOME_FAILED;
            }
            else if (now - home_phase_tick > 1000U)
            {
                Homing_Enter(HOME_FINISHED);
                arm_home_status = ARM_HOME_FAILED;
            }
            break;

        default:
            Homing_Fail(ARM_HOME_ERROR_PROFILE, false);
            break;
    }

    if (!Arm_HomingIsActive()) return;
    now = HAL_GetTick();
    if (home_context.phase >= HOME_WAIT_TORQUE_ACK && home_context.phase <= HOME_WAIT_PARAMS &&
        now - home_phase_tick > 1500U)
    {
        Homing_Fail(ARM_HOME_ERROR_PROFILE, false);
        return;
    }
    uint32_t interval = 20U;
    if (addr == 2U) interval = 5U;
    if (now - home_last_query < interval) return;
    home_last_query = now;
    /* 每个节拍最多一条必要查询；配置ACK等待不插查询，终态完全停止主动查询。
     * 查询暂时失败不重发运动；由对应阶段deadline/新反馈超时作最终判断。 */
    switch ((HomingPhase)home_context.phase)
    {
        case HOME_WAIT_PARAMS:
            StepMotor_ReadHomeParams_Request(addr);
            break;
        case HOME_SEEK:
            StepMotor_ReadHoming_Request(addr);
            break;
        case HOME_WAIT_SNAPSHOT:
            StepMotor_ReadDiagnostics_Request(addr, 0x31);
            break;
        case HOME_WAIT_STOPPED:
            if (addr == 2U)
            {
                StepMotor_ReadDiagnostics_Request(addr, 0x31);
                break;
            }
            /* 1号沿用速度、位置交替查询。 */
            /* fall through */
        case HOME_WAIT_READY:
        case HOME_WAIT_FRESH_MOTION:
        case HOME_FAILURE_STOP:
            if (home_query_phase++ & 1U) StepMotor_ReadPosition_Request(addr);
            else StepMotor_ReadSpeed_Request(addr);
            break;
        default:
            break;
    }
}
