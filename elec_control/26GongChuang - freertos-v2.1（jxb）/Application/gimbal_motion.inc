/* 位置速度模式：上电回零、到位保持及原相对试动共用串行收发。 */
volatile uint32_t g_gimbal_motion_request;
volatile Gimbal_HomeState_t g_gimbal_home;
volatile Gimbal_TimeoutState_t g_gimbal_timeout;
volatile Gimbal_MotionState_t g_gimbal_motion;
volatile Gimbal_MotionCanFault_t g_gimbal_motion_can_fault;
volatile Gimbal_MotionConfig_t g_gimbal_motion_config = {
    .angle_deg = GIMBAL_MOTION_TRAVEL_DEG,
    .speed_deg_s = GIMBAL_MOTION_SPEED_DEG_S,
    .return_to_start = 1U
};

#define MOTION_DEG 0.01745329252f
#define MOTION_TOL (GIMBAL_ARRIVAL_TOLERANCE_DEG * MOTION_DEG)
#define MOTION_MARGIN (GIMBAL_POSITION_MARGIN_DEG * MOTION_DEG)
#define MOTION_SLOW (GIMBAL_STOP_SPEED_DEG_S * MOTION_DEG)

enum { MOTION_NEAREST_POSITION_REQUEST = 3U, MOTION_RECORDED_POSITION_REQUEST = 4U, MOTION_TRACK_POSITION_REQUEST = 5U };

static struct {
    uint32_t start_tick, phase_tick, last_send, last_progress, reg_request;
    uint32_t last_feedback_count, last_feedback_tick, stable_since, stop_feedback;
    float destination, speed, progress_position, previous_destination;
    uint8_t stable, after_mode, stop_attempts, absolute_hold, tracking;
} motion;

static float motion_abs(float x) { if (x < 0.0f) return -x; return x; }
static uint8_t motion_finite(float x)
{
    uint32_t raw;
    memcpy(&raw, &x, 4U);
    return (raw & 0x7F800000UL) != 0x7F800000UL;
}
static uint8_t motion_can_ok(void)
{
    uint32_t hal_error = HAL_CAN_GetError(&hcan1);
    uint32_t esr = hcan1.Instance->ESR;
    /* 错误计数和上一帧错误码用于诊断。总线告警、被动或关闭仍触发停机。 */
    if (hal_error == HAL_CAN_ERROR_NONE && (esr & (CAN_ESR_EWGF | CAN_ESR_EPVF | CAN_ESR_BOFF)) == 0U)
        return 1U;

    if (!g_gimbal_motion_can_fault.valid)
    {
        g_gimbal_motion_can_fault.tick_ms = HAL_GetTick();
        g_gimbal_motion_can_fault.phase = g_gimbal_motion.phase;
        g_gimbal_motion_can_fault.hal_error = hal_error;
        g_gimbal_motion_can_fault.esr = esr;
        g_gimbal_motion_can_fault.valid = 1U;
    }
    return 0U;
}
static uint8_t motion_fresh(const Gimbal_CanRx_t *rx, uint32_t now)
{
    return rx->feedback_count != 0U && now - rx->last_feedback_tick <= 300U;
}

uint8_t Gimbal_RelativeMoveRequest(float angle_deg, float speed_deg_s, uint8_t return_to_start)
{
    uint32_t saved;
    if (!motion_finite(angle_deg) || !motion_finite(speed_deg_s) ||
        motion_abs(angle_deg) <= 0.0f || motion_abs(angle_deg) > 60.0f ||
        speed_deg_s <= 0.0f || speed_deg_s > GIMBAL_SPEED_LIMIT_DEG_S || return_to_start > 1U) return 0U;
    saved = lock_interrupts();
    if ((g_gimbal_zero.phase != 0U && g_gimbal_zero.phase != 5U && g_gimbal_zero.phase != 6U) ||
        g_gimbal_zero_request != 0U ||
        g_gimbal_motion.phase != GIMBAL_MOTION_IDLE || g_gimbal_motion_request != 0U)
    { unlock_interrupts(saved); return 0U; }
    g_gimbal_motion_config.angle_deg = angle_deg;
    g_gimbal_motion_config.speed_deg_s = speed_deg_s;
    g_gimbal_motion_config.return_to_start = return_to_start;
    g_gimbal_motion_request = 1U;
    unlock_interrupts(saved);
    return 1U;
}

/* 只在任务中调用。先发布期望应答，再发送；关中断期间绝不等待CAN。 */
static uint8_t motion_send(uint16_t id, const uint8_t *data, uint8_t length,
                           uint8_t feedback, uint8_t command, uint8_t rid)
{
    uint32_t saved = lock_interrupts();
    HAL_StatusTypeDef result;
    ++pending.number;
    if (pending.number == 0U) ++pending.number;
    pending.tick = HAL_GetTick();
    pending.feedback = feedback;
    pending.expectedcmd = command;
    pending.motion_reg = !feedback;
    pending.rid = rid;
    pending.active = 1U;
    if (!feedback) motion.reg_request = pending.number;
    unlock_interrupts(saved);
    ++g_gimbal_motion.send_count;
    ++g_gimbal_can.task.tx_attempt;
    result = CAN_Driver_SendStandardData(id, data, length, 10U);
    g_gimbal_can.task.last_hal_status = result;
    g_gimbal_can.task.last_can_error = HAL_CAN_GetError(&hcan1);
    g_gimbal_can.task.last_can_esr = hcan1.Instance->ESR;
    if (result == HAL_OK) ++g_gimbal_can.task.tx_success;
    else
    {
        ++g_gimbal_can.task.tx_failure;
        saved = lock_interrupts(); pending.active = 0U; unlock_interrupts(saved);
    }
    motion.last_send = HAL_GetTick();
    return result == HAL_OK;
}
static uint8_t motion_reg(uint8_t command, uint8_t rid)
{
    uint8_t data[8] = {(uint8_t)GIMBAL_CAN_ID, 0U, command, rid, 2U, 0U, 0U, 0U};
    uint8_t length = 4U;
    if (command == 0x55U)
    {
        uint32_t value = 2U;
        if (rid == 0x09U) value = GIMBAL_COMMAND_TIMEOUT_COUNTS;
        memcpy(data + 4U, &value, 4U);
        length = 8U;
    }
    return motion_send(0x7FFU, data, length, 0U, command, rid);
}
static uint8_t motion_feedback_query(void)
{
    uint8_t data[4] = {(uint8_t)GIMBAL_CAN_ID, 0U, 0xCCU, 0U};
    return motion_send(0x7FFU, data, 4U, 1U, 0U, 0U);
}
static uint8_t motion_special(uint16_t id, uint8_t command)
{
    uint8_t data[8];
    memset(data, 0xFF, 8U); data[7] = command;
    return motion_send(id, data, 8U, 1U, 0U, 0U);
}
static uint8_t motion_position(float target)
{
    uint8_t data[8];
    /* STM32为小端单精度：位置rad在前，最大绝对速度rad/s在后。 */
    memcpy(data, &target, 4U); memcpy(data + 4U, &motion.speed, 4U);
    return motion_send(0x100U + GIMBAL_CAN_ID, data, 8U, 1U, 0U, 0U);
}
static void motion_enter(uint32_t phase, uint32_t now)
{
    g_gimbal_motion.phase = phase;
    motion.phase_tick = now;
    motion.stable = 0U;
}
static void motion_disable_pair(void)
{
    /* 模式应答丢失时可能处于MIT或位置模式，两个地址只发送安全的失能帧。 */
    motion_special(GIMBAL_CAN_ID, 0xFDU);
    motion_special(0x100U + GIMBAL_CAN_ID, 0xFDU);
}
static void motion_stop(uint32_t error, uint32_t now)
{
    g_gimbal_motion.error = error;
    motion_enter(GIMBAL_MOTION_STOP, now);
    motion.stop_feedback = g_gimbal_can.rx.feedback_count;
    motion.stop_attempts = 1U;
    g_gimbal_motion_config.disable_confirmed = 0U;
    motion_disable_pair();
}
static void motion_begin_register(uint32_t phase, uint8_t command, uint8_t rid, uint32_t now)
{
    motion_enter(phase, now);
    if (!motion_reg(command, rid)) motion_stop(GIMBAL_MOTION_SEND, HAL_GetTick());
}

/* 返回1表示本次已占用总线，普通参数查询不得插入。 */
static uint8_t motion_task(const Gimbal_CanRx_t *rx, uint32_t now)
{
    uint32_t saved, request, phase;
    uint8_t new_feedback;
    float position, velocity, low, high, value;
    float requested_angle, requested_speed;
    Gimbal_MotionRegReply_t reply;
    saved = lock_interrupts();
    request = g_gimbal_motion_request; g_gimbal_motion_request = 0U;
    requested_angle = g_gimbal_motion_config.angle_deg;
    requested_speed = g_gimbal_motion_config.speed_deg_s;
    reply = g_gimbal_motion_regreply;
    phase = g_gimbal_motion.phase;
    /* 取出请求时即占有状态，避免其他任务在验证期间插入第二个目标。 */
    if ((request == 1U || request == MOTION_NEAREST_POSITION_REQUEST) && phase == GIMBAL_MOTION_IDLE)
        g_gimbal_motion.phase = GIMBAL_MOTION_PRECHECK;
    unlock_interrupts(saved);
    if (phase == GIMBAL_MOTION_DONE || phase == GIMBAL_MOTION_ERROR) return 0U;
    if (request == 2U && phase != GIMBAL_MOTION_STOP)
    {
        if (phase == GIMBAL_MOTION_IDLE) motion.start_tick = now;
        motion_stop(GIMBAL_MOTION_ABORT, now); return 1U;
    }
    /* 仅视觉跟随可在运动中覆盖目标。普通定位仍从停稳保持状态起步。 */
    const uint8_t retarget = request == MOTION_TRACK_POSITION_REQUEST &&
                             phase == GIMBAL_MOTION_OUT && motion.tracking;
    if (retarget || ((request == MOTION_NEAREST_POSITION_REQUEST ||
                      request == MOTION_RECORDED_POSITION_REQUEST ||
                      request == MOTION_TRACK_POSITION_REQUEST) &&
                     phase == GIMBAL_MOTION_KEEP_POSITION))
    {
        if (!motion_finite(requested_angle) ||
            (request == MOTION_NEAREST_POSITION_REQUEST && motion_abs(requested_angle) > GIMBAL_MAX_TARGET_DEG) ||
            !motion_finite(requested_speed) || requested_speed <= 0.0f ||
            requested_speed > GIMBAL_SPEED_LIMIT_DEG_S)
        { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }
        if (!motion_fresh(rx, now) || rx->status != 1U)
        { motion_stop(GIMBAL_MOTION_STATUS, now); return 1U; }
        position = ((float)rx->position_raw / 65535.0f * 2.0f - 1.0f) * rx->pmax;
        float destination = -requested_angle * MOTION_DEG;
        if (request == MOTION_NEAREST_POSITION_REQUEST)
        {
            while (destination - position > 180.0f * MOTION_DEG) destination -= 360.0f * MOTION_DEG;
            while (destination - position < -180.0f * MOTION_DEG) destination += 360.0f * MOTION_DEG;
        }
        if (motion_abs(destination) + MOTION_MARGIN > rx->pmax)
        { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }

        if (retarget)
        {
            /* 改目标之前复核旧包络。反向时给驱动器留出原目标方向的减速空间。 */
            low = fminf(g_gimbal_motion.start_pos, fminf(motion.destination, motion.previous_destination));
            high = fmaxf(g_gimbal_motion.start_pos, fmaxf(motion.destination, motion.previous_destination));
            if (position < low - MOTION_MARGIN || position > high + MOTION_MARGIN)
            { motion_stop(GIMBAL_MOTION_ENVELOPE, now); return 1U; }
        }
        else
        {
            if (motion_abs(position - g_gimbal_motion.target_pos) > MOTION_MARGIN)
            { motion_stop(GIMBAL_MOTION_ENVELOPE, now); return 1U; }
            motion.start_tick = now;
            motion.last_progress = now;
            motion.progress_position = position;
        }
        motion.speed = requested_speed * MOTION_DEG;
        if (!retarget || motion_abs(destination - motion.destination) >= MOTION_TOL * 0.1f)
        {
            if (retarget) motion.previous_destination = motion.destination;
            else motion.previous_destination = position;
            motion.destination = destination;
            g_gimbal_motion.start_pos = position;
            g_gimbal_motion.target_pos = destination;
            motion_enter(GIMBAL_MOTION_OUT, now);
            phase = GIMBAL_MOTION_OUT;
        }
        motion.tracking = request == MOTION_TRACK_POSITION_REQUEST;
    }
    if (phase == GIMBAL_MOTION_IDLE)
    {
        if (request != 1U && request != MOTION_NEAREST_POSITION_REQUEST) return 0U;
        motion.absolute_hold = request == MOTION_NEAREST_POSITION_REQUEST;
        motion.tracking = 0U;
        motion.start_tick = now;
        if (!motion_can_ok()) { motion_stop(GIMBAL_MOTION_CAN, now); return 1U; }
        if (!rx->master_known || rx->mst_id != 0U || rx->esc_id != GIMBAL_CAN_ID ||
            rx->range_mask != 7U || !motion_finite(rx->pmax) || rx->pmax <= 0.0f ||
            !motion_finite(rx->vmax) || rx->vmax <= 0.0f ||
            !motion_finite(rx->tmax) || rx->tmax <= 0.0f ||
            !motion_finite(g_gimbal_motion_config.angle_deg) ||
            (!motion.absolute_hold && motion_abs(g_gimbal_motion_config.angle_deg) <= 0.0f) ||
            (!motion.absolute_hold && motion_abs(g_gimbal_motion_config.angle_deg) > 60.0f) ||
            (motion.absolute_hold && motion_abs(g_gimbal_motion_config.angle_deg) > GIMBAL_MAX_TARGET_DEG) ||
            !motion_finite(g_gimbal_motion_config.speed_deg_s) ||
            g_gimbal_motion_config.speed_deg_s <= 0.0f ||
            g_gimbal_motion_config.speed_deg_s > GIMBAL_SPEED_LIMIT_DEG_S ||
            g_gimbal_motion_config.return_to_start > 1U || (rx->mode != 1U && rx->mode != 2U))
        { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }
        if (!motion_fresh(rx, now)) { motion_stop(GIMBAL_MOTION_FEEDBACK, now); return 1U; }
        if (rx->status != 0U) { motion_stop(GIMBAL_MOTION_STATUS, now); return 1U; }
        motion.speed = g_gimbal_motion_config.speed_deg_s * MOTION_DEG;
        motion.after_mode = 0U;
        motion.last_feedback_count = rx->feedback_count;
        motion.last_feedback_tick = rx->last_feedback_tick;
        motion_enter(GIMBAL_MOTION_PRECHECK, now);
        if (!motion_feedback_query()) motion_stop(GIMBAL_MOTION_SEND, HAL_GetTick());
        return 1U;
    }
    g_gimbal_motion.elapsed = now - motion.start_tick;
    if (phase == GIMBAL_MOTION_STOP)
    {
        if (motion_fresh(rx, now) && rx->feedback_count != motion.stop_feedback &&
            (int32_t)(rx->last_feedback_tick - motion.phase_tick) >= 0 && rx->status == 0U)
        {
            g_gimbal_motion_config.disable_confirmed = 1U;
            if (!motion_can_ok() && g_gimbal_motion.error == GIMBAL_MOTION_OK)
                g_gimbal_motion.error = GIMBAL_MOTION_CAN;
            g_gimbal_motion.phase = GIMBAL_MOTION_ERROR;
            if (g_gimbal_motion.error == GIMBAL_MOTION_OK) g_gimbal_motion.phase = GIMBAL_MOTION_DONE;
        }
        else if (now - motion.phase_tick >= 300U)
        {
            if (g_gimbal_motion.error == 0U) g_gimbal_motion.error = GIMBAL_MOTION_DISABLE;
            g_gimbal_motion.phase = GIMBAL_MOTION_ERROR;
        }
        else if (motion.stop_attempts < 3U && now - motion.last_send >= 80U)
        { ++motion.stop_attempts; motion_disable_pair(); }
        return 1U;
    }
    if (!motion_can_ok()) { motion_stop(GIMBAL_MOTION_CAN, now); return 1U; }
    if (phase != GIMBAL_MOTION_KEEP_POSITION &&
        g_gimbal_motion.elapsed >= GIMBAL_MOTION_TIMEOUT_MS - 500U)
    { motion_stop(GIMBAL_MOTION_TIMEOUT, now); return 1U; }

    if (phase == GIMBAL_MOTION_PRECHECK)
    {
        if (now - motion.phase_tick >= 1200U)
        { motion_stop(GIMBAL_MOTION_FEEDBACK, now); return 1U; }
        new_feedback = rx->feedback_count != motion.last_feedback_count;
        if (new_feedback)
        {
            velocity = ((float)rx->velocity_raw / 4095.0f * 2.0f - 1.0f) * rx->vmax;
            if (rx->last_feedback_tick - motion.last_feedback_tick > 100U) motion.stable = 0U;
            motion.last_feedback_tick = rx->last_feedback_tick;
            motion.last_feedback_count = rx->feedback_count;
            if (rx->status != 0U) { motion_stop(GIMBAL_MOTION_STATUS, now); return 1U; }
            if (!motion_fresh(rx, now) || motion_abs(velocity) > MOTION_SLOW) motion.stable = 0U;
            else
            {
                if (!motion.stable) { motion.stable = 1U; motion.stable_since = rx->last_feedback_tick; }
                if (rx->last_feedback_tick - motion.stable_since >= 100U)
                {
                    if (!motion.after_mode)
                        motion_begin_register(GIMBAL_MOTION_READ_TIMEOUT, 0x33U, 0x09U, now);
                    else
                    {
                        position = ((float)rx->position_raw / 65535.0f * 2.0f - 1.0f) * rx->pmax;
                        if (motion_abs(position - g_gimbal_motion.start_pos) > MOTION_TOL)
                        { motion_stop(GIMBAL_MOTION_ENVELOPE, now); return 1U; }
                        motion_enter(GIMBAL_MOTION_ENABLE, now);
                        if (!motion_position(g_gimbal_motion.start_pos) ||
                            !motion_special(0x100U + GIMBAL_CAN_ID, 0xFCU) ||
                            !motion_position(g_gimbal_motion.start_pos))
                            motion_stop(GIMBAL_MOTION_SEND, HAL_GetTick());
                    }
                    return 1U;
                }
            }
        }
        if (now - motion.last_send >= 40U && !motion_feedback_query())
            motion_stop(GIMBAL_MOTION_SEND, HAL_GetTick());
        return 1U;
    }
    if ((phase >= GIMBAL_MOTION_READ_DETA && phase <= GIMBAL_MOTION_READ_ACTUAL) ||
        (phase >= GIMBAL_MOTION_READ_TIMEOUT && phase <= GIMBAL_MOTION_VERIFY_TIMEOUT))
    {
        /* 配置阶段没有运动，使用专属应答和300ms截止，不拿旧反馈判断正在转动。 */
        if (now - motion.phase_tick >= 300U)
        { motion_stop(GIMBAL_MOTION_REGISTER, now); return 1U; }
        if (reply.request != motion.reg_request || reply.tick - motion.phase_tick > 300U) return 1U;
        /* TIMEOUT每个计数为50微秒，写入后必须有ACK及新读回，才允许使能。
         * 不发送参数存储命令，每次上电重新配置，避免磨损Flash或改动其它参数。
         */
        if (phase == GIMBAL_MOTION_READ_TIMEOUT)
        {
            g_gimbal_timeout.before_counts = reply.raw;
            g_gimbal_timeout.configured = 0U;
            g_gimbal_timeout.write_ack = 0U;
            if (reply.raw == GIMBAL_COMMAND_TIMEOUT_COUNTS)
            {
                g_gimbal_timeout.readback_counts = reply.raw;
                g_gimbal_timeout.configured = 1U;
                motion_begin_register(GIMBAL_MOTION_READ_DETA, 0x33U, 0x1FU, now);
            }
            else motion_begin_register(GIMBAL_MOTION_WRITE_TIMEOUT, 0x55U, 0x09U, now);
            return 1U;
        }
        if (phase == GIMBAL_MOTION_WRITE_TIMEOUT)
        {
            if (reply.command != 0x55U || reply.raw != GIMBAL_COMMAND_TIMEOUT_COUNTS)
            { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }
            g_gimbal_timeout.write_ack = 1U;
            motion_begin_register(GIMBAL_MOTION_VERIFY_TIMEOUT, 0x33U, 0x09U, now);
            return 1U;
        }
        if (phase == GIMBAL_MOTION_VERIFY_TIMEOUT)
        {
            g_gimbal_timeout.readback_counts = reply.raw;
            if (reply.raw != GIMBAL_COMMAND_TIMEOUT_COUNTS)
            { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }
            g_gimbal_timeout.configured = 1U;
            motion_begin_register(GIMBAL_MOTION_READ_DETA, 0x33U, 0x1FU, now);
            return 1U;
        }
        memcpy(&value, (const void *)&reply.raw, 4U);
        if (phase == GIMBAL_MOTION_READ_DETA)
        {
            g_gimbal_motion_config.deta = value;
            if (!motion_finite(value) || value < 1.0f || value > 30.0f)
            { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }
            motion_begin_register(GIMBAL_MOTION_READ_START, 0x33U, 0x50U, now);
        }
        else if (phase == GIMBAL_MOTION_READ_START)
        {
            if (!motion_finite(value) || motion_abs(value) > rx->pmax)
            { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }
            g_gimbal_motion_config.before_mode_pos = value;
            motion_begin_register(GIMBAL_MOTION_WRITE_MODE, 0x55U, 0x0AU, now);
        }
        else if (phase == GIMBAL_MOTION_WRITE_MODE)
        {
            if (reply.command != 0x55U || reply.raw != 2U)
            { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }
            g_gimbal_motion_config.mode_ack = 1U;
            motion_begin_register(GIMBAL_MOTION_READ_MODE, 0x33U, 0x0AU, now);
        }
        else if (phase == GIMBAL_MOTION_READ_MODE)
        {
            g_gimbal_motion_config.mode_readback = reply.raw;
            if (reply.command != 0x33U || reply.raw != 2U)
            { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }
            motion_begin_register(GIMBAL_MOTION_READ_ACTUAL, 0x33U, 0x50U, now);
        }
        else
        {
            g_gimbal_motion_config.after_mode_pos = value;
            if (!motion_finite(value) || motion_abs(value - g_gimbal_motion_config.before_mode_pos) > MOTION_TOL)
            { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }
            g_gimbal_motion.start_pos = value;
            g_gimbal_motion.actual_pos = value;
            g_gimbal_motion.target_pos = value;
            motion.destination = value + g_gimbal_motion_config.angle_deg * MOTION_DEG;
            if (motion.absolute_hold)
            {
                /* 使用保存的物理零点，选择最近一圈的同角度；不重新设零。 */
                motion.destination = -g_gimbal_motion_config.angle_deg * MOTION_DEG;
                while (motion.destination - value > 180.0f * MOTION_DEG)
                    motion.destination -= 360.0f * MOTION_DEG;
                while (motion.destination - value < -180.0f * MOTION_DEG)
                    motion.destination += 360.0f * MOTION_DEG;
            }
            if (!motion_finite(motion.destination) || (!motion.absolute_hold && motion.destination == value) ||
                motion_abs(value) + MOTION_MARGIN > rx->pmax ||
                motion_abs(motion.destination) + MOTION_MARGIN > rx->pmax)
            { motion_stop(GIMBAL_MOTION_CONFIG, now); return 1U; }
            motion.after_mode = 1U;
            motion_enter(GIMBAL_MOTION_PRECHECK, now);
            motion.last_feedback_count = rx->feedback_count;
            if (!motion_feedback_query()) motion_stop(GIMBAL_MOTION_SEND, HAL_GetTick());
        }
        return 1U;
    }

    /* 以下阶段已经准备使能/运动：每帧有位置反馈，失去反馈立即退出。 */
    if (!motion_fresh(rx, now)) { motion_stop(GIMBAL_MOTION_FEEDBACK, now); return 1U; }
    position = ((float)rx->position_raw / 65535.0f * 2.0f - 1.0f) * rx->pmax;
    velocity = ((float)rx->velocity_raw / 4095.0f * 2.0f - 1.0f) * rx->vmax;
    g_gimbal_motion.actual_pos = position;
    if (rx->status >= 2U || (phase != GIMBAL_MOTION_ENABLE && rx->status != 1U))
    { motion_stop(GIMBAL_MOTION_STATUS, now); return 1U; }
    low = g_gimbal_motion.start_pos; high = motion.destination;
    if (low > high) { value = low; low = high; high = value; }
    if (motion.tracking && phase == GIMBAL_MOTION_OUT)
    {
        low = fminf(low, motion.previous_destination);
        high = fmaxf(high, motion.previous_destination);
    }
    if (!motion_finite(position) || !motion_finite(velocity) ||
        position < low - MOTION_MARGIN || position > high + MOTION_MARGIN)
    { motion_stop(GIMBAL_MOTION_ENVELOPE, now); return 1U; }
    if (motion_abs(velocity) > motion.speed * 2.0f + 5.0f * MOTION_DEG)
    { motion_stop(GIMBAL_MOTION_OVERSPEED, now); return 1U; }
    /* 正常到位后保持使能，继续发送同一目标并检查反馈，不套用运动总超时。
     * 保持位置偏离超过2度按故障处理，不允许强行拖动后突然追赶。
     */
    if (phase == GIMBAL_MOTION_KEEP_POSITION)
    {
        if (motion_abs(position - g_gimbal_motion.target_pos) > MOTION_MARGIN)
        { motion_stop(GIMBAL_MOTION_ENVELOPE, now); return 1U; }
        if (now - motion.last_send >= 20U && !motion_position(g_gimbal_motion.target_pos))
            motion_stop(GIMBAL_MOTION_SEND, HAL_GetTick());
        return 1U;
    }
    new_feedback = rx->feedback_count != motion.last_feedback_count;
    if (phase == GIMBAL_MOTION_ENABLE)
    {
        if (now - motion.phase_tick >= 500U)
        { motion_stop(GIMBAL_MOTION_ENABLE_TIMEOUT, now); return 1U; }
        if (new_feedback && rx->status == 1U)
        {
            motion_enter(GIMBAL_MOTION_OUT, now);
            motion.last_progress = now; motion.progress_position = position;
            g_gimbal_motion.target_pos = motion.destination;
            if (!motion_position(g_gimbal_motion.target_pos)) motion_stop(GIMBAL_MOTION_SEND, HAL_GetTick());
        }
        else if (now - motion.last_send >= 20U && !motion_position(g_gimbal_motion.start_pos))
            motion_stop(GIMBAL_MOTION_SEND, HAL_GetTick());
        return 1U;
    }
    /* 跟随末段允许稍大的角度残差，视觉任务仍以像素误差确认对准。 */
    const float arrival_tolerance = motion.tracking
        ? ARM_BENCH_YAW_ARRIVAL_TOLERANCE_DEG * MOTION_DEG : MOTION_TOL;
    if (new_feedback)
    {
        if (rx->last_feedback_tick - motion.last_feedback_tick > 100U) motion.stable = 0U;
        motion.last_feedback_tick = rx->last_feedback_tick;
        motion.last_feedback_count = rx->feedback_count;
        if (motion_abs(position - motion.progress_position) >= 0.05f * MOTION_DEG)
        { motion.last_progress = now; motion.progress_position = position; }
        if (motion_abs(position - g_gimbal_motion.target_pos) <= arrival_tolerance &&
            motion_abs(velocity) <= MOTION_SLOW)
        {
            if (!motion.stable) { motion.stable = 1U; motion.stable_since = rx->last_feedback_tick; }
            if (rx->last_feedback_tick - motion.stable_since >= 200U)
            {
                if (phase == GIMBAL_MOTION_OUT && g_gimbal_motion_config.return_to_start)
                    motion_enter(GIMBAL_MOTION_HOLD, now);
                else if (phase != GIMBAL_MOTION_HOLD)
                {
                    if (motion.absolute_hold) motion_enter(GIMBAL_MOTION_KEEP_POSITION, now);
                    else motion_stop(GIMBAL_MOTION_OK, now);
                    return 1U;
                }
            }
        }
        else motion.stable = 0U;
    }
    if (phase == GIMBAL_MOTION_HOLD && now - motion.phase_tick >= 500U && motion.stable &&
        rx->last_feedback_tick - motion.stable_since >= 200U)
    {
        motion_enter(GIMBAL_MOTION_RETURN, now);
        motion.last_progress = now; motion.progress_position = position;
        g_gimbal_motion.target_pos = g_gimbal_motion.start_pos;
        if (!motion_position(g_gimbal_motion.target_pos)) motion_stop(GIMBAL_MOTION_SEND, HAL_GetTick());
        return 1U;
    }
    if (motion_abs(position - g_gimbal_motion.target_pos) > arrival_tolerance &&
        now - motion.last_progress >= 800U)
    { motion_stop(GIMBAL_MOTION_NO_PROGRESS, now); return 1U; }
    /* 重发的是同一最终目标，不做小步插值；速度、加减速由电机内部控制器管理。 */
    if (now - motion.last_send >= 20U && !motion_position(g_gimbal_motion.target_pos))
        motion_stop(GIMBAL_MOTION_SEND, HAL_GetTick());
    return 1U;
}

static uint8_t motion_queue_position(float angle_deg, float speed_deg_s, uint32_t request)
{
    uint32_t saved;
    if (!motion_finite(angle_deg) ||
        (request == MOTION_NEAREST_POSITION_REQUEST && motion_abs(angle_deg) > GIMBAL_MAX_TARGET_DEG) ||
        !motion_finite(speed_deg_s) || speed_deg_s <= 0.0f || speed_deg_s > GIMBAL_SPEED_LIMIT_DEG_S)
        return 0U;
    saved = lock_interrupts();
    const uint8_t follow = request == MOTION_TRACK_POSITION_REQUEST;
    const uint8_t rolling = follow && g_gimbal_motion.phase == GIMBAL_MOTION_OUT && motion.tracking;
    if ((g_gimbal_motion_request != 0U &&
         !(follow && g_gimbal_motion_request == MOTION_TRACK_POSITION_REQUEST)) ||
        g_gimbal_zero_request != 0U ||
        (g_gimbal_motion.phase != GIMBAL_MOTION_KEEP_POSITION && !rolling) ||
        (g_gimbal_zero.phase != 0U && g_gimbal_zero.phase != 5U && g_gimbal_zero.phase != 6U))
    { unlock_interrupts(saved); return 0U; }
    g_gimbal_motion_config.angle_deg = angle_deg;
    g_gimbal_motion_config.speed_deg_s = speed_deg_s;
    g_gimbal_motion_config.return_to_start = 0U;
    g_gimbal_motion_request = request;
    unlock_interrupts(saved);
    return 1U;
}

uint8_t Gimbal_MoveTo(float angle_deg, float speed_deg_s)
{
    return motion_queue_position(angle_deg, speed_deg_s, MOTION_NEAREST_POSITION_REQUEST);
}

uint8_t Gimbal_MoveToRecordedPosition(float position_rad, float speed_deg_s)
{
    return motion_queue_position(-position_rad / MOTION_DEG, speed_deg_s, MOTION_RECORDED_POSITION_REQUEST);
}

uint8_t Gimbal_TrackPosition(float position_rad, float speed_deg_s)
{
    if (speed_deg_s > ARM_BENCH_YAW_DEG_S) return 0U;
    return motion_queue_position(-position_rad / MOTION_DEG, speed_deg_s, MOTION_TRACK_POSITION_REQUEST);
}

uint8_t Gimbal_IsApproachingTarget(float tolerance_deg)
{
    if (!(tolerance_deg > 0.0f))
        return 0U;

    uint32_t saved = lock_interrupts();
    uint32_t now = HAL_GetTick();
    Gimbal_CanRx_t rx = g_gimbal_can.rx;
    float target = g_gimbal_motion.target_pos;
    uint8_t approaching = g_gimbal_motion.phase == GIMBAL_MOTION_OUT &&
                          g_gimbal_motion.error == GIMBAL_MOTION_OK && g_gimbal_motion_request == 0U;
    unlock_interrupts(saved);

    if (!approaching || rx.range_mask != 7U || rx.status != 1U ||
        rx.feedback_count == 0U || now - rx.last_feedback_tick > 60U)
        return 0U;

    float position = ((float)rx.position_raw / 65535.0f * 2.0f - 1.0f) * rx.pmax;
    return motion_abs(position - target) <= tolerance_deg * MOTION_DEG;
}

void Gimbal_RequestMotionStop(void)
{
    uint32_t saved = lock_interrupts();
    if (g_gimbal_motion_request != 0U || g_gimbal_motion.phase == GIMBAL_MOTION_OUT)
        g_gimbal_motion_request = 2U;
    unlock_interrupts(saved);
}

/* 每次主控启动只安排一次自动回零；故障后不自动重试。
 * 只用既有标定的零点，绝不发送FE或AA保存命令。
 */
static void home_startup(const Gimbal_CanRx_t *rx, uint32_t now)
{
#if GIMBAL_AUTO_HOME_ENABLE
    static uint32_t start;
    static uint8_t started, disable_sent, timeout_cleared;
    static uint32_t clear_tick;
    uint32_t saved;
    if (!started) { started = 1U; start = now; }
    if (g_gimbal_can.task.physical_valid)
        g_gimbal_home.current_angle_deg = -g_gimbal_can.task.position / MOTION_DEG;
    if (g_gimbal_home.phase == 3U) return;
    if (g_gimbal_home.phase != 0U)
    {
        if (g_gimbal_home.phase == 1U || g_gimbal_home.phase == 4U)
            g_gimbal_home.elapsed = now - start;
        if (g_gimbal_motion.phase == GIMBAL_MOTION_ERROR)
        {
            g_gimbal_home.error = g_gimbal_motion.error;
            g_gimbal_home.phase = 3U;
        }
        else if (g_gimbal_motion.phase == GIMBAL_MOTION_KEEP_POSITION && g_gimbal_motion_request == 0U)
        {
            if (g_gimbal_home.phase == 1U)
            {
                /* 已经收到回零到位确认，直接排队顺时针45度，不加停留等待。 */
                g_gimbal_home.zero_reached = 1U;
                if (Gimbal_MoveTo(GIMBAL_INITIAL_ANGLE_DEG, GIMBAL_HOME_SPEED_DEG_S))
                    g_gimbal_home.phase = 4U;
                else
                {
                    g_gimbal_home.error = GIMBAL_MOTION_CONFIG;
                    g_gimbal_home.phase = 3U;
                }
            }
            else if (g_gimbal_home.phase == 4U) g_gimbal_home.phase = 2U;
        }
        return;
    }
    g_gimbal_home.elapsed = now - start;
    if (now - start >= GIMBAL_HOME_READY_TIMEOUT_MS)
    {
        g_gimbal_home.error = GIMBAL_MOTION_FEEDBACK;
        g_gimbal_home.phase = 3U;
        return;
    }
    if (!rx->master_known || rx->range_mask != 7U ||
        (rx->parameter_mask & 0x77U) != 0x77U || !motion_fresh(rx, now)) return;
    if (!motion_can_ok())
    {
        g_gimbal_home.error = GIMBAL_MOTION_CAN;
        g_gimbal_home.phase = 3U;
        return;
    }
    if (rx->status == 0x0DU)
    {
        /* 主控断电造成的通讯丢失允许在新一次启动时清除一次。
         * 其它驱动器故障不自动清除，也不在运动过程中反复恢复使能。
         */
        if (!timeout_cleared)
        {
            timeout_cleared = 1U;
            clear_tick = now;
            if (!motion_special(rx->mode == 1U ? GIMBAL_CAN_ID :
                                0x100U + GIMBAL_CAN_ID, 0xFBU))
            {
                g_gimbal_home.error = GIMBAL_MOTION_SEND;
                g_gimbal_home.phase = 3U;
                return;
            }
            motion_disable_pair();
        }
        if (now - clear_tick < 500U) return;
    }
    if (rx->status >= 2U)
    {
        g_gimbal_home.error = GIMBAL_MOTION_STATUS;
        g_gimbal_home.phase = 3U;
        return;
    }
    if (rx->status == 1U)
    {
        /* 主控单独复位时电机可能仍使能，先失能，再由新反馈确认停止。 */
        if (!disable_sent)
        {
            disable_sent = 1U;
            motion_disable_pair();
        }
        return;
    }
    saved = lock_interrupts();
    if (g_gimbal_motion.phase != GIMBAL_MOTION_IDLE || g_gimbal_motion_request != 0U ||
        g_gimbal_zero.phase != 0U || g_gimbal_zero_request != 0U)
    {
        unlock_interrupts(saved);
        g_gimbal_home.error = GIMBAL_MOTION_CONFIG;
        g_gimbal_home.phase = 3U;
        return;
    }
    g_gimbal_motion_config.angle_deg = 0.0f;
    g_gimbal_motion_config.speed_deg_s = GIMBAL_HOME_SPEED_DEG_S;
    g_gimbal_motion_config.return_to_start = 0U;
    g_gimbal_home.phase = 1U;
    g_gimbal_motion_request = MOTION_NEAREST_POSITION_REQUEST;
    unlock_interrupts(saved);
#else
    (void)rx;
    (void)now;
#endif
}
