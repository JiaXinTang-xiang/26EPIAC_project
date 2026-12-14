/* 一次性标定：只在显式请求、失能且静止时保存，不发送使能或运动指令。
 * 复用串行请求和回复邮箱，保证标定期间没有普通查询插入。
 * 标定完成仅代表本次读回为零，断电后是否保持须由下一轮实测确认。 */
volatile uint32_t g_gimbal_zero_request;
volatile Gimbal_ZeroState_t g_gimbal_zero;

static struct {
    uint32_t start, phase_tick, last_count, last_tick, stable_since;
    uint8_t stable, save;
} zero;

static void zero_fail(uint32_t error)
{
    /* 本流程从不使能；失败后不重发保存指令，避免误覆盖零点。 */
    g_gimbal_zero.error = error;
    g_gimbal_zero.phase = 6U;
}

static void zero_read(uint32_t phase, uint8_t rid, uint32_t now)
{
    g_gimbal_zero.phase = phase;
    zero.phase_tick = now;
    if (!motion_reg(0x33U, rid)) zero_fail(GIMBAL_MOTION_SEND);
}

static uint8_t zero_task(const Gimbal_CanRx_t *rx, uint32_t now)
{
    uint32_t saved, request, phase;
    float value, velocity;
    Gimbal_MotionRegReply_t reply;
    saved = lock_interrupts();
    request = g_gimbal_zero_request;
    g_gimbal_zero_request = 0U;
    phase = g_gimbal_zero.phase;
    reply = g_gimbal_motion_regreply;
    /* 取走请求的同一临界区先占有标定状态，阻止其他任务插入试动。 */
    if (phase == 0U && request != 0U) g_gimbal_zero.phase = 1U;
    unlock_interrupts(saved);

    if (phase == 0U || phase == 5U || phase == 6U)
    {
        if (request == 0U) return 0U;
        /* 每次主控启动只受理一次，失败也需重新检查后复位。
         * 避免重复点击导致第二次保存，把错误位置覆盖成新零点。 */
        if (phase != 0U) return 0U;
        if ((request != 1U && request != 0x5A45524FUL) ||
            g_gimbal_motion_request != 0U ||
            (g_gimbal_motion.phase != GIMBAL_MOTION_IDLE &&
             g_gimbal_motion.phase != GIMBAL_MOTION_DONE &&
             g_gimbal_motion.phase != GIMBAL_MOTION_ERROR))
        { zero_fail(GIMBAL_MOTION_CONFIG); return 1U; }
        zero.start = now;
        zero.save = request == 0x5A45524FUL;
        zero.stable = 0U;
        zero.last_count = rx->feedback_count;
        zero.last_tick = rx->last_feedback_tick;
        g_gimbal_zero.phase = 1U;
        phase = 1U;
    }

    g_gimbal_zero.elapsed = now - zero.start;
    if (g_gimbal_zero.elapsed >= 5000U)
    { zero_fail(GIMBAL_MOTION_TIMEOUT); return 1U; }
    if (!motion_can_ok())
    { zero_fail(GIMBAL_MOTION_CAN); return 1U; }
    if (!rx->master_known || rx->mst_id != 0U || rx->esc_id != GIMBAL_CAN_ID ||
        rx->range_mask != 7U || !motion_finite(rx->pmax) || rx->pmax <= 0.0f ||
        !motion_finite(rx->vmax) || rx->vmax <= 0.0f)
    { zero_fail(GIMBAL_MOTION_CONFIG); return 1U; }
    if (!motion_fresh(rx, now) || rx->status != 0U)
    { zero_fail(GIMBAL_MOTION_STATUS); return 1U; }
    velocity = ((float)rx->velocity_raw / 4095.0f * 2.0f - 1.0f) * rx->vmax;
    if (!motion_finite(velocity) || motion_abs(velocity) > 0.5f * MOTION_DEG)
    { zero_fail(GIMBAL_MOTION_STATUS); return 1U; }

    if (phase == 1U)
    {
        if (rx->feedback_count != zero.last_count)
        {
            if (rx->last_feedback_tick - zero.last_tick > 100U) zero.stable = 0U;
            zero.last_count = rx->feedback_count;
            zero.last_tick = rx->last_feedback_tick;
            if (!zero.stable)
            { zero.stable = 1U; zero.stable_since = rx->last_feedback_tick; }
            if (rx->last_feedback_tick - zero.stable_since >= 200U)
            { zero_read(7U, 0x0AU, now); return 1U; }
        }
        if (!pending.active && now - motion.last_send >= 40U && !motion_feedback_query())
            zero_fail(GIMBAL_MOTION_SEND);
        return 1U;
    }

    if (phase == 3U)
    {
        /* 保存可能写入非易失存储，期间不插入查询，也绝不重复保存。
         * 仍要求新鲜失能反馈；较长的保存延迟会安全报失败而非误报成功。 */
        if (now - zero.phase_tick >= 200U)
            zero_read(4U, 0x50U, now);
        return 1U;
    }

    if (phase == 8U)
    {
        if (rx->feedback_count != zero.last_count &&
            (int32_t)(rx->last_feedback_tick - zero.phase_tick) >= 0)
        {
            value = ((float)rx->position_raw / 65535.0f * 2.0f - 1.0f) * rx->pmax;
            if (motion_abs(value) > MOTION_TOL) zero_fail(GIMBAL_MOTION_ENVELOPE);
            else g_gimbal_zero.phase = 5U;
            return 1U;
        }
        if (now - zero.phase_tick >= 300U)
        { zero_fail(GIMBAL_MOTION_FEEDBACK); return 1U; }
        if (!pending.active && now - motion.last_send >= 40U && !motion_feedback_query())
            zero_fail(GIMBAL_MOTION_SEND);
        return 1U;
    }

    if (now - zero.phase_tick >= 300U)
    { zero_fail(GIMBAL_MOTION_REGISTER); return 1U; }
    if (reply.request != motion.reg_request || reply.command != 0x33U ||
        reply.tick - zero.phase_tick > 300U) return 1U;
    if (phase == 7U)
    {
        if (reply.rid != 0x0AU) return 1U;
        if (reply.raw != 1U && reply.raw != 2U)
        { zero_fail(GIMBAL_MOTION_CONFIG); return 1U; }
        g_gimbal_zero.mode = reply.raw;
        zero_read(2U, 0x50U, now);
        return 1U;
    }
    if (reply.rid != 0x50U) return 1U;
    memcpy(&value, &reply.raw, 4U);
    if (!motion_finite(value) || motion_abs(value) > rx->pmax)
    { zero_fail(GIMBAL_MOTION_CONFIG); return 1U; }
    if (phase == 2U)
    {
        g_gimbal_zero.before_pos = value;
        if (!zero.save)
        { g_gimbal_zero.after_pos = value; g_gimbal_zero.phase = 5U; return 1U; }
        /* FE保存当前输出轴位置为零；不发送AA整机参数保存，不切换运行模式。 */
        g_gimbal_zero.phase = 3U;
        zero.phase_tick = now;
        ++g_gimbal_zero.save_count;
        if (!motion_special(g_gimbal_zero.mode == 1U ? GIMBAL_CAN_ID :
                            0x100U + GIMBAL_CAN_ID, 0xFEU))
            zero_fail(GIMBAL_MOTION_SEND);
        return 1U;
    }
    g_gimbal_zero.after_pos = value;
    if (motion_abs(value) > MOTION_TOL)
    { zero_fail(GIMBAL_MOTION_ENVELOPE); return 1U; }
    zero.phase_tick = now;
    zero.last_count = rx->feedback_count;
    g_gimbal_zero.phase = 8U;
    if (!motion_feedback_query()) zero_fail(GIMBAL_MOTION_SEND);
    return 1U;
}
