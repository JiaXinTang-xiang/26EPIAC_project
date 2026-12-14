#include "localization_config.h"
#include "localization.h"

static const uint8_t localization_motor_ids[4] =
{
    CHASSIS_MOTOR_FL_ID, CHASSIS_MOTOR_FR_ID,
    CHASSIS_MOTOR_BL_ID, CHASSIS_MOTOR_BR_ID
};

static const float localization_feedback_sign[4] =
{
    (CHASSIS_FL_FORWARD_DIR == CHASSIS_DIR_CW) ? 1.0f : -1.0f,
    (CHASSIS_FR_FORWARD_DIR == CHASSIS_DIR_CW) ? 1.0f : -1.0f,
    (CHASSIS_BL_FORWARD_DIR == CHASSIS_DIR_CW) ? 1.0f : -1.0f,
    (CHASSIS_BR_FORWARD_DIR == CHASSIS_DIR_CW) ? 1.0f : -1.0f
};

static field_pose_t localization_pose;
static float localization_wheel_position_mm[4];
static bool localization_have_previous_counts;
static bool localization_have_yaw_reference;
static float localization_yaw_reference_map_deg;
static float localization_previous_raw_yaw_deg;
static float localization_accumulated_yaw_deg;
static float localization_raw_yaw_deg;
static bool localization_raw_yaw_valid;
static uint32_t localization_last_update_tick;

typedef struct
{
    uint32_t tick;
    int64_t counts;
} LocalizationWheelSample_t;

typedef struct
{
    uint32_t tick;
    float yaw;
} LocalizationYawSample_t;

static LocalizationWheelSample_t localization_samples[4][LOCALIZATION_SYNC_HISTORY_SAMPLES];
static uint8_t localization_sample_count[4];
static uint32_t localization_sample_sequence[4];
static double localization_aligned_counts[4];
static bool localization_have_aligned_counts;
static uint32_t localization_aligned_tick;
static uint32_t localization_rebase_tick;
static LocalizationYawSample_t localization_yaws[LOCALIZATION_YAW_HISTORY_SAMPLES];
static uint8_t localization_yaw_count;
static float localization_aligned_yaw;

static void Localization_ResetSync(uint32_t now)
{
    memset(localization_sample_count, 0, sizeof(localization_sample_count));
    memset(localization_sample_sequence, 0, sizeof(localization_sample_sequence));
    localization_have_aligned_counts = false;
    localization_yaw_count = 0U;
    localization_rebase_tick = now;
}

static void Localization_RecordYaw(uint32_t now, float yaw)
{
    if (localization_yaw_count == LOCALIZATION_YAW_HISTORY_SAMPLES)
    {
        memmove(localization_yaws, localization_yaws+1,
            (LOCALIZATION_YAW_HISTORY_SAMPLES-1U)*sizeof(localization_yaws[0]));
        localization_yaw_count--;
    }
    localization_yaws[localization_yaw_count++] = (LocalizationYawSample_t){now, yaw};
}

/* 四轮必须投影到同一真实采样时刻。禁止把不同年龄的缓存当作同步轮位，
 * 也不外推未收到的轮位；后者会让停车确认和故障检测误认车辆静止。 */
static bool Localization_AlignedDelta(float wheel_delta_mm[4], uint32_t now,
                                      uint32_t *sample_tick, float *sample_yaw)
{
    uint32_t oldest_age = 0U;
    double counts[4];
    uint8_t wheel, index;
    for (wheel = 0U; wheel < 4U; wheel++)
    {
        uint8_t count = localization_sample_count[wheel];
        if (count == 0U)
        {
            return false;
        }
        uint32_t age = now-localization_samples[wheel][count-1U].tick;
        if (age > oldest_age)
        {
            oldest_age = age;
        }
    }
    uint32_t common = now-oldest_age;
    if ((int32_t)(common-localization_rebase_tick) < 0 ||
        (localization_have_aligned_counts && (int32_t)(common-localization_aligned_tick) <= 0))
    {
        return false;
    }
    for (wheel = 0U; wheel < 4U; wheel++)
    {
        bool found = false;
        for (index = 0U; index < localization_sample_count[wheel]; index++)
        {
            const LocalizationWheelSample_t *b = &localization_samples[wheel][index];
            if (b->tick == common)
            {
                counts[wheel] = (double)b->counts;
                found = true;
                break;
            }
            if (index > 0U && (int32_t)(b->tick-common) > 0)
            {
                const LocalizationWheelSample_t *a = b-1;
                if ((int32_t)(common-a->tick) >= 0)
                {
                    counts[wheel] = (double)a->counts + (double)(b->counts-a->counts)*
                        (uint32_t)(common-a->tick)/(uint32_t)(b->tick-a->tick);
                    found = true;
                }
                break;
            }
        }
        if (!found)
        {
            return false;
        }
    }
    bool yaw_found = false;
    for (index = 0U; index < localization_yaw_count; index++)
    {
        const LocalizationYawSample_t *b = &localization_yaws[index];
        if (b->tick == common)
        {
            *sample_yaw = b->yaw;
            yaw_found = true;
            break;
        }
        if (index > 0U && (int32_t)(b->tick-common) > 0)
        {
            const LocalizationYawSample_t *a = b-1;
            if ((int32_t)(common-a->tick) >= 0)
            {
                *sample_yaw = a->yaw+(b->yaw-a->yaw)*
                    (float)(uint32_t)(common-a->tick)/(uint32_t)(b->tick-a->tick);
                yaw_found = true;
            }
            break;
        }
    }
    if (!yaw_found)
    {
        return false;
    }
    for (wheel = 0U; wheel < 4U; wheel++)
    {
        wheel_delta_mm[wheel] = localization_have_aligned_counts ?
            (float)(counts[wheel]-localization_aligned_counts[wheel]) *
            CHASSIS_PI*CHASSIS_WHEEL_DIAMETER_MM/LOCALIZATION_COUNTS_PER_WHEEL_REV *
            localization_feedback_sign[wheel] : 0.0f;
        localization_wheel_position_mm[wheel] += wheel_delta_mm[wheel];
        localization_aligned_counts[wheel] = counts[wheel];
    }
    *sample_tick = common;
    localization_aligned_tick = common;
    localization_have_aligned_counts = true;
    return true;
}

static bool Localization_ReadMotors(float wheel_delta_mm[4])
{
    Emm_Motor_Feedback_t feedbacks[4];
    uint8_t index;

    for (index = 0U; index < 4U; index++)
    {
        if (!Emm_Transport_Get_Feedback(localization_motor_ids[index], &feedbacks[index]) ||
            Emm_Transport_Feedback_Is_Stale(localization_motor_ids[index],
                                             LOCALIZATION_FEEDBACK_TIMEOUT_MS))
        {
            return false;
        }
    }

    for (index = 0U; index < 4U; index++)
    {
        if (localization_sample_count[index] == 0U ||
            feedbacks[index].sequence != localization_sample_sequence[index])
        {
            uint8_t count = localization_sample_count[index];
            if (count == LOCALIZATION_SYNC_HISTORY_SAMPLES)
            {
                memmove(localization_samples[index], localization_samples[index]+1,
                    (LOCALIZATION_SYNC_HISTORY_SAMPLES-1U)*sizeof(localization_samples[index][0]));
                count--;
            }
            localization_samples[index][count] = (LocalizationWheelSample_t){
                feedbacks[index].update_tick, feedbacks[index].position_counts};
            localization_sample_count[index] = count+1U;
            localization_sample_sequence[index] = feedbacks[index].sequence;
        }
    }

    if (!localization_have_previous_counts)
    {
        for (index = 0U; index < 4U; index++)
        {
            wheel_delta_mm[index] = 0.0f;
            localization_wheel_position_mm[index] = 0.0f;
        }
        return true;
    }

    return true;
}

static bool Localization_ReadYaw(float *yaw_deg, float *yaw_rate_deg_s)
{
    hwt101_data_t data;

    if ((yaw_deg == NULL) || (yaw_rate_deg_s == NULL) || !HWT101_Read(&data))
    {
        return false;
    }

    *yaw_deg = data.angle[2];
    *yaw_rate_deg_s = data.angular_velocity[2];
    return isfinite(*yaw_deg) && isfinite(*yaw_rate_deg_s);
}

bool Localization_Init(void)
{
    memset(&localization_pose, 0, sizeof(localization_pose));
    memset(localization_wheel_position_mm, 0, sizeof(localization_wheel_position_mm));
    localization_have_previous_counts = false;
    localization_have_yaw_reference = false;
    localization_yaw_reference_map_deg = 0.0f;
    localization_previous_raw_yaw_deg = 0.0f;
    localization_accumulated_yaw_deg = 0.0f;
    localization_raw_yaw_deg = 0.0f;
    localization_raw_yaw_valid = false;
    localization_last_update_tick = HAL_GetTick();
    Localization_ResetSync(localization_last_update_tick);
    return true;
}

void Localization_Update(void)
{
    uint32_t now = HAL_GetTick();
    float current_raw_yaw_deg;
    float current_yaw_rate_deg_s;
    float wheel_delta_mm[4] = {0.0f};
    float dx_body_mm;
    float dy_body_mm;

    if ((uint32_t)(now - localization_last_update_tick) <
        LOCALIZATION_UPDATE_PERIOD_MS)
    {
        return;
    }
    localization_last_update_tick = now;

    localization_pose.hwt101_valid =
        Localization_ReadYaw(&current_raw_yaw_deg, &current_yaw_rate_deg_s) ? 1U : 0U;
    if (localization_pose.hwt101_valid != 0U)
    {
        localization_raw_yaw_deg = current_raw_yaw_deg;
        localization_raw_yaw_valid = true;
        localization_pose.yaw_rate_deg_s = current_yaw_rate_deg_s;
    }
    localization_pose.motor_feedback_valid =
        Localization_ReadMotors(wheel_delta_mm) ? 1U : 0U;

    if (!localization_pose.hwt101_valid ||
        !localization_pose.motor_feedback_valid)
    {
        localization_pose.valid = 0U;
        localization_pose.update_tick = now;
        return;
    }

    if (!localization_have_yaw_reference)
    {
        localization_previous_raw_yaw_deg = current_raw_yaw_deg;
        localization_accumulated_yaw_deg = localization_yaw_reference_map_deg;
        localization_have_yaw_reference = true;
        localization_pose.yaw_deg = localization_yaw_reference_map_deg;
        localization_pose.yaw_delta_deg = 0.0f;
    }
    else
    {
        localization_pose.yaw_delta_deg =
            LocalizationMath_UnwrapAngleDeg(localization_previous_raw_yaw_deg,
                                             current_raw_yaw_deg);
        localization_previous_raw_yaw_deg = current_raw_yaw_deg;
        localization_accumulated_yaw_deg += localization_pose.yaw_delta_deg;
        localization_pose.yaw_deg = localization_accumulated_yaw_deg;
    }

    localization_have_previous_counts = true;
    Localization_RecordYaw(now, localization_pose.yaw_deg);
    uint32_t sample_tick;
    float sample_yaw;
    bool had_aligned_counts = localization_have_aligned_counts;
    if (!Localization_AlignedDelta(wheel_delta_mm, now, &sample_tick, &sample_yaw))
    {
        localization_pose.dx_mm = 0.0f;
        localization_pose.dy_mm = 0.0f;
        /* 保留上次真实四轮样本时间；重复缓存不得累计稳定到位。 */
        if (!localization_have_aligned_counts)
        {
            localization_pose.valid = 0U;
        }
        return;
    }
    LocalizationMath_MecanumBodyDelta(wheel_delta_mm, &dx_body_mm, &dy_body_mm);
    dx_body_mm *= LOCALIZATION_FORWARD_SCALE;
    dy_body_mm *= LOCALIZATION_LATERAL_SCALE;
    localization_pose.dx_mm = dx_body_mm;
    localization_pose.dy_mm = dy_body_mm;
    float midpoint_yaw = had_aligned_counts ?
        (localization_aligned_yaw+sample_yaw)*0.5f : sample_yaw;
    LocalizationMath_IntegrateBodyDelta(&localization_pose.x_mm, &localization_pose.y_mm,
        midpoint_yaw, dx_body_mm, dy_body_mm);
    localization_aligned_yaw = sample_yaw;
    localization_pose.valid = 1U;
    localization_pose.update_tick = sample_tick;
}

bool Localization_Get_Pose(field_pose_t *pose)
{
    if (pose == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL();
    *pose = localization_pose;
    taskEXIT_CRITICAL();
    return pose->valid != 0U;
}

bool Localization_Get_Yaw_Diagnostics(float *raw_yaw_deg,
                                      float *accumulated_yaw_deg,
                                      float *delta_yaw_deg)
{
    if ((raw_yaw_deg == NULL) || (accumulated_yaw_deg == NULL) ||
        (delta_yaw_deg == NULL))
    {
        return false;
    }

    taskENTER_CRITICAL();
    *raw_yaw_deg = localization_raw_yaw_deg;
    *accumulated_yaw_deg = localization_pose.yaw_deg;
    *delta_yaw_deg = localization_pose.yaw_delta_deg;
    taskEXIT_CRITICAL();
    return localization_raw_yaw_valid;
}

bool Localization_Get_Diagnostics(LocalizationDiagnostics_t *diagnostics)
{
    uint32_t now;
    uint8_t index;
    Emm_Motor_Feedback_t feedback;

    if (diagnostics == NULL)
    {
        return false;
    }
    memset(diagnostics, 0, sizeof(*diagnostics));
    taskENTER_CRITICAL();
    now = HAL_GetTick();
    diagnostics->pose_valid = localization_pose.valid;
    diagnostics->hwt101_valid = localization_pose.hwt101_valid;
    for (index = 0U; index < 4U; ++index)
    {
        uint8_t bit = (uint8_t)(1U << index);
        diagnostics->wheel_age_ms[index] = UINT32_MAX;
        if (Emm_Transport_Get_Feedback((uint8_t)(index + 1U), &feedback) &&
            feedback.valid)
        {
            diagnostics->wheel_valid_mask |= bit;
            diagnostics->wheel_age_ms[index] =
                (uint32_t)(now - feedback.update_tick);
        }
        if (((diagnostics->wheel_valid_mask & bit) == 0U) ||
            (diagnostics->wheel_age_ms[index] > LOCALIZATION_FEEDBACK_TIMEOUT_MS))
        {
            diagnostics->wheel_stale_mask |= bit;
        }
    }
    taskEXIT_CRITICAL();
    return true;
}

bool Localization_Get_Wheel_Positions(float wheel_position_mm[4])
{
    if (wheel_position_mm == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL();
    memcpy(wheel_position_mm,
           localization_wheel_position_mm,
           sizeof(localization_wheel_position_mm));
    taskEXIT_CRITICAL();
    return localization_have_previous_counts;
}

void Localization_Set_Pose(float x_mm, float y_mm, float yaw_deg)
{
    float yaw_shift = yaw_deg-localization_pose.yaw_deg;
    for (uint8_t index = 0U; index < localization_yaw_count; index++)
    {
        localization_yaws[index].yaw += yaw_shift;
    }
    localization_aligned_yaw += yaw_shift;
    localization_pose.x_mm = x_mm;
    localization_pose.y_mm = y_mm;
    localization_yaw_reference_map_deg = yaw_deg;
    localization_accumulated_yaw_deg = yaw_deg;
    localization_pose.yaw_delta_deg = 0.0f;
    if (localization_have_yaw_reference)
    {
        localization_pose.yaw_deg = yaw_deg;
    }
}

bool Localization_Rebase_Pose(float x_mm, float y_mm, float yaw_deg)
{
    Emm_Motor_Feedback_t feedbacks[4];
    hwt101_data_t hwt_data;
    uint8_t index;
    uint32_t now;

    if (!isfinite(x_mm) || !isfinite(y_mm) || !isfinite(yaw_deg) ||
        !HWT101_Read(&hwt_data) || !isfinite(hwt_data.angle[2]) ||
        !isfinite(hwt_data.angular_velocity[2]))
    {
        return false;
    }

    for (index = 0U; index < 4U; index++)
    {
        if (!Emm_Transport_Get_Feedback(localization_motor_ids[index],
                                        &feedbacks[index]) ||
            Emm_Transport_Feedback_Is_Stale(localization_motor_ids[index],
                                             LOCALIZATION_FEEDBACK_TIMEOUT_MS))
        {
            return false;
        }
    }

    now = HAL_GetTick();
    taskENTER_CRITICAL();

    /* 位置基准切换后，下一次更新必须从当前反馈开始计算增量，避免跳变。 */
    for (index = 0U; index < 4U; index++)
    {
        localization_wheel_position_mm[index] = 0.0f;
    }
    localization_have_previous_counts = true;

    /* 将 HWT101 当前原始角度与新的地图航向绑定，支持累计 yaw 不断增加。 */
    localization_have_yaw_reference = true;
    localization_yaw_reference_map_deg = yaw_deg;
    localization_previous_raw_yaw_deg = hwt_data.angle[2];
    localization_raw_yaw_deg = hwt_data.angle[2];
    localization_raw_yaw_valid = true;
    localization_accumulated_yaw_deg = yaw_deg;

    localization_pose.x_mm = x_mm;
    localization_pose.y_mm = y_mm;
    localization_pose.yaw_deg = yaw_deg;
    localization_pose.dx_mm = 0.0f;
    localization_pose.dy_mm = 0.0f;
    localization_pose.yaw_delta_deg = 0.0f;
    localization_pose.update_tick = now;
    localization_pose.yaw_rate_deg_s = hwt_data.angular_velocity[2];
    localization_pose.valid = 1U;
    localization_pose.hwt101_valid = 1U;
    localization_pose.motor_feedback_valid = 1U;
    localization_last_update_tick = now;
    Localization_ResetSync(now);
    Localization_RecordYaw(now, yaw_deg);
    /* BASE/区域重定位在可信静止位执行；以该时刻作为四轮共同原点，
     * 避免下一周期清成无效，或丢掉重定位后刚开始的真实位移。 */
    for (index = 0U; index < 4U; index++)
    {
        localization_samples[index][0] = (LocalizationWheelSample_t){now,feedbacks[index].position_counts};
        localization_sample_count[index] = 1U;
        localization_sample_sequence[index] = feedbacks[index].sequence;
        localization_aligned_counts[index] = feedbacks[index].position_counts;
    }
    localization_aligned_tick = now;
    localization_aligned_yaw = yaw_deg;
    localization_have_aligned_counts = true;

    taskEXIT_CRITICAL();
    return true;
}

bool Localization_Is_Valid(void)
{
    return localization_pose.valid != 0U;
}
