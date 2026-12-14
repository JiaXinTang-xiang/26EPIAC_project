#include "debug_config.h"
#include "navigation_config.h"
#include "chassis_config.h"
#include "field_navigation.h"
#include "field_trajectory_tracker.h"
#include <stdio.h>

/* 导航参数见 navigation_config.h，诊断开关和输出间隔见 debug_config.h。 */
static FieldNavigationState_t field_navigation_state;
static float field_navigation_target_x_mm;
static float field_navigation_target_y_mm;
static float field_navigation_target_yaw_deg;
static float field_navigation_yaw_tolerance_deg;
static uint32_t field_navigation_deadline_tick;
static uint32_t field_navigation_last_update_tick;
static FieldNavigationFault_t field_navigation_fault;
static uint32_t field_navigation_process_count;
static uint32_t field_navigation_successful_command_count;
static uint32_t field_navigation_command_fail_count;
static uint32_t field_navigation_pose_invalid_count;
static uint32_t field_navigation_pose_invalid_streak;
static uint32_t field_navigation_settle_count;
static uint32_t field_navigation_last_settle_pose_tick;
static uint32_t field_navigation_last_log_tick;

static uint32_t field_navigation_last_command_tick;
static uint8_t field_navigation_last_pose_valid;
static uint8_t field_navigation_fault_snapshot_valid;
static uint32_t field_navigation_fault_tick;
static LocalizationDiagnostics_t field_navigation_fault_localization;
static uint16_t field_navigation_acceptance_mm;
static bool field_navigation_stop_at_target;
/* 当前目标是否由点位测试命令启动；正式路线目标始终为 false。 */
static bool field_navigation_point_test_active;
static bool field_navigation_turn_position_mode;
static bool field_navigation_turn_xy_aligned;
static bool field_navigation_turn_command_sent;
static uint8_t field_navigation_turn_trim_settle_count;
static uint32_t field_navigation_turn_ready_tick;
static uint32_t field_navigation_turn_wait_budget_ms;  // 本次位置转角的有界等待预算，单位ms；大角度按最低有效转速预留
static uint8_t field_navigation_turn_send_retry_count;
static bool field_navigation_turn_stop_sent;            // 当前稳定窗口已成功发送停车；再次微调后必须重新停车
static uint32_t field_navigation_turn_settle_tick;      // 最近一次用于转向稳定计数的定位时间，防止重复缓存凑足样本
static FieldNavigationTiming_t field_navigation_timing; // 最近目标的只读耗时快照
static bool field_navigation_turn_gap_pending;          // 正常完成旋转后等待下一目标首次平移
static uint32_t field_navigation_turn_done_tick;        // 上一次正常旋转完成时刻，供衔接耗时使用
static bool field_navigation_route_profile;             // 当前目标使用正式路线平移速度规划
static bool field_navigation_stop_profile;              // 显式精确停车，使用定位速度前瞻；当前由扫码动作启用
static struct
{
    float x_mm, y_mm;
    float vx_mm_s, vy_mm_s;
    uint32_t pose_tick;
} field_navigation_dock_feedback;
static bool field_navigation_route_target;              // 当前目标属于正式路线；几何和安全交接独立于速度控制方式
static bool field_navigation_turn_approach;             // 当前平移紧接同坐标转向，采用径向到位和连续减速
static bool field_navigation_corner_merge;              // 圆角后浅角合流；不向普通经过点推广特殊横偏/方向门槛
static float field_navigation_continuation_mm;          // 当前点之后的同向直线长度，单位 mm
static float field_navigation_entry_speed;              // 连续入口/圆角后合流的交接末速，单位 mm/s；由路线几何显式授权
static float field_navigation_profile_speed;            // 上次成功输出的平移合速度，单位 mm/s；不是速度反馈
static float field_navigation_profile_dx;               // 本目标初始行驶方向的世界坐标 X 单位分量
static float field_navigation_profile_dy;               // 本目标初始行驶方向的世界坐标 Y 单位分量
static float field_navigation_profile_yaw;              // 上次路线目标航向，单位 deg
static uint32_t field_navigation_profile_tick;          // 上次成功平移输出时间，单位 ms
static uint32_t field_navigation_lateral_settle_tick;   // 横移开始连续到位并发送零速的时刻，单位ms

/*============================== 通用连续圆角：复用已验证的串行推进上下文 ==============================*/
static struct
{
    bool active;                 // 仅专用标志启动；沿用原串行推进和故障链
    bool turning;                // 已进入提前转弯段，不等待入口径向到位
    bool handoff_ready;          // 圆角已成功完成；下一同向直线可继承实际最后输出的速度
    bool exiting;                // 已进入圆角出口，保持前进交接
    const char *fault_reason;    // 静态故障文本，只用于只读日志
    float entry_x;               // 圆角起点世界X，单位mm
    float entry_y;               // 圆角起点世界Y，单位mm
    float pivot_x;               // 圆心世界X，单位mm；不再固定右后轮
    float pivot_y;               // 圆心世界Y，单位mm
    float radius;                // 本目标半径，单位mm；上传几何，不改变稳定基准参数
    float in_x, in_y;            // 入弯行驶方向单位向量，和车头方向分别表达
    float out_x, out_y;          // 出弯行驶方向单位向量
    float handedness;           // 局部N到E参考系到世界的行列式，+1右弯、-1左弯
    float motion_sign;          // +1前进、-1倒车，输出车体速度时使用
    float omega;                 // 最近角速度指令，单位rad/s；不是反馈
    bool approach_correcting;    // 小横偏在直线内边走边收敛，入弯门槛不变
    bool approach_aligning;      // 接近线横偏/航向尚未收敛，先纠偏再推进
    bool approach_stable;        // 当前纠偏稳定窗口已经开始
    bool approach_ramp;          // 纠偏后按加速度恢复前进，避免零速切回高速
    uint32_t approach_pose_tick; // 只用不同的新鲜定位样本确认稳定
    uint32_t approach_stable_tick;
    uint32_t approach_command_tick;
    float approach_speed;        // 纠偏恢复后的前进速度指令，单位 mm/s
    bool entry_rotation;         // v5作业入口沿直线移动并调整车头；复用同一推进/取消/故障上下文
    float entry_length;          // 入口移动旋转长度，单位mm；与圆角半径分别表达
    float entry_sweep;           // 入口车头转角，单位deg；世界CCW为正
    float entry_yaw;             // 移动旋转起始车头航向，单位deg
} field_navigation_pivot;

static bool field_navigation_square_test_active;
static uint8_t field_navigation_square_group;
static uint8_t field_navigation_square_segment;
static uint8_t field_navigation_square_completed;
static float field_navigation_square_origin_x_mm;
static float field_navigation_square_origin_y_mm;
static float field_navigation_square_heading_deg;

static bool FieldNavigation_SetSquareSegmentTarget(void)
{
    float target_x_mm = field_navigation_square_origin_x_mm;
    float target_y_mm = field_navigation_square_origin_y_mm;
    float side_mm = (field_navigation_square_group == 0U) ?
                    FIELD_NAV_SQUARE_SIDE_1_MM :
                    FIELD_NAV_SQUARE_SIDE_2_MM;

    switch (field_navigation_square_segment)
    {
    case 0U:
        target_x_mm += side_mm;
        break;
    case 1U:
        target_x_mm += side_mm;
        target_y_mm -= side_mm;
        break;
    case 2U:
        target_y_mm -= side_mm;
        break;
    case 3U:
        break;
    default:
        return false;
    }

    return FieldNavigation_SetPointTestTarget(target_x_mm,
                                              target_y_mm,
                                              field_navigation_square_heading_deg,
                                              0U);
}

static float FieldNavigation_Clamp(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static float FieldNavigation_NearestEquivalentYaw(float target_yaw_deg,
                                                  float current_yaw_deg)
{
    float error = target_yaw_deg - current_yaw_deg;

    while (error > 180.0f)
    {
        target_yaw_deg -= 360.0f;
        error -= 360.0f;
    }
    while (error <= -180.0f)
    {
        target_yaw_deg += 360.0f;
        error += 360.0f;
    }
    return target_yaw_deg;
}

static void FieldNavigation_UpdateDockFeedback(const field_pose_t *pose)
{
    uint32_t elapsed = pose->update_tick-field_navigation_dock_feedback.pose_tick;
    if (elapsed == 0U)
    {
        return; /* 同一定位缓存不能再次估速或累计稳定。 */
    }
    float dt = elapsed/1000.0f;
    float vx = (pose->x_mm-field_navigation_dock_feedback.x_mm)/dt;
    float vy = (pose->y_mm-field_navigation_dock_feedback.y_mm)/dt;
    float alpha = (float)elapsed/(FIELD_NAV_DOCK_VELOCITY_FILTER_MS+elapsed);
    field_navigation_dock_feedback.vx_mm_s += alpha*(vx-field_navigation_dock_feedback.vx_mm_s);
    field_navigation_dock_feedback.vy_mm_s += alpha*(vy-field_navigation_dock_feedback.vy_mm_s);
    field_navigation_dock_feedback.x_mm = pose->x_mm;
    field_navigation_dock_feedback.y_mm = pose->y_mm;
    field_navigation_dock_feedback.pose_tick = pose->update_tick;
}

static float FieldNavigation_DockAxisCommand(float error_mm, float velocity_mm_s)
{
    float along = velocity_mm_s * (error_mm >= 0.0f ? 1.0f : -1.0f);
    float stopping = along*FIELD_NAV_DOCK_BRAKE_LOOKAHEAD_MS/1000.0f;
    if (along > 0.0f)
    {
        stopping = fmaxf(stopping, along*along/(2.0f*FIELD_NAV_ROUTE_DECEL_MM_S2) +
            along*FIELD_NAV_ROUTE_BRAKE_RESPONSE_MS/1000.0f);
    }
    float predicted_error = error_mm-copysignf(1.0f,error_mm)*stopping;
    /* 尚未过点时只提前收油，不因预测过点而提前反向；实际偏出后仍允许纠回。 */
    if (predicted_error*error_mm <= 0.0f)
    {
        return 0.0f;
    }
    /* 以容差带内部为停车目标，避免预测反馈渐近逼近容差边缘而长时间慢爬。
     * 已预测需要收油时仍直接返回零；保留原制动前瞻和到点停车确认。 */
    return FIELD_NAV_DOCK_POSITION_KP*(predicted_error +
        copysignf(field_navigation_acceptance_mm*0.5f,error_mm));
}

static void FieldNavigation_BeginTiming(void)
{
    uint32_t sequence = field_navigation_timing.sequence + 1U;
    memset(&field_navigation_timing, 0, sizeof(field_navigation_timing));
    field_navigation_timing.sequence = sequence;
    field_navigation_timing.target_tick = HAL_GetTick();
}

static void FieldNavigation_LogTarget(const char *kind)
{
#if FIELD_NAV_TIMING_LOG
    printf("[NAV TIME] seq=%lu event=target tick=%lu kind=%s x=%.1f y=%.1f yaw=%.1f continuation=%.1f\r\n",
           (unsigned long)field_navigation_timing.sequence,
           (unsigned long)field_navigation_timing.target_tick, kind,
           (double)field_navigation_target_x_mm, (double)field_navigation_target_y_mm,
           (double)field_navigation_target_yaw_deg, (double)field_navigation_continuation_mm);
#else
    (void)kind;
#endif
}

static void FieldNavigation_RecordCompletion(void)
{
    field_navigation_timing.completion_tick = HAL_GetTick();
    field_navigation_timing.completion_valid = 1U;
#if FIELD_NAV_TIMING_LOG
    printf("[NAV TIME] seq=%lu event=done tick=%lu total_ms=%lu\r\n",
           (unsigned long)field_navigation_timing.sequence,
           (unsigned long)field_navigation_timing.completion_tick,
           (unsigned long)(field_navigation_timing.completion_tick -
                           field_navigation_timing.target_tick));
#endif
}

static void FieldNavigation_RecordTranslation(float vx, float vy)
{
    if (field_navigation_timing.first_translation_valid ||
        hypotf(vx, vy) <= 0.01f) return;
    field_navigation_timing.first_translation_valid = 1U;
    field_navigation_timing.first_translation_tick = HAL_GetTick();
    if (field_navigation_turn_gap_pending)
    {
        field_navigation_timing.turn_gap_valid = 1U;
        field_navigation_timing.turn_gap_ms = HAL_GetTick() - field_navigation_turn_done_tick;
        field_navigation_turn_gap_pending = false;
    }
#if FIELD_NAV_TIMING_LOG
    printf("[NAV TIME] seq=%lu event=move tick=%lu start_ms=%lu turn_gap_valid=%u turn_gap_ms=%lu\r\n",
           (unsigned long)field_navigation_timing.sequence,
           (unsigned long)field_navigation_timing.first_translation_tick,
           (unsigned long)(HAL_GetTick() - field_navigation_timing.target_tick),
           (unsigned)field_navigation_timing.turn_gap_valid,
           (unsigned long)field_navigation_timing.turn_gap_ms);
#endif
}

static void FieldNavigation_RecordStage(bool trim, float error_deg)
{
    uint8_t *valid = trim ? &field_navigation_timing.trim_valid :
                            &field_navigation_timing.settle_valid;
    if (*valid != 0U) return;
    *valid = 1U;
    if (trim) field_navigation_timing.trim_tick = HAL_GetTick();
    else field_navigation_timing.settle_tick = HAL_GetTick();
#if FIELD_NAV_TIMING_LOG
    printf("[NAV TIME] seq=%lu event=%s tick=%lu elapsed_ms=%lu yaw_err=%.2f\r\n",
           (unsigned long)field_navigation_timing.sequence,
           trim ? "trim" : "settle", (unsigned long)HAL_GetTick(),
           (unsigned long)(HAL_GetTick() - field_navigation_timing.target_tick),
           (double)error_deg);
#else
    (void)error_deg;
#endif
}

static bool FieldNavigation_Stop(void)
{
    bool stopped = Chassis_Vel_Move(0.0f, 0.0f, 0.0f);
    field_navigation_profile_speed = 0.0f;
    return stopped;
}

static void FieldNavigation_SetFault(FieldNavigationFault_t fault)
{
#if FIELD_NAV_TIMING_LOG || FIELD_NAV_DIAGNOSTIC_LOG
    bool pivot_active = field_navigation_pivot.active;
    uint8_t pivot_phase = field_navigation_pivot.exiting ? 2U :
        field_navigation_pivot.turning ? 1U : field_navigation_pivot.approach_aligning ? 3U : 0U;
    field_pose_t pivot_pose = {0};
    bool pivot_pose_valid = pivot_active && Localization_Get_Pose(&pivot_pose);
    float pivot_error_x = 0.0f, pivot_error_y = 0.0f;
    if (pivot_pose_valid)
    {
        if (field_navigation_pivot.entry_rotation)
        {
            float dx=pivot_pose.x_mm-field_navigation_pivot.entry_x;
            float dy=pivot_pose.y_mm-field_navigation_pivot.entry_y;
            pivot_error_x=field_navigation_pivot.entry_length-dx*field_navigation_pivot.in_x-dy*field_navigation_pivot.in_y;
            pivot_error_y=dx*field_navigation_pivot.out_x+dy*field_navigation_pivot.out_y;
        }
        else
        {
        float dx=pivot_pose.x_mm-field_navigation_pivot.pivot_x;
        float dy=pivot_pose.y_mm-field_navigation_pivot.pivot_y;
        float x=dx*field_navigation_pivot.out_x+dy*field_navigation_pivot.out_y;
        float y=dx*field_navigation_pivot.in_x+dy*field_navigation_pivot.in_y;
        float angle=fminf(3.14159265f/2.0f,fmaxf(0.0f,atan2f(y,-x)));
        float ex=field_navigation_pivot.turning ? -field_navigation_pivot.radius*cosf(angle)-x :
                 -field_navigation_pivot.radius-x;
        float ey=field_navigation_pivot.turning ? field_navigation_pivot.radius*sinf(angle)-y : 0.0f;
        if(field_navigation_pivot.exiting) ex=0.0f;
        pivot_error_x=ex*field_navigation_pivot.out_x+ey*field_navigation_pivot.in_x;
        pivot_error_y=ex*field_navigation_pivot.out_y+ey*field_navigation_pivot.in_y;
        }
    }
#endif
    /* ControlTask refreshes localization before the route consumes FAULT on
     * its next iteration. Freeze cached health now, before stop/cleanup. */
    field_navigation_fault_tick = HAL_GetTick();
    field_navigation_fault_snapshot_valid =
        Localization_Get_Diagnostics(&field_navigation_fault_localization) ? 1U : 0U;
    bool stopped = FieldNavigation_Stop();
    if (!stopped) field_navigation_command_fail_count++;
    field_navigation_pivot.active = false;
    field_navigation_pivot.handoff_ready = false;
    field_navigation_turn_gap_pending = false;
    field_navigation_point_test_active = false;
    field_navigation_fault = fault;
    field_navigation_state = FIELD_NAV_FAULT;
#if FIELD_NAV_TIMING_LOG || FIELD_NAV_DIAGNOSTIC_LOG
    if (pivot_active && field_navigation_pivot.entry_rotation)
        printf("[NAV ENTRY FAULT] seq=%lu tick=%lu remain=%.1f cross=%.1f stop_ok=%u reason=%s\r\n",
            (unsigned long)field_navigation_timing.sequence,(unsigned long)field_navigation_fault_tick,
            (double)pivot_error_x,(double)pivot_error_y,stopped ? 1U : 0U,
            field_navigation_pivot.fault_reason!=NULL ? field_navigation_pivot.fault_reason : "shared_fault");
#endif
#if FIELD_NAV_TIMING_LOG || FIELD_NAV_DIAGNOSTIC_LOG
    /* 单次故障只记一条；故障时刻和现场已保存，停车发送结果不能被清理吞掉。 */
    if (pivot_active)
        printf("[NAV PIVOT FAULT] seq=%lu tick=%lu fault=%u phase=%u pose_valid=%u pose=(%.1f,%.1f,%.2f) rate=%.2f xy=(%.1f,%.1f) stop_ok=%u reason=%s\r\n",
               (unsigned long)field_navigation_timing.sequence, (unsigned long)field_navigation_fault_tick,
               (unsigned)fault, (unsigned)pivot_phase, pivot_pose_valid ? 1U : 0U,
               (double)pivot_pose.x_mm, (double)pivot_pose.y_mm, (double)pivot_pose.yaw_deg,
               (double)pivot_pose.yaw_rate_deg_s, (double)pivot_error_x, (double)pivot_error_y, stopped ? 1U : 0U,
               field_navigation_pivot.fault_reason != NULL ? field_navigation_pivot.fault_reason :
               fault == FIELD_NAV_FAULT_POSE_INVALID ? "pose_invalid" :
               fault == FIELD_NAV_FAULT_CHASSIS_COMMAND ? "chassis_command" :
               fault == FIELD_NAV_FAULT_TIMEOUT ? "timeout" : "corner_track");
#endif
}

static bool FieldNavigation_StopPositionTurn(void)
{
    if (field_navigation_turn_stop_sent) return true;
    if (!Chassis_Vel_Move(0.0f, 0.0f, 0.0f))
    {
        field_navigation_command_fail_count++;
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
        return false;
    }
    field_navigation_turn_stop_sent = true;
    field_navigation_profile_speed = 0.0f;
    return true;
}

static bool FieldNavigation_CompletePositionTurn(void)
{
    /* 同一稳定窗口只发送一次已检查的停车；失败不能被 DONE 覆盖。 */
    if (!FieldNavigation_StopPositionTurn()) return false;
    field_navigation_turn_position_mode = false;
    field_navigation_turn_xy_aligned = false;
    field_navigation_turn_trim_settle_count = 0U;
    field_navigation_state = FIELD_NAV_DONE;
    field_navigation_point_test_active = false;
    field_navigation_fault = FIELD_NAV_FAULT_NONE;
    FieldNavigation_RecordCompletion();
    field_navigation_turn_gap_pending = true;
    field_navigation_turn_done_tick = field_navigation_timing.completion_tick;
    return true;
}

/* 用分离轴检查当前实体矩形；保护依据实际禁行区，不把软轨迹误差当碰撞。
 * 全部正式路线圆角共用；上位机按封路标记中心实物和完整禁行区校验名义扫掠。
 * 临时障碍不下发至固件，本函数仅保护下列固定实体，不能据此宣称实时避开临时实物。 */
static bool FieldNavigation_RawBodyClear(const field_pose_t *pose, float reserve)
{
    float yaw = pose->yaw_deg*3.14159265358979323846f/180.0f;
    float dx = FIELD_NAV_RAW_TURNTABLE_X_MM-pose->x_mm;
    float dy = FIELD_NAV_RAW_TURNTABLE_Y_MM-pose->y_mm;
    float gx = fmaxf(0.0f, fabsf(cosf(yaw)*dx+sinf(yaw)*dy)-CHASSIS_BODY_LENGTH_MM/2.0f);
    float gy = fmaxf(0.0f, fabsf(-sinf(yaw)*dx+cosf(yaw)*dy)-CHASSIS_BODY_WIDTH_MM/2.0f);
    return hypotf(gx,gy)>FIELD_NAV_RAW_TURNTABLE_RADIUS_MM+reserve;
}

/* 圆角后的直行同样保护转盘。按当前请求方向检查制动段的车身，
 * 距离截在本导航段目标处，下一段的曲线由所属圆角控制检查。 */
static bool FieldNavigation_RawMotionClear(const field_pose_t *pose,
                                           float vx, float vy, float vw)
{
    float yaw = pose->yaw_deg*3.14159265358979323846f/180.0f;
    float wx = cosf(yaw)*vx-sinf(yaw)*vy;
    float wy = sinf(yaw)*vx+cosf(yaw)*vy;
    float speed = hypotf(wx,wy);
    float response = FIELD_NAV_ROUTE_BRAKE_RESPONSE_MS/1000.0f+
        (uint32_t)(HAL_GetTick()-pose->update_tick)/1000.0f;
    float travel = speed*response+speed*speed/(2.0f*FIELD_NAV_ROUTE_DECEL_MM_S2);
    float target_distance = hypotf(field_navigation_target_x_mm-pose->x_mm,
                                  field_navigation_target_y_mm-pose->y_mm);
    if (!field_navigation_stop_at_target)
    {
        travel = fminf(travel,target_distance);
    }
    float body = hypotf(CHASSIS_BODY_LENGTH_MM,CHASSIS_BODY_WIDTH_MM)/2.0f;
    float rotation = fmaxf(fabsf(pose->yaw_rate_deg_s),fabsf(vw)*180.0f/3141.59265359f)*response;
    float margin = FIELD_NAV_QR_PIVOT_BODY_MARGIN_MM+body*fminf(2.0f,
        rotation*3.14159265358979323846f/180.0f);
    unsigned steps = (unsigned)ceilf(travel/FIELD_NAV_RAW_SWEEP_STEP_MM)+1U;
    for (unsigned index = 0U; index <= steps; index++)
    {
        field_pose_t future = *pose;
        float offset = travel*(float)index/steps/fmaxf(0.001f,speed);
        future.x_mm += wx*offset;
        future.y_mm += wy*offset;
        if (!FieldNavigation_RawBodyClear(&future,margin+FIELD_NAV_RAW_SWEEP_STEP_MM/2.0f))
        {
            return false;
        }
    }
    float observed_x = field_navigation_dock_feedback.vx_mm_s;
    float observed_y = field_navigation_dock_feedback.vy_mm_s;
    float observed_speed = hypotf(observed_x,observed_y);
    float observed_travel = observed_speed*response+
        observed_speed*observed_speed/(2.0f*FIELD_NAV_ROUTE_DECEL_MM_S2);
    if (!field_navigation_stop_at_target)
    {
        observed_travel = fminf(observed_travel,target_distance);
    }
    steps = (unsigned)ceilf(observed_travel/FIELD_NAV_RAW_SWEEP_STEP_MM)+1U;
    for (unsigned index = 0U; index <= steps; index++)
    {
        field_pose_t future = *pose;
        float offset = observed_travel*(float)index/steps/fmaxf(0.001f,observed_speed);
        future.x_mm += observed_x*offset;
        future.y_mm += observed_y*offset;
        if (!FieldNavigation_RawBodyClear(&future,margin+FIELD_NAV_RAW_SWEEP_STEP_MM/2.0f))
        {
            return false;
        }
    }
    return true;
}

static bool FieldNavigation_QrBodyClear(const field_pose_t *pose)
{
    float a = pose->yaw_deg*3.14159265358979323846f/180.0f;
    float c = cosf(a), s = sinf(a);
    float hl = CHASSIS_BODY_LENGTH_MM/2.0f, hw = CHASSIS_BODY_WIDTH_MM/2.0f;
    float margin = FIELD_NAV_QR_PIVOT_BODY_MARGIN_MM;
    float rx = hl*fabsf(c)+hw*fabsf(s), ry = hl*fabsf(s)+hw*fabsf(c);
    if (pose->x_mm-rx <= margin || pose->y_mm-ry <= margin ||
        pose->x_mm+rx >= FIELD_NAV_QR_PIVOT_FIELD_SIZE_MM-margin ||
        pose->y_mm+ry >= FIELD_NAV_QR_PIVOT_FIELD_SIZE_MM-margin) return false;
    const float blocks[5][4] = {
        {FIELD_NAV_QR_PIVOT_BLOCK_NEAR_MM,FIELD_NAV_QR_PIVOT_BLOCK_NEAR_MM,FIELD_NAV_QR_PIVOT_BLOCK_INNER_LOW_MM,FIELD_NAV_QR_PIVOT_BLOCK_INNER_LOW_MM},
        {FIELD_NAV_QR_PIVOT_BLOCK_INNER_HIGH_MM,FIELD_NAV_QR_PIVOT_BLOCK_NEAR_MM,FIELD_NAV_QR_PIVOT_BLOCK_FAR_MM,FIELD_NAV_QR_PIVOT_BLOCK_INNER_LOW_MM},
        {FIELD_NAV_QR_PIVOT_BLOCK_NEAR_MM,FIELD_NAV_QR_PIVOT_BLOCK_INNER_HIGH_MM,FIELD_NAV_QR_PIVOT_BLOCK_INNER_LOW_MM,FIELD_NAV_QR_PIVOT_BLOCK_FAR_MM},
        {FIELD_NAV_QR_PIVOT_BLOCK_INNER_HIGH_MM,FIELD_NAV_QR_PIVOT_BLOCK_INNER_HIGH_MM,FIELD_NAV_QR_PIVOT_BLOCK_FAR_MM,FIELD_NAV_QR_PIVOT_BLOCK_FAR_MM},
        {FIELD_NAV_CORNER_STORAGE_X_MIN_MM,FIELD_NAV_CORNER_STORAGE_Y_MIN_MM,FIELD_NAV_CORNER_STORAGE_X_MAX_MM,FIELD_NAV_QR_PIVOT_FIELD_SIZE_MM}
    };
    for (unsigned i=0U;i<5U;++i)
    {
        float bx=(blocks[i][0]+blocks[i][2])/2.0f;
        float by=(blocks[i][1]+blocks[i][3])/2.0f;
        float ex=(blocks[i][2]-blocks[i][0])/2.0f+margin;
        float ey=(blocks[i][3]-blocks[i][1])/2.0f+margin;
        float dx=pose->x_mm-bx,dy=pose->y_mm-by;
        bool separate=fabsf(dx)>rx+ex || fabsf(dy)>ry+ey ||
            fabsf(c*dx+s*dy)>hl+ex*fabsf(c)+ey*fabsf(s) ||
            fabsf(-s*dx+c*dy)>hw+ex*fabsf(s)+ey*fabsf(c);
        if (!separate) return false;
    }
    return FieldNavigation_RawBodyClear(pose,margin);
}

/* 在随入/出弯方向旋转或镜像的局部坐标系中复用稳定N到E公式；
 * 倒车只改变车体速度投影，不把平移方向误当车头方向。三轴同周期发送。 */
static void FieldNavigation_ProcessQrPivot(const field_pose_t *world_pose)
{
    const float rad = 3.14159265358979323846f/180.0f;
    const float radius = field_navigation_pivot.radius;
    field_pose_t local = *world_pose;
    const field_pose_t *pose = &local;
    float px=world_pose->x_mm-field_navigation_pivot.pivot_x;
    float py=world_pose->y_mm-field_navigation_pivot.pivot_y;
    local.x_mm=px*field_navigation_pivot.out_x+py*field_navigation_pivot.out_y;
    local.y_mm=px*field_navigation_pivot.in_x+py*field_navigation_pivot.in_y;
    float bx=cosf(world_pose->yaw_deg*rad)*field_navigation_pivot.motion_sign;
    float by=sinf(world_pose->yaw_deg*rad)*field_navigation_pivot.motion_sign;
    local.yaw_deg=atan2f(bx*field_navigation_pivot.in_x+by*field_navigation_pivot.in_y,
                         bx*field_navigation_pivot.out_x+by*field_navigation_pivot.out_y)/rad;
    local.yaw_rate_deg_s=world_pose->yaw_rate_deg_s*field_navigation_pivot.handedness;
    if (field_navigation_pivot.entry_rotation)
    {
        /* 平移轴与车头独立，避免将作业入口横移误当作切线圆角。 */
        float dx=world_pose->x_mm-field_navigation_pivot.entry_x;
        float dy=world_pose->y_mm-field_navigation_pivot.entry_y;
        float along=dx*field_navigation_pivot.in_x+dy*field_navigation_pivot.in_y;
        float cross=dx*field_navigation_pivot.out_x+dy*field_navigation_pivot.out_y;
        float length=field_navigation_pivot.entry_length;
        float progress=fminf(1.0f,fmaxf(0.0f,along/length));
        float remain=length-along;
        float blend=progress*progress*(3.0f-2.0f*progress);
        float derivative=6.0f*progress*(1.0f-progress);
        float target=field_navigation_pivot.entry_yaw+field_navigation_pivot.entry_sweep*blend;
        float yaw_error=FieldNavigation_NearestEquivalentYaw(target,world_pose->yaw_deg)-world_pose->yaw_deg;
        float final_error=FieldNavigation_NearestEquivalentYaw(field_navigation_target_yaw_deg,world_pose->yaw_deg)-world_pose->yaw_deg;
        /* 逐项保留触发原因，避免实体保护被误认为航向未收敛的无限等待；阈值及故障码不变。 */
        bool body_clear=FieldNavigation_QrBodyClear(world_pose);
        if (!body_clear || fabsf(cross)>FIELD_NAV_QR_PIVOT_HARD_ERROR_MM ||
            remain < -FIELD_NAV_ENTRY_ROTATE_EXIT_MM || along < -FIELD_NAV_QR_PIVOT_HARD_ERROR_MM ||
            fabsf(yaw_error)>FIELD_NAV_QR_PIVOT_HARD_YAW_DEG)
        {
            field_navigation_pivot.fault_reason=!body_clear ? "entry_body_keepout" :
                fabsf(cross)>FIELD_NAV_QR_PIVOT_HARD_ERROR_MM ? "entry_cross_track" :
                remain < -FIELD_NAV_ENTRY_ROTATE_EXIT_MM ? "entry_exit_overrun" :
                along < -FIELD_NAV_QR_PIVOT_HARD_ERROR_MM ? "entry_before_start" : "entry_yaw_track";
            FieldNavigation_SetFault(FIELD_NAV_FAULT_CORNER_TRACK);
            return;
        }
        float speed=fminf(FIELD_NAV_ENTRY_ROTATE_SPEED_MM_S,
            length*FIELD_NAV_QR_PIVOT_MAX_MRAD_S/(fabsf(field_navigation_pivot.entry_sweep)*rad*1000.0f*FIELD_NAV_ENTRY_ROTATE_PEAK_FACTOR));
        speed*=fmaxf(FIELD_NAV_ENTRY_ROTATE_MIN_SCALE,1.0f-fabsf(yaw_error)/FIELD_NAV_QR_PIVOT_HARD_YAW_DEG);
        if (remain<FIELD_NAV_ENTRY_ROTATE_SLOW_RANGE_MM) speed=fminf(speed,
            fmaxf(FIELD_NAV_ENTRY_ROTATE_MIN_MM_S,remain*FIELD_NAV_ENTRY_ROTATE_POSITION_KP));
        if (remain<=0.0f) speed=0.0f; /* 到名义终点后不再前推，允许有限残速收敛。 */
        float feed=remain>0.0f ? speed/length*field_navigation_pivot.entry_sweep*derivative*rad*1000.0f : 0.0f;
        float predicted=world_pose->yaw_deg+world_pose->yaw_rate_deg_s*FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000.0f;
        float ahead=target+feed/rad*FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000000.0f;
        float final_yaw=field_navigation_pivot.entry_yaw+field_navigation_pivot.entry_sweep;
        ahead=field_navigation_pivot.entry_sweep>0 ? fminf(ahead,final_yaw) : fmaxf(ahead,final_yaw);
        float err=FieldNavigation_NearestEquivalentYaw(ahead,predicted)-predicted;
        float desired=FieldNavigation_Clamp(feed+FIELD_NAV_YAW_FINAL_KP*err-
            FIELD_NAV_YAW_KD*(world_pose->yaw_rate_deg_s-feed/1000.0f/rad),FIELD_NAV_QR_PIVOT_MAX_MRAD_S);
        float step=FIELD_NAV_QR_PIVOT_ANG_ACCEL_MRAD_S2*FIELD_NAV_PERIOD_MS/1000.0f;
        float vw=field_navigation_pivot.omega*1000.0f+FieldNavigation_Clamp(desired-field_navigation_pivot.omega*1000.0f,step);
        float lateral=FieldNavigation_Clamp(-cross*FIELD_NAV_QR_PIVOT_TRACK_KP,FIELD_NAV_NEAR_TARGET_MAX_LINEAR_MM_S);
        float wx=speed*field_navigation_pivot.in_x+lateral*field_navigation_pivot.out_x;
        float wy=speed*field_navigation_pivot.in_y+lateral*field_navigation_pivot.out_y;
        float c=cosf(world_pose->yaw_deg*rad),s=sinf(world_pose->yaw_deg*rad);
        float vx=c*wx+s*wy,vy=-s*wx+c*wy;
        field_navigation_last_command_tick=HAL_GetTick();
        if (!Chassis_Vel_Move(vx,vy,vw))
        {
            field_navigation_command_fail_count++;
            FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
            return;
        }
        field_navigation_pivot.omega=vw/1000.0f;
        field_navigation_successful_command_count++;
        FieldNavigation_RecordTranslation(vx,vy);
#if FIELD_NAV_DIAGNOSTIC_LOG
        if ((uint32_t)(HAL_GetTick()-field_navigation_last_log_tick)>=FIELD_NAV_LOG_INTERVAL_MS)
        {
            field_navigation_last_log_tick=HAL_GetTick();
            printf("[NAV ENTRY VEL] seq=%lu tick=%lu progress=%.3f remain=%.1f cross=%.1f yaw=%.2f rate=%.2f vx=%.1f vy=%.1f vw=%.1f\r\n",
                (unsigned long)field_navigation_timing.sequence,(unsigned long)HAL_GetTick(),
                (double)progress,(double)remain,(double)cross,(double)world_pose->yaw_deg,
                (double)world_pose->yaw_rate_deg_s,(double)vx,(double)vy,(double)vw);
        }
#endif
        if (remain<=FIELD_NAV_POSITION_DEADBAND_MM && fabsf(cross)<=FIELD_NAV_QR_PIVOT_TRACK_ERROR_MM &&
            fabsf(final_error)<=FIELD_NAV_YAW_DEADBAND_DEG &&
            fabsf(world_pose->yaw_rate_deg_s)<=FIELD_NAV_QR_PIVOT_EXIT_RATE_DEG_S)
        {
            field_navigation_pivot.active=false;
            field_navigation_state=FIELD_NAV_DONE;
            FieldNavigation_RecordCompletion();
#if FIELD_NAV_TIMING_LOG
            printf("[NAV ENTRY] seq=%lu phase=handoff tick=%lu remain=%.1f cross=%.1f yaw=%.2f rate=%.2f\r\n",
                (unsigned long)field_navigation_timing.sequence,(unsigned long)HAL_GetTick(),
                (double)remain,(double)cross,(double)world_pose->yaw_deg,(double)world_pose->yaw_rate_deg_s);
#endif
        }
        return;
    }
    /* 只有曲率要求超过基础转速时才启用小半径预算；中心大半径仍沿用原上限。
     * 切向速度与角速度同步限幅；预转补偿响应，几何半径保持规划值。 */
    float yaw_limit=fmaxf(FIELD_NAV_QR_PIVOT_MAX_MRAD_S,
        fminf(FIELD_NAV_CORNER_SMALL_MAX_MRAD_S,FIELD_NAV_QR_PIVOT_ENTRY_MM_S/radius*1000.0f));
    float entry_speed=fminf(FIELD_NAV_QR_PIVOT_ENTRY_MM_S,radius*yaw_limit/1000.0f);
    float yaw = pose->yaw_deg*rad, c = cosf(yaw), s = sinf(yaw);
    float error_x, error_y, world_x, world_y, vw;
    float heading = 90.0f, path_heading = 90.0f, feedforward = 0.0f;
    float remaining_y = -pose->y_mm;
    /* 平移进入圆弧与车头建立角速度分别计算，预转范围由规划检查。 */
    float lead = fminf(FIELD_NAV_QR_PIVOT_ENTRY_LEAD_MM,
                      entry_speed*FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000.0f);
    /* 仅加强扫码后右下角前进入原料通道的准备；倒车及其他象限不变。 */
    bool raw_entry_corner = field_navigation_pivot.motion_sign > 0.0f &&
        field_navigation_pivot.in_x > 0.99f && field_navigation_pivot.out_y > 0.99f &&
        field_navigation_pivot.pivot_x > FIELD_NAV_QR_PIVOT_FIELD_SIZE_MM/2.0f &&
        field_navigation_pivot.pivot_y < FIELD_NAV_QR_PIVOT_FIELD_SIZE_MM/2.0f;
    float prepare_yaw_limit = raw_entry_corner ? FIELD_NAV_RAW_CORNER_PRESTEER_YAW_DEG :
        FIELD_NAV_CORNER_PRESTEER_YAW_DEG;
    float prepare = fminf(FIELD_NAV_CORNER_PRESTEER_MAX_MM, entry_speed *
        (FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000.0f +
         entry_speed/radius*1000.0f/(2.0f*FIELD_NAV_QR_PIVOT_ANG_ACCEL_MRAD_S2)));
    if (raw_entry_corner)
    {
        prepare = fminf(FIELD_NAV_RAW_CORNER_PRESTEER_MAX_MM,
            fmaxf(prepare,entry_speed*FIELD_NAV_RAW_CORNER_PRESTEER_MS/1000.0f));
    }
    float preparation = FieldNavigation_Clamp((prepare-remaining_y)/fmaxf(1.0f,prepare-lead),1.0f);
    preparation = fmaxf(0.0f, preparation);
    float prepare_ahead = fminf(prepare_yaw_limit,
        entry_speed/radius/rad*FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000.0f)*preparation;
    if (!isfinite(pose->x_mm) || !isfinite(pose->y_mm) || !FieldNavigation_QrBodyClear(world_pose))
    {
        field_navigation_pivot.fault_reason = "body_keepout";
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CORNER_TRACK);
        return;
    }
    /* 远端轻微横偏在规划覆盖的直线误差带内移动纠偏；圆弧入口仍要求原门槛。
     * 大偏差、航向失配或已经没有制动距离时，沿用停车纠偏和新反馈稳定确认。 */
    float approach_cross = -radius-pose->x_mm;
    float approach_yaw = FieldNavigation_NearestEquivalentYaw(
        field_navigation_pivot.approach_aligning ? 90.0f : 90.0f-prepare_ahead,
        pose->yaw_deg)-pose->yaw_deg;
    bool approach_heading_bad =
        (preparation <= 0.0f && fabsf(approach_yaw) > FIELD_NAV_CORNER_ALIGN_YAW_DEG) ||
        fabsf(FieldNavigation_NearestEquivalentYaw(90.0f,pose->yaw_deg)-pose->yaw_deg) >
            prepare_yaw_limit+FIELD_NAV_CORNER_ALIGN_YAW_DEG;
    if (!field_navigation_pivot.turning && !field_navigation_pivot.approach_aligning)
    {
        bool correcting = field_navigation_pivot.approach_correcting;
        if (fabsf(approach_cross) > FIELD_NAV_CORNER_ALIGN_ENTER_MM)
        {
            correcting = true;
        }
        else if (fabsf(approach_cross) <= FIELD_NAV_CORNER_ALIGN_EXIT_MM)
        {
            correcting = false;
        }
        bool moving_room = remaining_y > lead+FIELD_NAV_CORNER_CORRECT_RESERVE_MM;
        bool stop_correction = approach_heading_bad || (correcting &&
            (fabsf(approach_cross) > FIELD_NAV_CORNER_CORRECT_MAX_MM ||
             (!moving_room && fabsf(approach_cross) > FIELD_NAV_CORNER_ALIGN_ENTER_MM)));
        if (correcting && !moving_room && !stop_correction)
        {
            correcting = false; /* 入弯横偏已满足原门槛，不引入停车确认。 */
        }
        if (correcting != field_navigation_pivot.approach_correcting)
        {
            field_navigation_pivot.approach_correcting = correcting;
#if FIELD_NAV_TIMING_LOG
            printf("[NAV PIVOT] seq=%lu phase=%s tick=%lu cross=%.1f remaining=%.1f\r\n",
                (unsigned long)field_navigation_timing.sequence,
                correcting ? "correct" : "corrected", (unsigned long)HAL_GetTick(),
                (double)approach_cross, (double)remaining_y);
#endif
        }
        if (stop_correction)
        {
            field_navigation_pivot.approach_correcting = false;
            field_navigation_pivot.approach_aligning = true;
            field_navigation_pivot.approach_stable = false;
            field_navigation_pivot.approach_pose_tick = world_pose->update_tick;
            field_navigation_pivot.approach_speed = 0.0f;
            field_navigation_pivot.approach_ramp = true;
#if FIELD_NAV_TIMING_LOG
            printf("[NAV PIVOT] seq=%lu phase=align tick=%lu cross=%.1f yaw_err=%.2f\r\n",
                (unsigned long)field_navigation_timing.sequence, (unsigned long)HAL_GetTick(),
                (double)approach_cross, (double)approach_yaw);
#endif
        }
    }
    if (!field_navigation_pivot.turning && !field_navigation_pivot.approach_aligning && remaining_y <= lead)
    {
        field_navigation_pivot.turning = true;
#if FIELD_NAV_TIMING_LOG
        printf("[NAV PIVOT] seq=%lu phase=arc tick=%lu x=%.1f y=%.1f strategy=round\r\n",
               (unsigned long)field_navigation_timing.sequence, (unsigned long)HAL_GetTick(),
               (double)world_pose->x_mm, (double)world_pose->y_mm);
#endif
    }
    if (!field_navigation_pivot.turning)
    {
        error_x = -radius-pose->x_mm;
        error_y = remaining_y;
        if (fabsf(error_x)>FIELD_NAV_QR_PIVOT_HARD_ERROR_MM)
        {
            field_navigation_pivot.fault_reason = "approach_lost";
            FieldNavigation_SetFault(FIELD_NAV_FAULT_CORNER_TRACK);
            return;
        }
        world_x = FieldNavigation_Clamp(FIELD_NAV_QR_PIVOT_TRACK_KP*error_x, FIELD_NAV_NEAR_TARGET_MAX_LINEAR_MM_S);
        if (field_navigation_pivot.approach_aligning)
        {
            float align_yaw = FieldNavigation_NearestEquivalentYaw(90.0f,pose->yaw_deg)-pose->yaw_deg;
            bool aligned = fabsf(approach_cross) <= FIELD_NAV_CORNER_ALIGN_EXIT_MM &&
                fabsf(align_yaw) <= FIELD_NAV_CORNER_ALIGN_YAW_DEG &&
                fabsf(world_pose->yaw_rate_deg_s) <= FIELD_NAV_YAW_SETTLE_RATE_DEG_S &&
                isfinite(world_pose->dx_mm) && isfinite(world_pose->dy_mm) &&
                hypotf(world_pose->dx_mm, world_pose->dy_mm) <= FIELD_NAV_CORNER_ALIGN_DELTA_MM;
            if (!aligned)
            {
                field_navigation_pivot.approach_stable = false;
            }
            if (world_pose->update_tick != field_navigation_pivot.approach_pose_tick)
            {
                field_navigation_pivot.approach_pose_tick = world_pose->update_tick;
                if (aligned && !field_navigation_pivot.approach_stable)
                {
                    field_navigation_pivot.approach_stable = true;
                    field_navigation_pivot.approach_stable_tick = world_pose->update_tick;
                }
                else if (aligned && field_navigation_pivot.approach_stable &&
                    (uint32_t)(world_pose->update_tick-field_navigation_pivot.approach_stable_tick) >=
                        FIELD_NAV_CORNER_ALIGN_SETTLE_MS)
                {
                    field_navigation_pivot.approach_aligning = false;
#if FIELD_NAV_TIMING_LOG
                    printf("[NAV PIVOT] seq=%lu phase=aligned tick=%lu cross=%.1f yaw_err=%.2f\r\n",
                        (unsigned long)field_navigation_timing.sequence, (unsigned long)HAL_GetTick(),
                        (double)approach_cross, (double)approach_yaw);
#endif
                }
            }
            world_x = fabsf(approach_cross) <= FIELD_NAV_CORNER_ALIGN_EXIT_MM ? 0.0f :
                FieldNavigation_Clamp(FIELD_NAV_QR_PIVOT_TRACK_KP*error_x,
                    FIELD_NAV_CORNER_ALIGN_MAX_MM_S);
            world_y = 0.0f;
            field_navigation_pivot.approach_speed = 0.0f;
            field_navigation_pivot.approach_command_tick = HAL_GetTick();
        }
        else
        {
            /* 直线保速到确需制动的位置；120ms响应仍计入预算，18mm起转门槛独立保持。 */
            float decel=FIELD_NAV_CORNER_APPROACH_DECEL_MM_S2;
            float response=FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000.0f;
            float budget=fmaxf(0.0f,remaining_y-lead);
            world_y=fminf(FIELD_NAV_CORNER_APPROACH_MAX_MM_S,
                fmaxf(entry_speed,sqrtf(entry_speed*entry_speed+2.0f*decel*budget+
                    decel*decel*response*response)-decel*response));
            if (field_navigation_pivot.approach_correcting)
            {
                /* 留出横偏指数收敛时间、驱动/定位时延和随后的完整制动距离。
                 * 越接近切点且仍未收敛，前向速度连续降低；不绕过入弯到位条件。 */
                float correction_time = logf(fmaxf(1.0f,
                    fabsf(approach_cross)/FIELD_NAV_CORNER_ALIGN_EXIT_MM)) /
                    FIELD_NAV_QR_PIVOT_TRACK_KP + response +
                    (uint32_t)(HAL_GetTick()-world_pose->update_tick)/1000.0f;
                float correction_budget = fmaxf(0.0f,
                    remaining_y-lead-FIELD_NAV_CORNER_CORRECT_RESERVE_MM);
                float brake_time = decel*correction_time;
                world_y = fminf(world_y,
                    sqrtf(brake_time*brake_time+2.0f*decel*correction_budget)-brake_time);
                /* 仅限向上恢复，避免误差刚跨回阈值时速度突然跳高。 */
                field_navigation_pivot.approach_ramp = true;
            }
            heading = 90.0f-prepare_ahead;
            feedforward = preparation > 0.0f ?
                -prepare_yaw_limit*rad*1000.0f*entry_speed/fmaxf(1.0f,prepare-lead) : 0.0f;
            float prepared_yaw = pose->yaw_deg+pose->yaw_rate_deg_s*
                FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000.0f;
            feedforward *= fminf(1.0f,fmaxf(0.0f,
                (prepared_yaw-(90.0f-prepare_yaw_limit))/prepare_yaw_limit));
            if (field_navigation_pivot.approach_ramp)
            {
                float dt = fminf((uint32_t)(HAL_GetTick()-field_navigation_pivot.approach_command_tick)/1000.0f,
                    FIELD_NAV_POSE_MAX_AGE_MS/1000.0f);
                world_y = fminf(world_y, field_navigation_pivot.approach_speed+FIELD_NAV_ROUTE_ACCEL_MM_S2*dt);
                field_navigation_pivot.approach_speed = world_y;
                field_navigation_pivot.approach_command_tick = HAL_GetTick();
            }
            field_navigation_pivot.approach_speed = world_y;
            field_navigation_pivot.approach_command_tick = HAL_GetTick();
        }
    }
    else
    {
        float dx = pose->x_mm;
        float dy = pose->y_mm;
        float angle = fminf(3.14159265358979323846f/2.0f, fmaxf(0.0f, atan2f(dy,-dx)));
        float ca = cosf(angle), sa = sinf(angle);
        float reference_x = -radius*ca;
        float reference_y = radius*sa;
        if (!field_navigation_pivot.exiting && pose->x_mm >= 0.0f)
        {
            field_navigation_pivot.exiting = true;
#if FIELD_NAV_TIMING_LOG
            printf("[NAV PIVOT] seq=%lu phase=exit tick=%lu yaw=%.2f\r\n",
                   (unsigned long)field_navigation_timing.sequence,(unsigned long)HAL_GetTick(),(double)world_pose->yaw_deg);
#endif
        }
        if (field_navigation_pivot.exiting) reference_x = pose->x_mm;
        error_x = reference_x-pose->x_mm;
        error_y = reference_y-pose->y_mm;
        float track = hypotf(error_x,error_y);
        if (track>FIELD_NAV_QR_PIVOT_HARD_ERROR_MM ||
            pose->x_mm>FIELD_NAV_QR_PIVOT_EXIT_LIMIT_MM)
        {
            field_navigation_pivot.fault_reason = "path_lost_or_exit";
            FieldNavigation_SetFault(FIELD_NAV_FAULT_CORNER_TRACK);
            return;
        }
        /* 普通偏差只降速纠回；实体越界由上方矩形保护决定，避免25mm短暂残差终止路线。 */
        float excess = fmaxf(0.0f,track-FIELD_NAV_QR_PIVOT_TRACK_ERROR_MM);
        float scale = fmaxf(FIELD_NAV_QR_PIVOT_MIN_SPEED_SCALE, 1.0f-
            (1.0f-FIELD_NAV_QR_PIVOT_MIN_SPEED_SCALE)*excess/
            (FIELD_NAV_QR_PIVOT_HARD_ERROR_MM-FIELD_NAV_QR_PIVOT_TRACK_ERROR_MM));
        /* 出口按反馈收敛程度恢复速度，避免提高弯速后把滞后全推成更长的出弯纠偏。 */
        float ready=fminf(1.0f,fmaxf(fabsf(pose->yaw_deg)/FIELD_NAV_QR_PIVOT_EXIT_YAW_DEG,
            fmaxf(fabsf(pose->yaw_rate_deg_s)/FIELD_NAV_QR_PIVOT_EXIT_RATE_DEG_S,
                  fabsf(error_y)/FIELD_NAV_QR_PIVOT_TRACK_ERROR_MM))-1.0f);
        ready=fmaxf(0.0f,ready);
        float exit_speed=FIELD_NAV_QR_PIVOT_EXIT_MM_S-
            (FIELD_NAV_QR_PIVOT_EXIT_MM_S-FIELD_NAV_CORNER_EXIT_MIN_MM_S)*ready;
        heading = 90.0f-angle/rad;
        path_heading = heading;
        /* 实车出现平移先到、车头滞后；在45度硬保护前逐步减小路径推进，
         * 保留航向反馈和横偏纠正，让车头先追上切线，不能靠放宽实体保护通行。 */
        float yaw_lag=fabsf(FieldNavigation_NearestEquivalentYaw(path_heading,pose->yaw_deg)-pose->yaw_deg);
        float yaw_scale=fmaxf(FIELD_NAV_CORNER_YAW_MIN_SCALE,1.0f-
            (1.0f-FIELD_NAV_CORNER_YAW_MIN_SCALE)*fmaxf(0.0f,yaw_lag-FIELD_NAV_CORNER_YAW_SLOW_DEG)/
            (FIELD_NAV_QR_PIVOT_HARD_YAW_DEG-FIELD_NAV_CORNER_YAW_SLOW_DEG));
        float speed = (field_navigation_pivot.exiting ? exit_speed : entry_speed)*fminf(scale,yaw_scale);
        world_x = speed*sa+FieldNavigation_Clamp(FIELD_NAV_QR_PIVOT_TRACK_KP*error_x,FIELD_NAV_NEAR_TARGET_MAX_LINEAR_MM_S);
        world_y = speed*ca+FieldNavigation_Clamp(FIELD_NAV_QR_PIVOT_TRACK_KP*error_y,FIELD_NAV_NEAR_TARGET_MAX_LINEAR_MM_S);
        /* 角速度与平移同时请求，短时旋转反馈滞后不撤掉平移；航向闭环吸收两轴响应差。 */
        float fade = fminf(1.0f,heading/FIELD_NAV_QR_PIVOT_EXIT_BLEND_DEG);
        feedforward = field_navigation_pivot.exiting ? 0.0f : -speed/radius*1000.0f*fade;
        float ahead = fminf(FIELD_NAV_QR_PIVOT_YAW_ENVELOPE_DEG,
                           speed/radius/rad*FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000.0f);
        heading = fmaxf(0.0f,heading-ahead*fade);
    }
    /* 用反馈转速预估响应期间继续转过的角度，弯末提前制动；参考和反馈使用同一前瞻时间。 */
    float predicted_yaw = pose->yaw_deg+pose->yaw_rate_deg_s*FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000.0f;
    float error_yaw = FieldNavigation_NearestEquivalentYaw(heading,predicted_yaw)-predicted_yaw;
    if (fabsf(FieldNavigation_NearestEquivalentYaw(path_heading,pose->yaw_deg)-pose->yaw_deg)>
        FIELD_NAV_QR_PIVOT_HARD_YAW_DEG)
    {
        field_navigation_pivot.fault_reason = "path_heading";
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CORNER_TRACK);
        return;
    }
    float desired = FieldNavigation_Clamp(feedforward+FIELD_NAV_YAW_FINAL_KP*error_yaw
        -FIELD_NAV_YAW_KD*(pose->yaw_rate_deg_s-feedforward/1000.0f/rad),yaw_limit);
    float step = FIELD_NAV_QR_PIVOT_ANG_ACCEL_MRAD_S2*FIELD_NAV_PERIOD_MS/1000.0f;
    vw = field_navigation_pivot.omega*1000.0f+FieldNavigation_Clamp(desired-field_navigation_pivot.omega*1000.0f,step);
    float vx = c*world_x+s*world_y, vy = -s*world_x+c*world_y;
    vx *= field_navigation_pivot.motion_sign;
    vy *= field_navigation_pivot.motion_sign*field_navigation_pivot.handedness;
    float world_vw=vw*field_navigation_pivot.handedness;
    field_navigation_last_command_tick = HAL_GetTick();
    if (!Chassis_Vel_Move(vx,vy,world_vw))
    {
        field_navigation_command_fail_count++;
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
        return;
    }
    field_navigation_pivot.omega = vw/1000.0f;
    field_navigation_successful_command_count++;
    FieldNavigation_RecordTranslation(vx,vy);
#if FIELD_NAV_DIAGNOSTIC_LOG
    if ((uint32_t)(HAL_GetTick()-field_navigation_last_log_tick)>=FIELD_NAV_LOG_INTERVAL_MS)
    {
        field_navigation_last_log_tick=HAL_GetTick();
        printf("[NAV PIVOT VEL] seq=%lu tick=%lu phase=%u xy=(%.1f,%.1f) yaw=%.2f rate=%.2f vx=%.1f vy=%.1f vw=%.1f strategy=round\r\n",
               (unsigned long)field_navigation_timing.sequence,(unsigned long)HAL_GetTick(),
               field_navigation_pivot.exiting?2U:field_navigation_pivot.turning?1U:field_navigation_pivot.approach_aligning?3U:0U,
               (double)error_x,(double)error_y,(double)world_pose->yaw_deg,(double)world_pose->yaw_rate_deg_s,
               (double)vx,(double)vy,(double)world_vw);
    }
#endif
    if (field_navigation_pivot.exiting &&
        fabsf(FieldNavigation_NearestEquivalentYaw(0.0f,pose->yaw_deg)-pose->yaw_deg)<=FIELD_NAV_QR_PIVOT_EXIT_YAW_DEG &&
        fabsf(pose->yaw_rate_deg_s)<=FIELD_NAV_QR_PIVOT_EXIT_RATE_DEG_S &&
        fabsf(pose->y_mm-radius)<=FIELD_NAV_QR_PIVOT_TRACK_ERROR_MM)
    {
        field_navigation_pivot.active=false;
        field_navigation_pivot.handoff_ready=true;
        field_navigation_profile_speed=hypotf(vx,vy);
        field_navigation_profile_tick=HAL_GetTick();
        field_navigation_profile_dx=field_navigation_pivot.out_x;
        field_navigation_profile_dy=field_navigation_pivot.out_y;
        field_navigation_profile_yaw=field_navigation_target_yaw_deg;
        field_navigation_state=FIELD_NAV_DONE;
        FieldNavigation_RecordCompletion();
#if FIELD_NAV_TIMING_LOG
        printf("[NAV PIVOT] seq=%lu phase=handoff tick=%lu x=%.1f y=%.1f yaw=%.2f rate=%.2f strategy=round\r\n",
               (unsigned long)field_navigation_timing.sequence,(unsigned long)HAL_GetTick(),
               (double)world_pose->x_mm,(double)world_pose->y_mm,(double)world_pose->yaw_deg,(double)world_pose->yaw_rate_deg_s);
#endif
    }
}

bool FieldNavigation_SetQrPivotTarget(float exit_x_mm, float exit_y_mm,
                                      float yaw_deg, uint32_t timeout_ms)
{
    /* 保留主机夹具和旧公开入口的稳定N到E行为；路线v4使用下方通用接口。 */
    if (!isfinite(yaw_deg) || fabsf(yaw_deg)>0.01f)
    {
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CORNER_TRACK);
        return false;
    }
    return FieldNavigation_SetCornerTarget(exit_x_mm,exit_y_mm,yaw_deg,
        FIELD_NAV_QR_PIVOT_RADIUS_MM,-90.0f,false,timeout_ms);
}

bool FieldNavigation_SetCornerTarget(float exit_x_mm, float exit_y_mm, float yaw_deg,
                                      float radius_mm, float sweep_deg, bool reverse,
                                      uint32_t timeout_ms)
{
    field_pose_t pose;
    float previous_vx=field_navigation_dock_feedback.vx_mm_s;
    float previous_vy=field_navigation_dock_feedback.vy_mm_s;
    bool velocity_fresh=(uint32_t)(HAL_GetTick()-field_navigation_dock_feedback.pose_tick)<=FIELD_NAV_POSE_MAX_AGE_MS;
    if (!FIELD_NAV_QR_PIVOT_ENABLE || !Localization_Get_Pose(&pose) ||
        !isfinite(yaw_deg) || !isfinite(radius_mm) || !isfinite(sweep_deg) ||
        radius_mm<FIELD_NAV_CORNER_MIN_RADIUS_MM || radius_mm>FIELD_NAV_CORNER_MAX_RADIUS_MM ||
        fabsf(fabsf(sweep_deg)-90.0f)>0.01f ||
        fabsf(FieldNavigation_NearestEquivalentYaw(yaw_deg-sweep_deg,pose.yaw_deg)-pose.yaw_deg)>
            FIELD_NAV_TRANSLATION_FULL_YAW_DEG)
    {
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CORNER_TRACK);
        return false;
    }
    if (!FieldNavigation_SetAbsoluteTargetWithYawTolerance(exit_x_mm,exit_y_mm,yaw_deg,
            timeout_ms,(uint16_t)FIELD_NAV_QR_PIVOT_TRACK_ERROR_MM,false,
            FIELD_NAV_QR_PIVOT_EXIT_YAW_DEG)) return false;
    memset(&field_navigation_pivot,0,sizeof(field_navigation_pivot));
    float rad=3.14159265358979323846f/180.0f;
    float offset=reverse ? 180.0f : 0.0f;
    field_navigation_pivot.in_x=cosf((yaw_deg-sweep_deg+offset)*rad);
    field_navigation_pivot.in_y=sinf((yaw_deg-sweep_deg+offset)*rad);
    field_navigation_pivot.out_x=cosf((yaw_deg+offset)*rad);
    field_navigation_pivot.out_y=sinf((yaw_deg+offset)*rad);
    field_navigation_pivot.pivot_x=exit_x_mm-radius_mm*field_navigation_pivot.in_x;
    field_navigation_pivot.pivot_y=exit_y_mm-radius_mm*field_navigation_pivot.in_y;
    field_navigation_pivot.entry_x=field_navigation_pivot.pivot_x-radius_mm*field_navigation_pivot.out_x;
    field_navigation_pivot.entry_y=field_navigation_pivot.pivot_y-radius_mm*field_navigation_pivot.out_y;
    field_navigation_pivot.radius=radius_mm;
    field_navigation_pivot.motion_sign=reverse ? -1.0f : 1.0f;
    field_navigation_pivot.handedness=sweep_deg<0.0f ? 1.0f : -1.0f;
    field_navigation_pivot.active=true;
    field_navigation_pivot.approach_speed=velocity_fresh ? fmaxf(0.0f,
        previous_vx*field_navigation_pivot.in_x+previous_vy*field_navigation_pivot.in_y) : 0.0f;
    field_navigation_pivot.approach_command_tick=HAL_GetTick();
    FieldNavigation_LogTarget("pivot_br");
#if FIELD_NAV_TIMING_LOG
    printf("[NAV PIVOT] seq=%lu phase=approach tick=%lu entry=(%.1f,%.1f) pivot=(%.1f,%.1f) radius=%.0f sweep=%.0f reverse=%u\r\n",
           (unsigned long)field_navigation_timing.sequence,(unsigned long)HAL_GetTick(),
           (double)field_navigation_pivot.entry_x,(double)field_navigation_pivot.entry_y,
           (double)field_navigation_pivot.pivot_x,(double)field_navigation_pivot.pivot_y,
           (double)radius_mm,(double)sweep_deg,reverse ? 1U : 0U);
#endif
    return true;
}

bool FieldNavigation_SetEntryRotationTarget(float start_x_mm,float start_y_mm,
    float end_x_mm,float end_y_mm,float exit_yaw_deg,float sweep_deg,uint32_t timeout_ms)
{
    field_pose_t pose;
    float dx=end_x_mm-start_x_mm,dy=end_y_mm-start_y_mm,length=hypotf(dx,dy);
    if (!Localization_Get_Pose(&pose) || !isfinite(length) || !isfinite(sweep_deg) ||
        !isfinite(exit_yaw_deg) || length<FIELD_NAV_ENTRY_ROTATE_MIN_LENGTH_MM ||
        length>FIELD_NAV_ENTRY_ROTATE_MAX_LENGTH_MM || fabsf(fabsf(sweep_deg)-90.0f)>0.01f ||
        fabsf(FieldNavigation_NearestEquivalentYaw(exit_yaw_deg-sweep_deg,pose.yaw_deg)-pose.yaw_deg)>
            FIELD_NAV_TRANSLATION_FULL_YAW_DEG)
    {
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CORNER_TRACK);
        return false;
    }
    if (!FieldNavigation_SetAbsoluteTargetWithYawTolerance(end_x_mm,end_y_mm,exit_yaw_deg,
        timeout_ms,(uint16_t)FIELD_NAV_QR_PIVOT_TRACK_ERROR_MM,false,FIELD_NAV_YAW_DEADBAND_DEG)) return false;
    memset(&field_navigation_pivot,0,sizeof(field_navigation_pivot));
    field_navigation_pivot.active=true;
    field_navigation_pivot.entry_rotation=true;
    field_navigation_pivot.entry_x=start_x_mm;
    field_navigation_pivot.entry_y=start_y_mm;
    field_navigation_pivot.entry_length=length;
    field_navigation_pivot.entry_sweep=sweep_deg;
    field_navigation_pivot.entry_yaw=exit_yaw_deg-sweep_deg;
    field_navigation_pivot.in_x=dx/length;
    field_navigation_pivot.in_y=dy/length;
    field_navigation_pivot.out_x=-dy/length;
    field_navigation_pivot.out_y=dx/length;
#if FIELD_NAV_TIMING_LOG
    printf("[NAV ENTRY] seq=%lu phase=move tick=%lu start=(%.1f,%.1f) end=(%.1f,%.1f) sweep=%.0f\r\n",
        (unsigned long)field_navigation_timing.sequence,(unsigned long)HAL_GetTick(),
        (double)start_x_mm,(double)start_y_mm,(double)end_x_mm,(double)end_y_mm,(double)sweep_deg);
#endif
    return true;
}

bool FieldNavigation_Init(void)
{
    memset(&field_navigation_pivot, 0, sizeof(field_navigation_pivot));
    memset(&field_navigation_dock_feedback, 0, sizeof(field_navigation_dock_feedback));
    FieldTrajectoryTracker_Init();
    field_navigation_state = FIELD_NAV_IDLE;
    field_navigation_target_x_mm = 0.0f;
    field_navigation_target_y_mm = 0.0f;
    field_navigation_target_yaw_deg = 0.0f;
    field_navigation_yaw_tolerance_deg = FIELD_NAV_YAW_DEADBAND_DEG;
    field_navigation_deadline_tick = 0U;
    field_navigation_last_update_tick = HAL_GetTick();
    field_navigation_fault = FIELD_NAV_FAULT_NONE;
    field_navigation_process_count = 0U;
    field_navigation_successful_command_count = 0U;
    field_navigation_command_fail_count = 0U;
    field_navigation_pose_invalid_count = 0U;
    field_navigation_pose_invalid_streak = 0U;
    field_navigation_settle_count = 0U;
    field_navigation_last_settle_pose_tick = HAL_GetTick();
    field_navigation_last_log_tick = HAL_GetTick();
    field_navigation_last_command_tick = 0U;
    field_navigation_last_pose_valid = 0U;
    field_navigation_fault_snapshot_valid = 0U;
    field_navigation_fault_tick = 0U;
    memset(&field_navigation_fault_localization, 0,
           sizeof(field_navigation_fault_localization));
    field_navigation_acceptance_mm = FIELD_NAV_POSITION_DEADBAND_MM;
    field_navigation_stop_at_target = true;
    field_navigation_point_test_active = false;
    field_navigation_turn_position_mode = false;
    field_navigation_turn_xy_aligned = false;
    field_navigation_turn_command_sent = false;
    field_navigation_turn_trim_settle_count = 0U;
    field_navigation_turn_ready_tick = 0U;
    field_navigation_turn_send_retry_count = 0U;
    field_navigation_square_test_active = false;
    field_navigation_square_group = 0U;
    field_navigation_square_segment = 0U;
    field_navigation_square_completed = 0U;
    field_navigation_square_origin_x_mm = 0.0f;
    field_navigation_square_origin_y_mm = 0.0f;
    field_navigation_square_heading_deg = 0.0f;
    memset(&field_navigation_timing, 0, sizeof(field_navigation_timing));
    field_navigation_turn_gap_pending = false;
    field_navigation_pivot.handoff_ready = false;
    field_navigation_route_profile = false;
    field_navigation_stop_profile = false;
    field_navigation_route_target = false;
    field_navigation_turn_approach = false;
    field_navigation_corner_merge = false;
    field_navigation_profile_speed = 0.0f;
    field_navigation_turn_stop_sent = false;
    return true;
}

bool FieldNavigation_SetRelativeTarget(float dx_mm,
                                       float dy_mm,
                                       float dyaw_deg,
                                       uint32_t timeout_ms)
{
    field_pose_t pose;
    field_navigation_pivot.active = false;

    if (!isfinite(dx_mm) || !isfinite(dy_mm) || !isfinite(dyaw_deg) ||
        (fabsf(dx_mm) > 10000.0f) || (fabsf(dy_mm) > 10000.0f) ||
        (fabsf(dyaw_deg) > 720.0f) || !Localization_Get_Pose(&pose))
    {
        field_navigation_fault = FIELD_NAV_FAULT_POSE_INVALID;
        FieldNavigation_SetFault(field_navigation_fault);
        return false;
    }

    FieldNavigation_BeginTiming();
    field_navigation_pivot.handoff_ready = false;
    field_navigation_route_profile = false;
    field_navigation_stop_profile = false;
    field_navigation_route_target = false;
    field_navigation_turn_approach = false;
    field_navigation_corner_merge = false;
    field_navigation_profile_speed = 0.0f;
    field_navigation_target_x_mm = pose.x_mm + dx_mm;
    field_navigation_target_y_mm = pose.y_mm + dy_mm;
    field_navigation_target_yaw_deg = pose.yaw_deg + dyaw_deg;
    field_navigation_turn_position_mode = false;
    field_navigation_turn_xy_aligned = false;
    field_navigation_turn_command_sent = false;
    field_navigation_turn_trim_settle_count = 0U;
    field_navigation_turn_ready_tick = 0U;
    field_navigation_turn_send_retry_count = 0U;
    field_navigation_yaw_tolerance_deg = FIELD_NAV_YAW_DEADBAND_DEG;
    field_navigation_acceptance_mm = FIELD_NAV_POSITION_DEADBAND_MM;
    field_navigation_stop_at_target = true;
    field_navigation_point_test_active = false;
    field_navigation_process_count = 0U;
    field_navigation_successful_command_count = 0U;
    field_navigation_command_fail_count = 0U;
    field_navigation_pose_invalid_count = 0U;
    field_navigation_pose_invalid_streak = 0U;
    field_navigation_settle_count = 0U;
    field_navigation_last_settle_pose_tick = HAL_GetTick();
    field_navigation_last_log_tick = HAL_GetTick();
    field_navigation_last_command_tick = 0U;
    field_navigation_deadline_tick = HAL_GetTick() +
        ((timeout_ms == 0U) ? FIELD_NAV_DEFAULT_TIMEOUT_MS : timeout_ms);
    field_navigation_last_update_tick = HAL_GetTick();
    field_navigation_fault = FIELD_NAV_FAULT_NONE;
    field_navigation_last_pose_valid = 1U;
    field_navigation_fault_snapshot_valid = 0U;
    field_navigation_state = FIELD_NAV_ACTIVE;
#if FIELD_NAV_DIAGNOSTIC_LOG
    printf("[NAV N] tick=%lu dx=%.1f dy=%.1f dyaw=%.1f pose_yaw=%.2f target_yaw=%.2f\r\n",
           (unsigned long)HAL_GetTick(),
           (double)dx_mm, (double)dy_mm, (double)dyaw_deg,
           (double)pose.yaw_deg, (double)field_navigation_target_yaw_deg);
#endif
    return true;
}

bool FieldNavigation_SetAbsoluteTarget(float x_mm,
                                       float y_mm,
                                       float yaw_deg,
                                       uint32_t timeout_ms)
{
    field_pose_t pose;

    if (!isfinite(x_mm) || !isfinite(y_mm) || !isfinite(yaw_deg) ||
        (fabsf(x_mm) > 100000.0f) || (fabsf(y_mm) > 100000.0f) ||
        (fabsf(yaw_deg) > 720.0f) || !Localization_Get_Pose(&pose))
    {
        field_navigation_fault = FIELD_NAV_FAULT_POSE_INVALID;
        FieldNavigation_SetFault(field_navigation_fault);
        return false;
    }

    return FieldNavigation_SetAbsoluteTargetEx(x_mm, y_mm, yaw_deg,
                                               timeout_ms,
                                               FIELD_NAV_POSITION_DEADBAND_MM,
                                               true);
}

bool FieldNavigation_SetPointTestTarget(float x_mm,
                                        float y_mm,
                                        float yaw_deg,
                                        uint32_t timeout_ms)
{
    /* Reuse normal validation/state setup, then enable only the test profile. */
    field_navigation_point_test_active = false;
    if (!FieldNavigation_SetAbsoluteTarget(x_mm, y_mm, yaw_deg, timeout_ms))
    {
        return false;
    }
    field_navigation_point_test_active = true;
    return true;
}

bool FieldNavigation_SetAbsoluteTargetEx(float x_mm,
                                         float y_mm,
                                         float yaw_deg,
                                         uint32_t timeout_ms,
                                         uint16_t acceptance_mm,
                                         bool stop_at_target)
{
    return FieldNavigation_SetAbsoluteTargetWithYawTolerance(
        x_mm, y_mm, yaw_deg, timeout_ms, acceptance_mm, stop_at_target,
        FIELD_NAV_YAW_DEADBAND_DEG);
}

bool FieldNavigation_SetAbsoluteTargetWithYawTolerance(float x_mm,
                                                       float y_mm,
                                                       float yaw_deg,
                                                       uint32_t timeout_ms,
                                                       uint16_t acceptance_mm,
                                                       bool stop_at_target,
                                                       float yaw_tolerance_deg)
{
    field_pose_t pose;
    field_navigation_pivot.active = false;

    if (!isfinite(x_mm) || !isfinite(y_mm) || !isfinite(yaw_deg) ||
        !isfinite(yaw_tolerance_deg) || yaw_tolerance_deg <= 0.0f ||
        yaw_tolerance_deg > 180.0f ||
        (fabsf(x_mm) > 100000.0f) || (fabsf(y_mm) > 100000.0f) ||
        (fabsf(yaw_deg) > 720.0f) || !Localization_Get_Pose(&pose))
    {
        field_navigation_fault = FIELD_NAV_FAULT_POSE_INVALID;
        FieldNavigation_SetFault(field_navigation_fault);
        return false;
    }

    FieldNavigation_BeginTiming();
    field_navigation_pivot.handoff_ready = false;
    field_navigation_route_profile = false;
    field_navigation_stop_profile = false;
    field_navigation_route_target = false;
    field_navigation_turn_approach = false;
    field_navigation_corner_merge = false;
    field_navigation_profile_speed = 0.0f;
    field_navigation_dock_feedback.x_mm = pose.x_mm;
    field_navigation_dock_feedback.y_mm = pose.y_mm;
    field_navigation_dock_feedback.vx_mm_s = 0.0f;
    field_navigation_dock_feedback.vy_mm_s = 0.0f;
    field_navigation_dock_feedback.pose_tick = pose.update_tick;
    field_navigation_target_x_mm = x_mm;
    field_navigation_target_y_mm = y_mm;
    /* G uses the nearest equivalent accumulated yaw. Use N for an intentional
     * multi-turn rotation such as N,0,0,360. */
    field_navigation_target_yaw_deg =
        FieldNavigation_NearestEquivalentYaw(yaw_deg, pose.yaw_deg);
    field_navigation_yaw_tolerance_deg = yaw_tolerance_deg;
    field_navigation_acceptance_mm = acceptance_mm == 0U ?
        FIELD_NAV_POSITION_DEADBAND_MM : acceptance_mm;
    field_navigation_stop_at_target = stop_at_target;
    field_navigation_point_test_active = false;
    field_navigation_turn_position_mode = false;
    field_navigation_turn_command_sent = false;
    field_navigation_turn_trim_settle_count = 0U;
    field_navigation_turn_ready_tick = 0U;
    field_navigation_turn_send_retry_count = 0U;
    field_navigation_process_count = 0U;
    field_navigation_successful_command_count = 0U;
    field_navigation_command_fail_count = 0U;
    field_navigation_pose_invalid_count = 0U;
    field_navigation_pose_invalid_streak = 0U;
    field_navigation_settle_count = 0U;
    field_navigation_last_settle_pose_tick = HAL_GetTick();
    field_navigation_last_log_tick = HAL_GetTick();
    field_navigation_last_command_tick = 0U;
    field_navigation_deadline_tick = HAL_GetTick() +
        ((timeout_ms == 0U) ? FIELD_NAV_DEFAULT_TIMEOUT_MS : timeout_ms);
    field_navigation_last_update_tick = HAL_GetTick();
    field_navigation_fault = FIELD_NAV_FAULT_NONE;
    field_navigation_last_pose_valid = 1U;
    field_navigation_fault_snapshot_valid = 0U;
    field_navigation_state = FIELD_NAV_ACTIVE;
#if FIELD_NAV_DIAGNOSTIC_LOG
    printf("[NAV ABS] start x=%.1f y=%.1f current_yaw=%.2f target_yaw=%.2f err=%.2f deadline=%lu\r\n",
           (double)x_mm, (double)y_mm, (double)pose.yaw_deg,
           (double)field_navigation_target_yaw_deg,
           (double)(field_navigation_target_yaw_deg - pose.yaw_deg),
           (unsigned long)field_navigation_deadline_tick);
#endif
    return true;
}

bool FieldNavigation_SetRouteTarget(float x_mm, float y_mm, float yaw_deg,
                                    uint32_t timeout_ms, uint16_t acceptance_mm,
                                    bool stop_at_target, float yaw_tolerance_deg,
                                    float continuation_mm)
{
    const FieldNavigationRouteProfile_t profile = {
        .continuation_mm = continuation_mm,
    };
    return FieldNavigation_SetRouteTargetWithProfile(x_mm, y_mm, yaw_deg,
        timeout_ms, acceptance_mm, stop_at_target, yaw_tolerance_deg, &profile);
}

bool FieldNavigation_SetRouteTargetWithProfile(
    float x_mm, float y_mm, float yaw_deg, uint32_t timeout_ms,
    uint16_t acceptance_mm, bool stop_at_target, float yaw_tolerance_deg,
    const FieldNavigationRouteProfile_t *profile)
{
    field_pose_t pose;
    float previous_speed = field_navigation_profile_speed;
    uint32_t previous_tick = field_navigation_profile_tick;
    bool corner_handoff = field_navigation_pivot.handoff_ready;
    bool keep_speed = field_navigation_state == FIELD_NAV_DONE &&
        (corner_handoff || (field_navigation_route_target &&
         !field_navigation_stop_at_target &&
         (field_navigation_continuation_mm > 0.0f || field_navigation_entry_speed > 0.0f))) &&
        (uint32_t)(HAL_GetTick()-previous_tick) <= FIELD_NAV_POSE_MAX_AGE_MS;
    float dx, dy, length, error_x, error_y, corridor_mm;
    uint16_t effective_acceptance = acceptance_mm == 0U ?
        (uint16_t)FIELD_NAV_POSITION_DEADBAND_MM : acceptance_mm;
    if (profile == NULL || !isfinite(profile->continuation_mm) ||
        !isfinite(profile->direction_x) || !isfinite(profile->direction_y) ||
        !isfinite(profile->entry_speed_mm_s) || profile->entry_speed_mm_s < 0.0f ||
        (profile->corner_merge && (stop_at_target || profile->entry_speed_mm_s <= 0.0f)) ||
        profile->continuation_mm < 0.0f ||
        (stop_at_target && profile->continuation_mm > 0.0f) ||
        (profile->turn_approach && (stop_at_target || profile->continuation_mm > 0.0f)) ||
        !Localization_Get_Pose(&pose))
    {
        FieldNavigation_SetFault(FIELD_NAV_FAULT_POSE_INVALID);
        return false;
    }
    error_x = x_mm - pose.x_mm;
    error_y = y_mm - pose.y_mm;
    dx = profile->direction_x;
    dy = profile->direction_y;
    length = hypotf(dx, dy);
    if (length <= 0.001f)
    {
        dx = error_x;
        dy = error_y;
        length = hypotf(dx, dy);
    }
    if (!isfinite(length))
    {
        FieldNavigation_SetFault(FIELD_NAV_FAULT_POSE_INVALID);
        return false;
    }
    if (length > 0.001f)
    {
        dx /= length;
        dy /= length;
    }
    /* 所有正式路线（含旧JSON）的横移必须停车，禁止以PASS_THROUGH连续
     * 接入后续直线；按名义方向判定，前进过程的小横偏纠正不受影响。 */
    float route_yaw_rad=yaw_deg*3.14159265f/180.0f;
    bool lateral=fabsf(-sinf(route_yaw_rad)*dx+cosf(route_yaw_rad)*dy)>=FIELD_NAV_ROUTE_LATERAL_RATIO;
    if (lateral)
    {
        stop_at_target=true;
        keep_speed=false;
        if (effective_acceptance>FIELD_NAV_ROUTE_LATERAL_ACCEPTANCE_MM)
            effective_acceptance=FIELD_NAV_ROUTE_LATERAL_ACCEPTANCE_MM;
        acceptance_mm=effective_acceptance;
    }
    corridor_mm = fminf(FIELD_NAV_ROUTE_CROSS_TRACK_MM, (float)effective_acceptance);
    if (corner_handoff) corridor_mm = FIELD_NAV_ROUTE_CROSS_TRACK_MM;
    /* 圆角出口到合流点可能有小角度斜接；它已由规划检查完整扫掠。
     * 仅这一显式交接使用合流角门槛，普通折线仍保持严格直线判定。 */
    float join_angle = corner_handoff || field_navigation_corner_merge ?
        FIELD_NAV_CORNER_MERGE_ANGLE_DEG : FIELD_NAV_ROUTE_JOIN_ANGLE_DEG;
    keep_speed = keep_speed && length > 0.001f &&
        dx * field_navigation_profile_dx + dy * field_navigation_profile_dy >=
            cosf(join_angle * 3.14159265f / 180.0f) &&
        fabsf(error_x * dy - error_y * dx) <= corridor_mm &&
        error_x * dx + error_y * dy >= 0.0f &&
        fabsf(FieldNavigation_NearestEquivalentYaw(yaw_deg,
                  field_navigation_profile_yaw) - field_navigation_profile_yaw) <=
            FIELD_NAV_ROUTE_JOIN_YAW_DEG;
    if (!FieldNavigation_SetAbsoluteTargetWithYawTolerance(
            x_mm, y_mm, yaw_deg, timeout_ms, acceptance_mm, stop_at_target,
            yaw_tolerance_deg)) return false;
    field_navigation_route_profile = FIELD_NAV_ROUTE_PROFILE_ENABLE != 0U ||
        (stop_at_target && profile->stop_profile);
    field_navigation_route_target = true;
    field_navigation_stop_profile = stop_at_target && profile->stop_profile;
    field_navigation_dock_feedback.x_mm = pose.x_mm;
    field_navigation_dock_feedback.y_mm = pose.y_mm;
    field_navigation_dock_feedback.vx_mm_s = 0.0f;
    field_navigation_dock_feedback.vy_mm_s = 0.0f;
    field_navigation_dock_feedback.pose_tick = pose.update_tick;
    field_navigation_turn_approach = !lateral && profile->turn_approach;
    field_navigation_corner_merge = !lateral && profile->corner_merge;
    field_navigation_entry_speed = lateral ? 0.0f : profile->entry_speed_mm_s;
    field_navigation_continuation_mm = lateral ? 0.0f : profile->continuation_mm;
    field_navigation_timing.continuation_mm = field_navigation_continuation_mm;
    field_navigation_profile_dx = dx;
    field_navigation_profile_dy = dy;
    field_navigation_profile_yaw = yaw_deg;
    field_navigation_profile_speed = keep_speed ? previous_speed : 0.0f;
    field_navigation_profile_tick = keep_speed ? previous_tick : HAL_GetTick();
    field_navigation_lateral_settle_tick = 0U;
    FieldNavigation_LogTarget("route");
#if FIELD_NAV_TIMING_LOG
    printf("[NAV PROFILE] seq=%lu dir=(%.3f,%.3f) acceptance=%u turn_approach=%u control=%s entry=%.1f keep=%u\r\n",
           (unsigned long)field_navigation_timing.sequence, (double)dx, (double)dy,
           (unsigned)field_navigation_acceptance_mm, (unsigned)field_navigation_turn_approach,
           field_navigation_route_profile ? "profile" : "legacy",
           (double)field_navigation_entry_speed, keep_speed ? 1U : 0U);
#endif
    return true;
}

bool FieldNavigation_SetTurnInPlaceTarget(float x_mm,
                                          float y_mm,
                                          float yaw_deg,
                                          uint32_t timeout_ms,
                                          uint16_t acceptance_mm)
{
    return FieldNavigation_SetTurnInPlaceTargetEx(
        x_mm, y_mm, yaw_deg, timeout_ms, acceptance_mm, false);
}

bool FieldNavigation_SetTurnInPlaceTargetEx(float x_mm,
                                            float y_mm,
                                            float yaw_deg,
                                            uint32_t timeout_ms,
                                            uint16_t acceptance_mm,
                                            bool allow_motion_handoff)
{
    field_pose_t pose;
    field_navigation_pivot.active = false;

    /* Kept in the compatibility API; turns always finish and stop before
     * the route starts the next straight segment. */
    (void)allow_motion_handoff;

    if (!isfinite(x_mm) || !isfinite(y_mm) || !isfinite(yaw_deg) ||
        (fabsf(x_mm) > 100000.0f) || (fabsf(y_mm) > 100000.0f) ||
        (fabsf(yaw_deg) > 720.0f) || !Localization_Get_Pose(&pose))
    {
        FieldNavigation_SetFault(FIELD_NAV_FAULT_POSE_INVALID);
        return false;
    }

    if (!Chassis_Vel_Move(0.0f, 0.0f, 0.0f))
    {
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
        return false;
    }

    FieldNavigation_BeginTiming();
    field_navigation_pivot.handoff_ready = false;
    field_navigation_route_profile = false;
    field_navigation_stop_profile = false;
    field_navigation_route_target = false;
    field_navigation_turn_approach = false;
    field_navigation_corner_merge = false;
    field_navigation_profile_speed = 0.0f;
    field_navigation_turn_gap_pending = false;
    field_navigation_turn_stop_sent = false;
    field_navigation_turn_settle_tick = HAL_GetTick();
    field_navigation_continuation_mm = 0.0f;
    field_navigation_dock_feedback.x_mm = pose.x_mm;
    field_navigation_dock_feedback.y_mm = pose.y_mm;
    field_navigation_dock_feedback.vx_mm_s = 0.0f;
    field_navigation_dock_feedback.vy_mm_s = 0.0f;
    field_navigation_dock_feedback.pose_tick = pose.update_tick;
    field_navigation_target_x_mm = x_mm;
    field_navigation_target_y_mm = y_mm;
    field_navigation_target_yaw_deg =
        FieldNavigation_NearestEquivalentYaw(yaw_deg, pose.yaw_deg);
    field_navigation_yaw_tolerance_deg = FIELD_NAV_YAW_DEADBAND_DEG;
    field_navigation_acceptance_mm = acceptance_mm == 0U ?
        FIELD_NAV_POSITION_DEADBAND_MM : acceptance_mm;
    field_navigation_stop_at_target = true;
    field_navigation_point_test_active = false;
    field_navigation_turn_position_mode = true;
    field_navigation_turn_xy_aligned = false;
    field_navigation_turn_command_sent = false;
    field_navigation_turn_trim_settle_count = 0U;
    field_navigation_turn_ready_tick = 0U;
    field_navigation_turn_send_retry_count = 0U;
    field_navigation_process_count = 0U;
    field_navigation_successful_command_count = 0U;
    field_navigation_command_fail_count = 0U;
    field_navigation_pose_invalid_count = 0U;
    field_navigation_pose_invalid_streak = 0U;
    field_navigation_settle_count = 0U;
    field_navigation_last_settle_pose_tick = HAL_GetTick();
    field_navigation_last_log_tick = HAL_GetTick();
    field_navigation_last_command_tick = HAL_GetTick();
    field_navigation_deadline_tick = HAL_GetTick() +
        ((timeout_ms == 0U) ? FIELD_NAV_DEFAULT_TIMEOUT_MS : timeout_ms);
    field_navigation_last_update_tick = HAL_GetTick();
    field_navigation_fault = FIELD_NAV_FAULT_NONE;
    field_navigation_last_pose_valid = 1U;
    field_navigation_fault_snapshot_valid = 0U;
    field_navigation_state = FIELD_NAV_ACTIVE;
#if FIELD_NAV_DIAGNOSTIC_LOG
    printf("[NAV TURN] start x=%.1f y=%.1f current_yaw=%.2f target_yaw=%.2f err=%.2f deadline=%lu\r\n",
           (double)x_mm, (double)y_mm, (double)pose.yaw_deg,
           (double)field_navigation_target_yaw_deg,
           (double)(field_navigation_target_yaw_deg - pose.yaw_deg),
           (unsigned long)field_navigation_deadline_tick);
#endif
    FieldNavigation_LogTarget("turn");
    return true;
}

void FieldNavigation_Cancel(void)
{
    field_navigation_pivot.active = false;
    if (!FieldNavigation_Stop())
    {
        field_navigation_command_fail_count++;
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
        return;
    }
    field_navigation_route_profile = false;
    field_navigation_stop_profile = false;
    field_navigation_route_target = false;
    field_navigation_pivot.handoff_ready = false;
    field_navigation_turn_gap_pending = false;
    field_navigation_turn_approach = false;
    field_navigation_corner_merge = false;
    field_navigation_fault = FIELD_NAV_FAULT_NONE;
    field_navigation_fault_snapshot_valid = 0U;
    field_navigation_settle_count = 0U;
    field_navigation_last_settle_pose_tick = HAL_GetTick();
    field_navigation_last_log_tick = HAL_GetTick();
    field_navigation_square_test_active = false;
    field_navigation_point_test_active = false;
    field_navigation_turn_position_mode = false;
    field_navigation_turn_xy_aligned = false;
    field_navigation_turn_command_sent = false;
    field_navigation_turn_trim_settle_count = 0U;
    field_navigation_turn_ready_tick = 0U;
    field_navigation_turn_send_retry_count = 0U;
    field_navigation_state = FIELD_NAV_IDLE;
}

bool FieldNavigation_StartSquareTest(void)
{
    field_pose_t pose;

    if (field_navigation_square_test_active ||
        (field_navigation_state == FIELD_NAV_ACTIVE) ||
        !Localization_Get_Pose(&pose))
    {
        return false;
    }

    field_navigation_square_test_active = true;
    field_navigation_square_group = 0U;
    field_navigation_square_segment = 0U;
    field_navigation_square_completed = 0U;
    field_navigation_square_origin_x_mm = pose.x_mm;
    field_navigation_square_origin_y_mm = pose.y_mm;
    field_navigation_square_heading_deg = pose.yaw_deg;

    if (!FieldNavigation_SetSquareSegmentTarget())
    {
        field_navigation_square_test_active = false;
        return false;
    }
    return true;
}

bool FieldNavigation_GetSquareTestStatus(
    FieldNavigationSquareTestStatus_t *status)
{
    if (status == NULL)
    {
        return false;
    }

    status->active = field_navigation_square_test_active ? 1U : 0U;
    status->group = field_navigation_square_group + 1U;
    status->segment = field_navigation_square_segment + 1U;
    status->completed = field_navigation_square_completed;
    return true;
}

void FieldNavigation_Process(void)
{
    FieldTrajectoryTrackerResult_t trajectory_result =
        FieldTrajectoryTracker_Process();

    if (trajectory_result == FIELD_TRAJECTORY_TRACKER_HANDLED ||
        trajectory_result == FIELD_TRAJECTORY_TRACKER_DONE)
    {
        return;
    }
    if (trajectory_result == FIELD_TRAJECTORY_TRACKER_FAULT)
    {
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
        return;
    }
    uint32_t now = HAL_GetTick();
    field_pose_t pose;
    float error_x_global;
    float error_y_global;
    float error_x_body;
    float error_y_body;
    float error_yaw;
    float yaw_deadband_deg;
    float yaw_rad;
    float vx_mm_s;
    float vy_mm_s;
    float vw_mrad_s;
    float position_error_norm_mm;
    float linear_command_norm_mm_s;
    float near_target_scale;
    float cruise_scale;
    float translation_kp;
    float translation_scale;
    bool blend_turn;
    bool position_reached;
    bool heading_reached;
    bool yaw_stable;

    if ((field_navigation_state == FIELD_NAV_DONE) &&
        field_navigation_square_test_active)
    {
        if (field_navigation_square_segment + 1U <
            FIELD_NAV_SQUARE_SEGMENT_COUNT)
        {
            field_navigation_square_segment++;
            if (!FieldNavigation_SetSquareSegmentTarget())
            {
                field_navigation_square_test_active = false;
                FieldNavigation_SetFault(FIELD_NAV_FAULT_POSE_INVALID);
            }
            return;
        }

        if (field_navigation_square_group == 0U)
        {
            field_navigation_square_group = 1U;
            field_navigation_square_segment = 0U;
            if (!FieldNavigation_SetSquareSegmentTarget())
            {
                field_navigation_square_test_active = false;
                FieldNavigation_SetFault(FIELD_NAV_FAULT_POSE_INVALID);
            }
            return;
        }

        field_navigation_square_test_active = false;
        field_navigation_square_completed = 1U;
        field_navigation_point_test_active = false;
        return;
    }

    if (field_navigation_state != FIELD_NAV_ACTIVE) return;
    if ((uint32_t)(now - field_navigation_last_update_tick) < FIELD_NAV_PERIOD_MS) return;
    field_navigation_last_update_tick = now;
    field_navigation_process_count++;

    if ((int32_t)(now - field_navigation_deadline_tick) >= 0)
    {
        FieldNavigation_SetFault(FIELD_NAV_FAULT_TIMEOUT);
        return;
    }

    /* A position turn is intentionally open-loop during its motion budget.
     * Do not let a temporarily stale IMU sample interrupt the CW/CCW motor
     * action; freshness is required again when the one-shot verification runs. */
    if (field_navigation_turn_position_mode &&
        (field_navigation_turn_command_sent ||
         (field_navigation_turn_send_retry_count > 0U)) &&
        ((int32_t)(now - field_navigation_turn_ready_tick) < 0))
    {
        return;
    }

    if (!Localization_Get_Pose(&pose) ||
        ((uint32_t)(now - pose.update_tick) > FIELD_NAV_POSE_MAX_AGE_MS) ||
        !isfinite(pose.yaw_deg) || !isfinite(pose.yaw_rate_deg_s))
    {
        if (field_navigation_pivot.active)
        {
            FieldNavigation_SetFault(FIELD_NAV_FAULT_POSE_INVALID);
            return;
        }
        field_navigation_pose_invalid_count++;
        field_navigation_pose_invalid_streak++;
        field_navigation_last_pose_valid = 0U;
        field_navigation_settle_count = 0U;
        field_navigation_lateral_settle_tick = 0U;
        field_navigation_profile_speed = 0.0f;
        field_navigation_profile_tick = now;
        field_navigation_turn_trim_settle_count = 0U;
        if (!Chassis_Vel_Move(0.0f, 0.0f, 0.0f))
        {
            field_navigation_command_fail_count++;
            FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
            return;
        }
        if (field_navigation_pose_invalid_streak > FIELD_NAV_POSE_INVALID_GRACE_CYCLES)
        {
            FieldNavigation_SetFault(FIELD_NAV_FAULT_POSE_INVALID);
        }
        return;
    }
    field_navigation_last_pose_valid = 1U;
    field_navigation_pose_invalid_streak = 0U;

    if (field_navigation_route_target || field_navigation_pivot.active)
    {
        if (!isfinite(pose.x_mm) || !isfinite(pose.y_mm))
        {
            FieldNavigation_SetFault(FIELD_NAV_FAULT_POSE_INVALID);
            return;
        }
        FieldNavigation_UpdateDockFeedback(&pose);
    }
    if (field_navigation_pivot.active)
    {
        FieldNavigation_ProcessQrPivot(&pose);
        return;
    }

    /* Fixed-angle route turns use one CW/CCW position command.  IMU is read
     * only after the estimated motion budget expires.  Do not append a small
     * pulse correction here: the motor position command is already accurate,
     * while a late IMU sample can turn a harmless residual into an overshoot. */
    if (field_navigation_turn_position_mode)
    {
        float turn_error_deg = field_navigation_target_yaw_deg - pose.yaw_deg;
        float turn_angle_deg;
        float turn_error_x_mm;
        float turn_error_y_mm;
        float turn_error_norm_mm;
        float turn_yaw_rad;
        float align_vx_mm_s;
        float align_vy_mm_s;
        uint32_t wait_ms;

        /* TURN_IN_PLACE waypoints also carry an XY coordinate.  Align to it
         * before rotating; otherwise the preceding PASS_THROUGH tolerance
         * can leave the chassis tens of millimetres before the corner and
         * the following vertical leg enters the storage station. */
        turn_error_x_mm = field_navigation_target_x_mm - pose.x_mm;
        turn_error_y_mm = field_navigation_target_y_mm - pose.y_mm;
        turn_error_norm_mm = sqrtf(turn_error_x_mm * turn_error_x_mm +
                                   turn_error_y_mm * turn_error_y_mm);
        if (!field_navigation_turn_xy_aligned &&
            (turn_error_norm_mm > (float)field_navigation_acceptance_mm))
        {
            turn_yaw_rad = pose.yaw_deg * 3.14159265358979323846f / 180.0f;
            align_vx_mm_s = FieldNavigation_Clamp(
                FIELD_NAV_POSITION_KP *
                (cosf(turn_yaw_rad) * turn_error_x_mm +
                 sinf(turn_yaw_rad) * turn_error_y_mm),
                FIELD_NAV_NEAR_TARGET_MAX_LINEAR_MM_S);
            align_vy_mm_s = FieldNavigation_Clamp(
                FIELD_NAV_POSITION_KP *
                (-sinf(turn_yaw_rad) * turn_error_x_mm +
                 cosf(turn_yaw_rad) * turn_error_y_mm),
                FIELD_NAV_NEAR_TARGET_MAX_LINEAR_MM_S);
            if (!Chassis_Vel_Move(align_vx_mm_s, align_vy_mm_s, 0.0f))
            {
                field_navigation_command_fail_count++;
                FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
            }
            return;
        }
        field_navigation_turn_xy_aligned = true;

        if (!field_navigation_turn_command_sent)
        {
            turn_angle_deg = fabsf(turn_error_deg);
            if (turn_angle_deg > field_navigation_yaw_tolerance_deg)
            {
                bool command_ok = turn_error_deg < 0.0f
                    ? Chassis_Rotate_CW(turn_angle_deg)
                    : Chassis_Rotate_CCW(turn_angle_deg);
                if (!command_ok)
                {
                    field_navigation_command_fail_count++;
#if FIELD_NAV_DIAGNOSTIC_LOG
                    printf("[NAV TURN] command failed retry=%u angle=%.2f\r\n",
                           (unsigned)(field_navigation_turn_send_retry_count + 1U),
                           (double)turn_angle_deg);
#endif
                    if (field_navigation_turn_send_retry_count < 3U)
                    {
                        field_navigation_turn_send_retry_count++;
                        field_navigation_turn_ready_tick = now + 50U;
                        return;
                    }
                    FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
                    return;
                }
                wait_ms = FIELD_NAV_TURN_POSITION_MIN_WAIT_MS +
                    (uint32_t)(turn_angle_deg *
                               (float)FIELD_NAV_TURN_POSITION_WAIT_PER_DEG_MS) +
                    FIELD_NAV_TURN_POSITION_SETTLE_MS;
                field_navigation_turn_ready_tick = now + wait_ms;
                field_navigation_turn_wait_budget_ms = (uint32_t)fmaxf(
                    (float)FIELD_NAV_TURN_POSITION_MAX_WAIT_MS,
                    turn_angle_deg*1000.0f/FIELD_NAV_TURN_POSITION_MIN_RATE_DEG_S+
                    FIELD_NAV_TURN_POSITION_MIN_WAIT_MS+FIELD_NAV_TURN_POSITION_SETTLE_MS);
                field_navigation_turn_command_sent = true;
                field_navigation_turn_send_retry_count = 0U;
                field_navigation_last_command_tick = now;
                field_navigation_timing.turn_command_tick = HAL_GetTick();
                field_navigation_timing.turn_command_valid = 1U;
#if FIELD_NAV_TIMING_LOG
                printf("[NAV TIME] seq=%lu event=turn tick=%lu align_ms=%lu\r\n",
                       (unsigned long)field_navigation_timing.sequence,
                       (unsigned long)field_navigation_timing.turn_command_tick,
                       (unsigned long)(field_navigation_timing.turn_command_tick -
                                       field_navigation_timing.target_tick));
#endif
                field_navigation_successful_command_count++;
#if FIELD_NAV_DIAGNOSTIC_LOG
                printf("[NAV TURN] command ok dir=%s angle=%.2f wait_ms=%lu\r\n",
                       turn_error_deg < 0.0f ? "CW" : "CCW",
                       (double)turn_angle_deg, (unsigned long)wait_ms);
#endif
                return;
            }

            if (turn_angle_deg > field_navigation_yaw_tolerance_deg)
            {
                FieldNavigation_SetFault(FIELD_NAV_FAULT_TURN_VERIFY);
                return;
            }
            (void)FieldNavigation_CompletePositionTurn();
            return;
        }

        if ((int32_t)(now - field_navigation_turn_ready_tick) < 0)
        {
            return;
        }

        turn_error_deg = field_navigation_target_yaw_deg - pose.yaw_deg;
        turn_angle_deg = fabsf(turn_error_deg);
        /* The position-turn wait has completed.  Do not trust the estimated
         * wait alone: a loaded chassis can still be far from its heading.
         * Keep the chassis stopped until the measured heading is settled. */
        /* The position command handles the bulk turn.  Once its residual is
         * small enough, finish with low-speed velocity control rather than a
         * second position pulse; this preserves heading accuracy without the
         * repeat-pulse overshoot seen on the vehicle. */
        if (turn_angle_deg <= FIELD_NAV_TURN_VERIFY_TOLERANCE_DEG)
        {
            FieldNavigation_RecordStage(false, turn_error_deg);
            if (fabsf(pose.yaw_rate_deg_s) <= FIELD_NAV_YAW_SETTLE_RATE_DEG_S)
            {
                if (pose.update_tick != field_navigation_turn_settle_tick)
                {
                    field_navigation_turn_trim_settle_count++;
                    field_navigation_turn_settle_tick = pose.update_tick;
                }
            }
            else
            {
                field_navigation_turn_trim_settle_count = 0U;
            }
            if (!FieldNavigation_StopPositionTurn()) return;
            if (field_navigation_turn_trim_settle_count >=
                FIELD_NAV_TURN_TRIM_SETTLE_CYCLES)
            {
#if FIELD_NAV_DIAGNOSTIC_LOG
                printf("[NAV TURN] verify accepted yaw=%.2f target=%.2f err=%.2f\r\n",
                       (double)pose.yaw_deg,
                       (double)field_navigation_target_yaw_deg,
                       (double)turn_error_deg);
#endif
                (void)FieldNavigation_CompletePositionTurn();
            }
            return;
        }
        field_navigation_turn_trim_settle_count = 0U;
        field_navigation_turn_settle_tick = pose.update_tick;
        if (turn_angle_deg <= FIELD_NAV_TURN_TRIM_START_DEG)
        {
            FieldNavigation_RecordStage(true, turn_error_deg);
            float trim_vw = FieldNavigation_Clamp(
                FIELD_NAV_TURN_TRIM_KP_MRAD_S * turn_error_deg,
                FIELD_NAV_TURN_TRIM_MAX_MRAD_S);
            field_navigation_turn_trim_settle_count = 0U;
            field_navigation_turn_settle_tick = pose.update_tick;
            field_navigation_turn_stop_sent = false;
            if (!Chassis_Vel_Move(0.0f, 0.0f, trim_vw))
            {
                field_navigation_command_fail_count++;
                FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
            }
            return;
        }
        /* The initial estimate is deliberately short to reduce the usual
         * straight-to-turn gap.  If the motor is still completing its
         * position profile, extend the wait without sending another pulse.
         * This avoids both premature faults and the overshoot caused by a
         * small CW/CCW correction command. */
        if ((uint32_t)(now - field_navigation_last_command_tick) <
            field_navigation_turn_wait_budget_ms)
        {
#if FIELD_NAV_DIAGNOSTIC_LOG
            printf("[NAV TURN] wait extend elapsed=%lu yaw=%.2f target=%.2f err=%.2f\r\n",
                   (unsigned long)(now - field_navigation_last_command_tick),
                   (double)pose.yaw_deg,
                   (double)field_navigation_target_yaw_deg,
                   (double)turn_error_deg);
#endif
            field_navigation_turn_ready_tick = now +
                FIELD_NAV_TURN_POSITION_RECHECK_MS;
            return;
        }
#if FIELD_NAV_DIAGNOSTIC_LOG
        printf("[NAV TURN] verify failed yaw=%.2f target=%.2f err=%.2f\r\n",
               (double)pose.yaw_deg,
               (double)field_navigation_target_yaw_deg,
               (double)turn_error_deg);
#endif
        FieldNavigation_SetFault(FIELD_NAV_FAULT_TURN_VERIFY);
        return;
    }

    error_x_global = field_navigation_target_x_mm - pose.x_mm;
    error_y_global = field_navigation_target_y_mm - pose.y_mm;
    /* N uses accumulated yaw: do not fold an intentional 360-degree turn.
     * G already chooses the nearest equivalent heading when setting target. */
    error_yaw = field_navigation_target_yaw_deg - pose.yaw_deg;
    position_error_norm_mm = sqrtf(error_x_global * error_x_global +
                                   error_y_global * error_y_global);
    blend_turn = (FIELD_NAV_BLEND_TURN != 0U) && !field_navigation_stop_at_target;
    position_reached = (fabsf(error_x_global) <= (float)field_navigation_acceptance_mm) &&
                       (fabsf(error_y_global) <= (float)field_navigation_acceptance_mm);
    if (field_navigation_turn_approach)
    {
        /* 转向使用径向位置条件；前一平移采用同一边界，避免分轴提前交接后
         * 在转向状态中再次慢速补齐。旋转指令仍由下一个目标单独授权。 */
        position_reached = position_error_norm_mm <= (float)field_navigation_acceptance_mm;
    }
    if (field_navigation_route_target &&
        (field_navigation_continuation_mm > 0.0f || field_navigation_entry_speed > 0.0f) &&
        fabsf(error_x_global * field_navigation_profile_dy -
              error_y_global * field_navigation_profile_dx) >
            (field_navigation_corner_merge ? FIELD_NAV_ROUTE_CROSS_TRACK_MM :
             fminf(FIELD_NAV_ROUTE_CROSS_TRACK_MM, (float)field_navigation_acceptance_mm)))
    {
        /* 运行中偏离获准直线时撤销本目标前瞻，立即按当前点制动；不因恢复
         * 到走廊而反复加速。后续目标重新检查公开路线几何与实际偏差。 */
        field_navigation_continuation_mm = 0.0f;
        field_navigation_entry_speed = 0.0f;
        field_navigation_timing.continuation_mm = 0.0f;
    }
    if (field_navigation_route_target && !field_navigation_stop_at_target &&
        (field_navigation_continuation_mm > 0.0f || field_navigation_entry_speed > 0.0f) &&
        error_x_global * field_navigation_profile_dx +
            error_y_global * field_navigation_profile_dy <= 0.0f &&
        fabsf(error_x_global * field_navigation_profile_dy -
              error_y_global * field_navigation_profile_dx) <=
            (float)field_navigation_acceptance_mm)
    {
        /* 高速时采样可能跨过很小的经过点容差；只在已确认贯通的直线上，
         * 允许越过目标法线且横向误差合格后交接，避免追着已过航点倒车。 */
        position_reached = true;
    }
    /* Avoid a final few-degree hunt at action docks, while keeping precise
     * heading feedback throughout the approach and on explicit turn points. */
    yaw_deadband_deg = field_navigation_stop_at_target && position_reached ?
        field_navigation_yaw_tolerance_deg : FIELD_NAV_YAW_DEADBAND_DEG;
    heading_reached = fabsf(error_yaw) <=
                      (field_navigation_stop_at_target ? yaw_deadband_deg : 8.0f);
    yaw_stable = fabsf(pose.yaw_rate_deg_s) <= FIELD_NAV_YAW_SETTLE_RATE_DEG_S;

    /* Intermediate square corners hand off without a zero-speed command. */
    if (field_navigation_square_test_active &&
        (field_navigation_square_segment < 3U) &&
        (position_error_norm_mm <= FIELD_NAV_SQUARE_CORNER_SWITCH_DISTANCE_MM) &&
        heading_reached)
    {
        field_navigation_square_segment++;
        if (!FieldNavigation_SetSquareSegmentTarget())
        {
            field_navigation_square_test_active = false;
            FieldNavigation_SetFault(FIELD_NAV_FAULT_POSE_INVALID);
        }
        return;
    }

    if (position_reached && heading_reached && !field_navigation_stop_at_target)
    {
        field_navigation_state = FIELD_NAV_DONE;
        field_navigation_point_test_active = false;
        field_navigation_fault = FIELD_NAV_FAULT_NONE;
        FieldNavigation_RecordCompletion();
        return;
    }

    /* 精确速度规划停靠还检查实际新定位增量，不能在惯性滑行时累计完成。
     * 使用已有连续样本窗口，不另加固定延时；缓存样本仍不计数。 */
    float settle_heading=field_navigation_profile_yaw*3.14159265f/180.0f;
    bool lateral_settle=field_navigation_route_target &&
        fabsf(-sinf(settle_heading)*field_navigation_profile_dx+
              cosf(settle_heading)*field_navigation_profile_dy)>=FIELD_NAV_ROUTE_LATERAL_RATIO;
    bool translation_stable = (!field_navigation_stop_profile && !lateral_settle) ||
        (isfinite(pose.dx_mm) && isfinite(pose.dy_mm) &&
         hypotf(pose.dx_mm,pose.dy_mm) <= FIELD_NAV_DOCK_SETTLE_DELTA_MM &&
         hypotf(field_navigation_dock_feedback.vx_mm_s,
                field_navigation_dock_feedback.vy_mm_s) <= FIELD_NAV_DOCK_SETTLE_SPEED_MM_S);
    if (position_reached && heading_reached && yaw_stable && translation_stable)
    {
        FieldNavigation_RecordStage(false, error_yaw);
        field_navigation_profile_speed = 0.0f;
        /* Count fresh localization samples only, not repeated cached poses. */
        if (pose.update_tick != field_navigation_last_settle_pose_tick)
        {
            field_navigation_settle_count++;
            field_navigation_last_settle_pose_tick = pose.update_tick;
        }
        field_navigation_last_command_tick = now;
        if (!Chassis_Vel_Move(0.0f, 0.0f, 0.0f))
        {
            field_navigation_command_fail_count++;
            FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
            return;
        }
        field_navigation_successful_command_count++;
        float target_rad=field_navigation_profile_yaw*3.14159265f/180.0f;
        bool lateral_stop=field_navigation_route_target &&
            fabsf(-sinf(target_rad)*field_navigation_profile_dx+cosf(target_rad)*field_navigation_profile_dy)>=FIELD_NAV_ROUTE_LATERAL_RATIO;
        if (field_navigation_lateral_settle_tick==0U) field_navigation_lateral_settle_tick=now;
        if (field_navigation_settle_count >= FIELD_NAV_SETTLE_CYCLES &&
            (!lateral_stop || (uint32_t)(now-field_navigation_lateral_settle_tick)>=FIELD_NAV_ROUTE_LATERAL_SETTLE_MS))
        {
            field_navigation_state = FIELD_NAV_DONE;
            field_navigation_point_test_active = false;
            field_navigation_fault = FIELD_NAV_FAULT_NONE;
            FieldNavigation_RecordCompletion();
#if FIELD_NAV_DIAGNOSTIC_LOG
            printf("[NAV DONE] tick=%lu yaw=%.2f target=%.2f err=%.2f rate=%.2f\r\n",
                   (unsigned long)now, (double)pose.yaw_deg,
                   (double)field_navigation_target_yaw_deg, (double)error_yaw,
                   (double)pose.yaw_rate_deg_s);
            if (field_navigation_stop_profile)
            {
                printf("[NAV DOCK] tick=%lu pose=(%.1f,%.1f) target=(%.1f,%.1f) err=(%.1f,%.1f) speed=%.1f\r\n",
                    (unsigned long)now,(double)pose.x_mm,(double)pose.y_mm,
                    (double)field_navigation_target_x_mm,(double)field_navigation_target_y_mm,
                    (double)error_x_global,(double)error_y_global,
                    (double)hypotf(field_navigation_dock_feedback.vx_mm_s,
                                  field_navigation_dock_feedback.vy_mm_s));
            }
#endif
        }
        return;
    }
    field_navigation_settle_count = 0U;
    field_navigation_lateral_settle_tick = 0U;
    field_navigation_last_settle_pose_tick = pose.update_tick;

    float route_heading=field_navigation_profile_yaw*3.14159265f/180.0f;
    bool route_lateral=field_navigation_route_target &&
        fabsf(-sinf(route_heading)*field_navigation_profile_dx+
              cosf(route_heading)*field_navigation_profile_dy)>=FIELD_NAV_ROUTE_LATERAL_RATIO;

    /* 原比例模式也保留获准直线的连续速度：只将控制误差延伸到直线末端，
     * 当前航点的到位、动作门禁和横向撤销条件仍独立检查，不能跨越转向或作业。 */
    float control_error_x = error_x_global;
    float control_error_y = error_y_global;
    if (field_navigation_route_target && !field_navigation_route_profile &&
        field_navigation_continuation_mm > 0.0f)
    {
        control_error_x += field_navigation_profile_dx * field_navigation_continuation_mm;
        control_error_y += field_navigation_profile_dy * field_navigation_continuation_mm;
    }
    float control_distance_mm = hypotf(control_error_x, control_error_y);
    yaw_rad = pose.yaw_deg * 3.14159265358979323846f / 180.0f;
    error_x_body = cosf(yaw_rad) * control_error_x + sinf(yaw_rad) * control_error_y;
    error_y_body = -sinf(yaw_rad) * control_error_x + cosf(yaw_rad) * control_error_y;
    translation_kp = FIELD_NAV_POSITION_KP;
    if ((control_distance_mm <= FIELD_NAV_CRUISE_DISTANCE_MM) &&
        (fabsf(error_yaw) <= FIELD_NAV_TRANSLATION_FULL_YAW_DEG))
    {
        translation_kp = FIELD_NAV_CRUISE_DECEL_KP;
    }
    vx_mm_s = FieldNavigation_Clamp(translation_kp * error_x_body,
                                    FIELD_NAV_MAX_LINEAR_MM_S);
    vy_mm_s = FieldNavigation_Clamp(translation_kp * error_y_body,
                                    FIELD_NAV_MAX_LINEAR_MM_S);

    if (field_navigation_route_profile && position_error_norm_mm > 0.001f)
    {
        /* 所有正式路线共用停车边界减速；经过点仍以前瞻直线的终点计算，
         * 不能用当前经过点的短距离迫使底盘逐点减速。 */
        float dock_distance = position_error_norm_mm + field_navigation_continuation_mm;
        /* 速度向目标坐标收敛，而非向容差边界渐近为零，避免卡在容差外；
         * 前瞻时也不能把中间经过点的 acceptance 当成最终停车点的容差。 */
        float remaining_mm = dock_distance;
        /* 为指令传输、调度与底盘响应预留制动距离：v*t + v²/(2*a) <= d。
         * a 是规划预算，不能据此声称真实底盘已经具有相同的制动能力。 */
        float response_speed = FIELD_NAV_ROUTE_DECEL_MM_S2 *
            (float)FIELD_NAV_ROUTE_BRAKE_RESPONSE_MS / 1000.0f;
        float speed = fminf(FIELD_NAV_CRUISE_LINEAR_MM_S,
            sqrtf(response_speed * response_speed +
                  2.0f * FIELD_NAV_ROUTE_DECEL_MM_S2 * remaining_mm) - response_speed);
        /* 所有路线共用停车比例收敛，避免以限速冲入容差再倒车；同坐标
         * 转向前仅调整容差外的逼近形状，不改变制动预算或区域停靠增益。 */
        float proportional_limit = (field_navigation_stop_profile ? FIELD_NAV_DOCK_POSITION_KP :
            FIELD_NAV_POSITION_KP) * dock_distance;
        if (field_navigation_turn_approach)
        {
            /* 仅同坐标转向前复用已有减速增益，连续接近转向到位边界；边界
             * 处回到原比例速度，且仍受共用制动包络和末段限速约束。 */
            proportional_limit += fmaxf(0.0f, FIELD_NAV_CRUISE_DECEL_KP - FIELD_NAV_POSITION_KP) *
                fmaxf(0.0f, dock_distance - (float)field_navigation_acceptance_mm);
        }
        speed = fminf(speed, proportional_limit);
        /* 预先制动到末段限速，而非在 150 mm 边界突然从巡航切成 160 mm/s。
         * 中间经过点不启用此限制，剩余距离按已确认的整条直线预算。 */
        float near_limit = sqrtf(
            FIELD_NAV_NEAR_TARGET_MAX_LINEAR_MM_S * FIELD_NAV_NEAR_TARGET_MAX_LINEAR_MM_S +
            2.0f * FIELD_NAV_ROUTE_DECEL_MM_S2 *
            fmaxf(0.0f, dock_distance - FIELD_NAV_NEAR_TARGET_DISTANCE_MM));
        speed = fminf(speed, near_limit);
        vx_mm_s = speed * error_x_body / position_error_norm_mm;
        vy_mm_s = speed * error_y_body / position_error_norm_mm;
    }

    if (field_navigation_stop_profile && position_error_norm_mm > 0.001f)
    {
        /* 每轴依据实际地图速度提前收油，避免一轴尚在追目标、另一轴已经冲过。
         * 只减小原制动曲线请求，不放大速度；位置目标和每轴容差保持不变。 */
        float wx = FieldNavigation_DockAxisCommand(error_x_global,field_navigation_dock_feedback.vx_mm_s);
        float wy = FieldNavigation_DockAxisCommand(error_y_global,field_navigation_dock_feedback.vy_mm_s);
        float cap = hypotf(vx_mm_s,vy_mm_s), desired = hypotf(wx,wy);
        if (desired > cap && desired > 0.001f)
        {
            wx *= cap/desired;
            wy *= cap/desired;
        }
        vx_mm_s = cosf(yaw_rad)*wx+sinf(yaw_rad)*wy;
        vy_mm_s = -sinf(yaw_rad)*wx+cosf(yaw_rad)*wy;
    }

    if (field_navigation_route_target && field_navigation_entry_speed>0.0f &&
        !field_navigation_stop_at_target &&
        position_error_norm_mm>0.001f)
    {
        /* 连续入口、入弯前置点和出弯短合流都以非零末速交接；
         * 制动预算包括已确认的同向前瞻，不在前置采样点重复减速。 */
        float response=FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000.0f;
        float decel=FIELD_NAV_CORNER_APPROACH_DECEL_MM_S2;
        float distance=position_error_norm_mm+field_navigation_continuation_mm;
        float speed=fmaxf(field_navigation_entry_speed,fminf(FIELD_NAV_CORNER_APPROACH_MAX_MM_S,
            sqrtf(field_navigation_entry_speed*field_navigation_entry_speed+2*decel*distance+
                decel*decel*response*response)-decel*response));
        vx_mm_s=speed*(cosf(yaw_rad)*error_x_global+sinf(yaw_rad)*error_y_global)/position_error_norm_mm;
        vy_mm_s=speed*(-sinf(yaw_rad)*error_x_global+cosf(yaw_rad)*error_y_global)/position_error_norm_mm;
    }
    /* Hold XY near a turn target; on long stop approaches align first.
     * Pass-through points keep translation and heading feedback together. */
    if (!blend_turn && (position_error_norm_mm > FIELD_NAV_TURN_HOLD_MAX_POSITION_MM))
    {
        translation_scale = FieldNavigation_Clamp(
            (FIELD_NAV_TRANSLATION_STOP_YAW_DEG - fabsf(error_yaw)) /
            (FIELD_NAV_TRANSLATION_STOP_YAW_DEG - FIELD_NAV_TRANSLATION_FULL_YAW_DEG),
            1.0f);
        if (translation_scale < 0.0f) translation_scale = 0.0f;
        vx_mm_s *= translation_scale;
        vy_mm_s *= translation_scale;
    }
    if (position_reached && field_navigation_stop_at_target)
    {
        vx_mm_s = 0.0f;
        vy_mm_s = 0.0f;
    }

    /* 长直线在航向已经对齐时保持巡航速度；进入巡航距离后使用单独的
     * 减速比例增益连续降速，并保留原有的停靠限速。航向未对齐时不抬高
     * 平移输出，避免为了提速而破坏先转向再直行的路线约定。 */
    linear_command_norm_mm_s = sqrtf(vx_mm_s * vx_mm_s + vy_mm_s * vy_mm_s);
    if ((control_distance_mm > FIELD_NAV_CRUISE_DISTANCE_MM) &&
        (fabsf(error_yaw) <= FIELD_NAV_TRANSLATION_FULL_YAW_DEG) &&
        (linear_command_norm_mm_s > 0.0f) &&
        (linear_command_norm_mm_s > FIELD_NAV_CRUISE_LINEAR_MM_S))
    {
        cruise_scale = FIELD_NAV_CRUISE_LINEAR_MM_S /
                       linear_command_norm_mm_s;
        vx_mm_s *= cruise_scale;
        vy_mm_s *= cruise_scale;
    }
    if (field_navigation_square_test_active && (field_navigation_square_group == 1U))
    {
        vx_mm_s *= FIELD_NAV_SQUARE_LONG_SIDE_SPEED_SCALE;
        vy_mm_s *= FIELD_NAV_SQUARE_LONG_SIDE_SPEED_SCALE;
    }

    linear_command_norm_mm_s = sqrtf(vx_mm_s * vx_mm_s + vy_mm_s * vy_mm_s);
    if (field_navigation_stop_at_target &&
        (position_error_norm_mm < FIELD_NAV_NEAR_TARGET_DISTANCE_MM))
    {
        float speed_limit = FIELD_NAV_NEAR_TARGET_MAX_LINEAR_MM_S;
        if (fabsf(error_yaw) > FIELD_NAV_TRANSLATION_FULL_YAW_DEG &&
            position_error_norm_mm <= FIELD_NAV_TURN_HOLD_MAX_POSITION_MM)
        {
            speed_limit = FIELD_NAV_TURN_HOLD_MAX_MM_S;
        }
        if (linear_command_norm_mm_s > speed_limit)
        {
            near_target_scale = speed_limit / linear_command_norm_mm_s;
            vx_mm_s *= near_target_scale;
            vy_mm_s *= near_target_scale;
        }
    }

    /* 点位测试使用独立的慢速平移倍率，保留正式导航的限速、减速和
     * 航向闭环逻辑；旋转速度不缩放，避免改变点位测试的朝向响应。 */
    if (field_navigation_point_test_active)
    {
        vx_mm_s *= FIELD_NAV_POINT_TEST_SPEED_SCALE;
        vy_mm_s *= FIELD_NAV_POINT_TEST_SPEED_SCALE;
    }

    /* 按路线名义方向和目标车头判定侧移，不能把前进中的横偏纠正误当成横移。
     * 短对位、原料100mm离场和几何不足的长横移共用此包络，停车/故障立即生效。 */
    if (route_lateral)
    {
        /* 横移使用已滤波地图速度预测停车；高增益缩短末段爬行，制动包络
         * 和新定位稳定窗口保持独立。预测尚未过点时不提前反向。 */
        if (fabsf(error_yaw)<=FIELD_NAV_TRANSLATION_FULL_YAW_DEG && !position_reached)
        {
            float wx=0.0f,wy=0.0f;
            const float errors[2]={error_x_global,error_y_global};
            const float velocities[2]={field_navigation_dock_feedback.vx_mm_s,
                                       field_navigation_dock_feedback.vy_mm_s};
            float *commands[2]={&wx,&wy};
            for (unsigned axis=0;axis<2;axis++)
            {
                float along=velocities[axis]*(errors[axis]>=0?1.0f:-1.0f);
                float stopping=fmaxf(0.0f,along)*FIELD_NAV_ROUTE_LATERAL_LOOKAHEAD_MS/1000.0f;
                if (along>0.0f)
                    stopping=fmaxf(stopping,along*along/(2*FIELD_NAV_ROUTE_LATERAL_DECEL_MM_S2)+
                        along*FIELD_NAV_ROUTE_BRAKE_RESPONSE_MS/1000.0f);
                /* 使用容差内侧的一部分吸收预测误差，避免前瞻把速度长期压在
                 * 容差外；目标坐标、实际到位条件与稳定窗口不变。 */
                stopping=fmaxf(0.0f,stopping-0.5f*(float)field_navigation_acceptance_mm);
                *commands[axis]=copysignf(FIELD_NAV_ROUTE_LATERAL_POSITION_KP*
                    fmaxf(0.0f,fabsf(errors[axis])-stopping),errors[axis]);
            }
            vx_mm_s=cosf(yaw_rad)*wx+sinf(yaw_rad)*wy;
            vy_mm_s=-sinf(yaw_rad)*wx+cosf(yaw_rad)*wy;
        }
        float desired=hypotf(vx_mm_s,vy_mm_s);
        float distance=position_error_norm_mm+field_navigation_continuation_mm;
        float response=FIELD_NAV_QR_PIVOT_RESPONSE_MS/1000.0f;
        float decel=FIELD_NAV_ROUTE_LATERAL_DECEL_MM_S2;
        float cap=fminf(FIELD_NAV_ROUTE_LATERAL_MAX_MM_S,
            sqrtf(2.0f*decel*fmaxf(0.0f,distance)+decel*decel*response*response)-decel*response);
        if (desired>cap && desired>0.001f)
        {
            vx_mm_s*=cap/desired;
            vy_mm_s*=cap/desired;
        }
    }
    if (field_navigation_route_profile || route_lateral)
    {
        float desired = hypotf(vx_mm_s, vy_mm_s);
        /* 限制正常起步/再加速；安全限速、航向门禁、定位无效和停车可立即
         * 降速，不能为了维持软件斜坡而保留不安全的旧速度。 */
        uint32_t dt_ms = now - field_navigation_profile_tick;
        if (dt_ms > FIELD_NAV_PERIOD_MS) dt_ms = FIELD_NAV_PERIOD_MS;
        float ramp_limit = field_navigation_profile_speed +
            (route_lateral ? FIELD_NAV_ROUTE_LATERAL_ACCEL_MM_S2 : FIELD_NAV_ROUTE_ACCEL_MM_S2) *
            (float)dt_ms / 1000.0f;
        if (desired > ramp_limit && desired > 0.001f)
        {
            vx_mm_s *= ramp_limit / desired;
            vy_mm_s *= ramp_limit / desired;
        }
    }

    /* Continuous HWT101 heading feedback, in every navigation phase.
     * Gyro damping acts even inside the angle tolerance while still turning. */
    float yaw_kp = (fabsf(error_yaw) <= FIELD_NAV_YAW_FINAL_RANGE_DEG) ?
                   FIELD_NAV_YAW_FINAL_KP : FIELD_NAV_YAW_KP;
    float yaw_p_command = yaw_kp * error_yaw;
    float yaw_d_command = FIELD_NAV_YAW_KD * pose.yaw_rate_deg_s;
    bool minimum_yaw_output_used = false;
    vw_mrad_s = FieldNavigation_Clamp(yaw_p_command - yaw_d_command,
                                      FIELD_NAV_MAX_YAW_MRAD_S);
    if ((FIELD_NAV_YAW_MIN_MRAD_S > 0.0f) &&
        (fabsf(error_yaw) > yaw_deadband_deg) &&
        (fabsf(pose.yaw_rate_deg_s) <= FIELD_NAV_YAW_MIN_RATE_DEG_S) &&
        (fabsf(vw_mrad_s) < FIELD_NAV_YAW_MIN_MRAD_S))
    {
        vw_mrad_s = (error_yaw > 0.0f) ?
                    FIELD_NAV_YAW_MIN_MRAD_S : -FIELD_NAV_YAW_MIN_MRAD_S;
        minimum_yaw_output_used = true;
    }
    if (fabsf(error_yaw) <= yaw_deadband_deg && yaw_stable)
    {
        vw_mrad_s = 0.0f;
    }

    if (field_navigation_route_target &&
        !FieldNavigation_RawMotionClear(&pose,vx_mm_s,vy_mm_s,vw_mrad_s))
    {
#if FIELD_NAV_TIMING_LOG || FIELD_NAV_DIAGNOSTIC_LOG
        printf("[NAV KEEP OUT] seq=%lu tick=%lu reason=raw_turntable pose=(%.1f,%.1f,%.2f)\r\n",
            (unsigned long)field_navigation_timing.sequence,(unsigned long)now,
            (double)pose.x_mm,(double)pose.y_mm,(double)pose.yaw_deg);
#endif
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CORNER_TRACK);
        return;
    }
    field_navigation_last_command_tick = now;
    if (!Chassis_Vel_Move(vx_mm_s, vy_mm_s, vw_mrad_s))
    {
        field_navigation_command_fail_count++;
        FieldNavigation_SetFault(FIELD_NAV_FAULT_CHASSIS_COMMAND);
        return;
    }
    field_navigation_successful_command_count++;
    if (field_navigation_route_target)
    {
        field_navigation_profile_speed = hypotf(vx_mm_s, vy_mm_s);
        field_navigation_profile_tick = now;
    }
    FieldNavigation_RecordTranslation(vx_mm_s, vy_mm_s);
#if FIELD_NAV_DIAGNOSTIC_LOG
    if ((uint32_t)(now - field_navigation_last_log_tick) >= FIELD_NAV_LOG_INTERVAL_MS)
    {
        field_navigation_last_log_tick = now;
        printf("[NAV VEL] tick=%lu yaw=%.2f target=%.2f err=%.2f rate=%.2f kp=%.1f p=%.1f d=%.1f vw=%.1f min=%u xy=(%.1f,%.1f) lateral=%u v=(%.1f,%.1f)\r\n",
               (unsigned long)now, (double)pose.yaw_deg,
               (double)field_navigation_target_yaw_deg, (double)error_yaw,
               (double)pose.yaw_rate_deg_s, (double)yaw_kp,
               (double)yaw_p_command,
               (double)yaw_d_command, (double)vw_mrad_s,
               minimum_yaw_output_used ? 1U : 0U,
               (double)error_x_global, (double)error_y_global,
               route_lateral ? 1U : 0U, (double)vx_mm_s, (double)vy_mm_s);
    }
#endif
}

bool FieldNavigation_IsActive(void)
{
    return field_navigation_state == FIELD_NAV_ACTIVE;
}

bool FieldNavigation_GetTiming(FieldNavigationTiming_t *timing)
{
    if (timing == NULL) return false;
    taskENTER_CRITICAL();
    *timing = field_navigation_timing;
    taskEXIT_CRITICAL();
    return true;
}

FieldNavigationState_t FieldNavigation_GetState(void)
{
    return field_navigation_state;
}

bool FieldNavigation_Get_Diagnostics(FieldNavigationDiagnostics_t *diagnostics)
{
    if (diagnostics == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL();
    diagnostics->state = field_navigation_state;
    diagnostics->fault = field_navigation_fault;
    diagnostics->process_count = field_navigation_process_count;
    diagnostics->successful_command_count =
        field_navigation_successful_command_count;
    diagnostics->command_fail_count = field_navigation_command_fail_count;
    diagnostics->pose_invalid_count = field_navigation_pose_invalid_count;
    diagnostics->pose_invalid_streak = field_navigation_pose_invalid_streak;
    diagnostics->settle_count = field_navigation_settle_count;
    diagnostics->last_update_tick = field_navigation_last_update_tick;
    diagnostics->deadline_tick = field_navigation_deadline_tick;
    diagnostics->last_command_tick = field_navigation_last_command_tick;
    diagnostics->last_pose_valid = field_navigation_last_pose_valid;
    diagnostics->fault_snapshot_valid = field_navigation_fault_snapshot_valid;
    diagnostics->fault_tick = field_navigation_fault_tick;
    diagnostics->fault_localization = field_navigation_fault_localization;
    taskEXIT_CRITICAL();
    return true;
}
