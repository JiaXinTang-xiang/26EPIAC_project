/* 独立跑图回归：验证停留、二维纠偏和转后回位，不参与板子运行。 */
#define main original_runmap_main
#include "runmap_host_test.c"
#undef main

/* 用真实首段控制走到一个测试工位，等待时间由测试动作给出，不修改板上路线参数。 */
static void reach_station(const char *label, float turn, uint32_t hold_ms)
{
    stop_route();set_test_legs(200,70);
    runmap_route[0].label=label;runmap_route[0].turn_deg=turn;
    runmap_route[0].hold_ms=hold_ms;
    start_route();advance(200);settle_stopped_pose();
    check(status().state==RUNMAP_PAUSE&&stopped(),"arrival still stops and enters the original dwell first");
    if (hold_ms > 0U)
    {
        tick += hold_ms - 1U;
        update();
        check(status().state == RUNMAP_PAUSE && stopped(), "original dwell cannot be skipped");
        tick++;
    }
    update();
}

/* 空跑的重复坐标模拟转弯挪动车心，复查回位后才开始工位停留。 */
static void fixed_point_recheck(void)
{
    float drift = RUNMAP_ARRIVAL_MM + 10.0f;
    stop_route();
    set_test_legs(200.0f, 70.0f);
    runmap_route[1] = (RunmapLeg){RUNMAP_LONGITUDINAL, runmap_route[0].point, 70.0f, 0.0f, 3000U, "PROC1"};
    Xreadangle.Yaw = 0.0f;
    start_route();
    advance(200.0f);
    settle_stopped_pose();
    tick += runmap_route[0].hold_ms;
    update();
    float target = status().target_yaw_deg;
    Xreadangle.Yaw = target - 10.0f;
    update();
    float expected_rpm = fmaxf(TURN_MIN_RPM, fminf(TURN_MAX_RPM, fabsf(TURN_KP * 10.0f)));
    check(status().state == RUNMAP_TURN && near(motor_rpm[0], expected_rpm),
          "the angle PID keeps its original output near the target");
    /* 最短角差从-179°变到+179°是角度回绕，离目标仍很远。 */
    Xreadangle.Yaw = target - 181.0f;
    update();
    Xreadangle.Yaw = target - 179.0f;
    update();
    check(status().state == RUNMAP_TURN && !stopped(), "yaw error wrapping does not stop the main turn");
    Xreadangle.Yaw = target - 1.5f * RUNMAP_SETTLE_YAW_DEG;
    host_yaw_rate = 10.0f;
    update();
    check(status().state == RUNMAP_TURN && !stopped(), "angular velocity alone cannot trigger early braking");
    Xreadangle.Yaw = target + 1.5f * RUNMAP_SETTLE_YAW_DEG;
    update();
    check(status().state == RUNMAP_SETTLE && stopped(), "crossing the target stops even when both samples are outside tolerance");
    host_yaw_rate = RUNMAP_SETTLE_MAX_DEG_S + 1.0f;
    settle_stopped_pose();
    check(status().state == RUNMAP_SETTLE && stopped(), "fresh gyro motion prevents turn completion");
    host_yaw_rate = 0.0f;
    Xreadangle.Yaw = target + 1.4f;
    settle_stopped_pose();
    update();
    check(status().state == RUNMAP_TURN_TRIM && status().step_index == 0U &&
          near(motor_rpm[0], RUNMAP_TURN_TRIM_RPM) && motor_dir[0] == 0U,
          "a settled 1.4 degree overshoot triggers a low-speed clockwise trim");
    Xreadangle.Yaw = target - 0.6f;
    update();
    check(status().state == RUNMAP_SETTLE && stopped(), "crossing the target stops before changing trim direction");
    settle_stopped_pose();
    update();
    check(status().state == RUNMAP_TURN_TRIM && near(motor_rpm[0], RUNMAP_TURN_TRIM_RPM) &&
          motor_dir[0] == 1U, "a settled residual outside 0.4 degrees triggers a counterclockwise trim");
    tick += RUNMAP_TURN_TRIM_MAX_MS;
    update();
    check(status().state == RUNMAP_SETTLE && stopped(), "the trim duration is bounded even with unchanged angle");
    Xreadangle.Yaw = target - 0.2f;
    shift_left(drift);
    settle_stopped_pose();
    poll();update();
    check(status().state == RUNMAP_FORWARD && status().step_index == 0U && !stopped(),
          "a turn that drifts outside the target corrects its position before advancing");
    /* 从有符号轮速还原平移分量，抵消同时下发的航向修正。 */
    float wheels[4];
    HeadingHold_GetPlanarWheels(wheels);
    float forward = (wheels[0] + wheels[1] + wheels[2] + wheels[3]) * 0.25f;
    float left = (wheels[0] - wheels[1] + wheels[2] - wheels[3]) * 0.25f;
    check(hypotf(forward, left) <= RUNMAP_APPROACH_RPM + 0.02f,
          "shared-point translation stays within creep speed while correcting yaw");
    shift_left(-drift);
    settle_stopped_pose();
    poll();update();update();settle_stopped_pose();
    check(status().state == RUNMAP_PAUSE && stopped(), "shared point inside tolerance starts its dwell");
    check(near(status().last_turn_error_deg, 0.2f), "the final turn error is retained for diagnostics");
    tick += 2999U;
    update();
    check(status().state == RUNMAP_PAUSE && status().step_index == 1U, "dwell still lasts three seconds");
    tick++;
    update();
    check(status().state == RUNMAP_WAIT && status().step_index == 2U, "next leg begins after the original dwell");
}

/* 角度可先于下一批轮位置到达。真实轮速须带出反向横移分量，保持地图前进方向。 */
static void fixed_point_body_frame(void)
{
    float wheel[4];
    stop_route();
    set_test_legs(500.0f, 70.0f);
    Xreadangle.Yaw = 0.0f;
    start_route();
    Xreadangle.Yaw = 30.0f;
    update();
    HeadingHold_GetPlanarWheels(wheel);
    check(status().state == RUNMAP_FORWARD && near(status().heading_deg, -150.0f) &&
          wheel[0] < wheel[1] && wheel[2] < wheel[3],
          "new JY62 yaw rotates the command without waiting for the next encoder batch");
}

/* 检查进中轴时对齐，随后持续前进并纠正中途注入的横偏。 */
static void centerline_entry_and_approach(void)
{
    RunmapPoint start = runmap_points[RUNMAP_POINT_START2];
    RunmapPoint saved_center = runmap_points[RUNMAP_POINT_CENTER];
    float wheels[4], speed;
    stop_route();
    set_test_legs(200.0f, 70.0f);
    runmap_route[0].turn_deg = 0.0f;
    runmap_route[1] = (RunmapLeg){RUNMAP_LONGITUDINAL, RUNMAP_POINT_CENTER, 70.0f, 0.0f, 200U, "CROSS"};
    runmap_points[RUNMAP_POINT_CENTER] = (RunmapPoint){start.x_mm, start.y_mm - 500.0f};
    Xreadangle.Yaw = 0.0f;
    start_route();
    advance(200.0f);
    settle_stopped_pose();
    shift_left(12.0f); // 上一段已通过二维复核，模拟进入下一段前被横向推开
    tick += runmap_route[0].hold_ms;
    update();
    poll();update();
    tick += RUNMAP_CONTROL_PERIOD_MS;
    update();
    HeadingHold_GetPlanarWheels(wheels);
    check(status().drive_phase == RUNMAP_DRIVE_ALIGN &&
          near(wheels[0] + wheels[1] + wheels[2] + wheels[3], 0.0f) &&
          wheels[0] < wheels[1], "centerline entry corrects sideways before moving forward");
    shift_left(-12.0f);
    check(status().drive_phase == RUNMAP_DRIVE_NORMAL && status().speed_rpm > 0.0f,
          "longitudinal travel resumes after aligning to the centerline");

    float drift = 30.0f; // 超过原先触发停车回中的20mm
    advance(100.0f);
    shift_left(drift);
    HeadingHold_GetPlanarWheels(wheels);
    check(status().state == RUNMAP_FORWARD && status().drive_phase == RUNMAP_DRIVE_NORMAL &&
          (wheels[0] + wheels[1] + wheels[2] + wheels[3]) > 0.0f &&
          wheels[0] < wheels[1] && wheels[2] < wheels[3],
          "centerline travel keeps moving forward while correcting a 30mm lateral error");
    shift_left(-drift);
    advance(150.0f); // 距中心50 mm，仍按常规梯形规划
    check(status().drive_phase == RUNMAP_DRIVE_NORMAL, "centerline still uses normal planning 50mm from the goal");
    advance(40.0f);
    for (unsigned i = 0U; i < 8U; ++i) { poll();update(); }
    speed = status().speed_rpm;
    advance(-30.0f); // 末端反馈回退，主轴剩余重新大于切换距离
    check(status().drive_phase == RUNMAP_DRIVE_APPROACH && near(status().speed_rpm, speed) &&
          speed <= RUNMAP_APPROACH_RPM, "terminal approach remains slow after feedback backs away");
    advance(40.0f);
    settle_stopped_pose();
    check(status().state == RUNMAP_PAUSE && stopped(), "center waypoint dwells only after verified arrival");
    stop_route();
    runmap_points[RUNMAP_POINT_CENTER] = saved_center;
}

/* 模拟停轮后滑过工位，验证停稳复核后先回到固定点。 */
static void workstation_recovery_after_coast(void)
{
    RunmapPoint saved_start = runmap_points[RUNMAP_POINT_START2];
    RunmapPoint goal = runmap_points[RUNMAP_POINT_PROC];
    stop_route();
    set_test_legs(200.0f, 70.0f);
    runmap_points[RUNMAP_POINT_START2] = (RunmapPoint){goal.x_mm, goal.y_mm - 300.0f};
    runmap_route[0] = (RunmapLeg){RUNMAP_LONGITUDINAL, RUNMAP_POINT_PROC, 70.0f, -90.0f, 200U, "PROC"};
    Xreadangle.Yaw = 0.0f;
    start_route();
    advance(-250.0f);
    check(status().drive_phase == RUNMAP_DRIVE_NORMAL, "workstation still uses normal planning 50mm from the goal");
    advance(-38.0f);
    check(status().drive_phase == RUNMAP_DRIVE_APPROACH, "workstation uses low-speed approach 12mm from the goal");
    advance(-12.0f);
    check(status().state == RUNMAP_SETTLE && stopped(), "fixed workstation target requests zero speed");
    advance(-22.0f);
    check(status().state == RUNMAP_SETTLE && stopped(), "coasting past the point still waits for a stable pose");
    settle_stopped_pose();
    poll();update();
    check(status().state == RUNMAP_FORWARD && status().step_index == 0U &&
          status().speed_rpm > 0.0f && status().speed_rpm <= RUNMAP_APPROACH_RPM,
          "the vehicle slowly corrects back to the same workstation before advancing");
    advance(22.0f);
    settle_stopped_pose();
    check(status().state == RUNMAP_PAUSE && stopped() && near(status().y_mm, goal.y_mm),
          "returning to the fixed point permits the original dwell");
    stop_route();
    runmap_points[RUNMAP_POINT_START2] = saved_start;
}

int main(void)
{
    PID_Ctrl_Init();
    const float approach_mm = 1.5f * RUNMAP_ARRIVAL_MM;
    const float cross_track_mm = RUNMAP_ARRIVAL_MM + 30.0f;
    const uint32_t qr_hold_ms = runmap_route[1].hold_ms;
    float wheels[4];
    check(!strcmp(runmap_route[1].label, "QR") && qr_hold_ms == 3000U &&
          !strcmp(runmap_route_start1[1].label, "QR") &&
          runmap_route_start1[1].hold_ms == 3000U,
          "both shipped routes dwell at QR for three seconds in timed mode");
    set_test_legs(200.0f, 70.0f);
    Xreadangle.Yaw = 0.0f;
    start_route();
    shift_left(cross_track_mm);
    HeadingHold_GetPlanarWheels(wheels);
    check(status().state == RUNMAP_FORWARD && wheels[0] < wheels[1] && wheels[2] < wheels[3],
          "timed straight travel corrects a left offset by commanding motion to the right");
    advance(200.0f - approach_mm);
    advance(approach_mm);
    check(status().state == RUNMAP_FORWARD && !stopped() &&
          fabsf(status().x_mm - runmap_points[RUNMAP_POINT_START2].x_mm) > RUNMAP_ARRIVAL_MM,
          "reaching the longitudinal target alone does not end a leg with a lateral error");
    shift_left(-cross_track_mm);
    check(status().state == RUNMAP_SETTLE && stopped(), "reaching the XY target stops the vehicle for verification");

    reach_station("QR", 0.0f, qr_hold_ms);
    check(status().state == RUNMAP_WAIT && status().step_index == 1,
          "QR waypoint advances automatically after three seconds");
    const char *workstations[] = {"RAW1", "PROC1", "BUF1", "RAW2", "PROC2", "BUF2"};
    for (unsigned i = 0; i < sizeof(workstations) / sizeof(workstations[0]); ++i)
    {
        reach_station(workstations[i], 90.0f, 3000U);
        check(status().state == RUNMAP_TURN,
              "each workstation honors its dwell then automatically turns");
    }
    fixed_point_body_frame();
    fixed_point_recheck();
    centerline_entry_and_approach();
    workstation_recovery_after_coast();
    printf("%u standalone route checks, %u failures; no hardware movement\n", checks, failures);
    return failures ? 1 : 0;
}
