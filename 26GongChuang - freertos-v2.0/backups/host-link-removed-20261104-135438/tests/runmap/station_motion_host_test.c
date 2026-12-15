/* 编译真实工位运动接口；位置、CAN和时间为电脑替身，不控制实车。 */
#define main original_runmap_main
#include "runmap_host_test.c"
#undef main
#include "station_motion.h"

/* 两条路线会从不同朝向到站，独立验证车体前后/左右与地图坐标的换算。 */
static void orientation_tests(void)
{
    const float headings[] = {0.0f, 90.0f, 180.0f, -90.0f};
    const float targets[4][2] = {{93.0f,210.0f},{90.0f,193.0f},
                                 {107.0f,190.0f},{110.0f,207.0f}};
    const TrapezoidProfileConfig config = {500.0f,500.0f,5.0f,0.0f};
    for (unsigned i = 0; i < 4U; i++)
    {
        StationMotion motion;
        StationMotionOutput output;
        StationMotion_SaveAnchor(&motion, 100.0f, 200.0f, headings[i]);
        StationMotion_BeginMove(&motion, 100.0f, 200.0f, 10.0f, 7.0f, 30.0f, 0U);
        check(near(motion.target_x_mm, targets[i][0]) && near(motion.target_y_mm, targets[i][1]),
              "四种到站朝向的相对目标转换正确");
        output = StationMotion_Update(&motion, &config, 100.0f, 200.0f, 80.0f, 20U);
        check(output.moving && output.forward_rpm > 0.0f && output.left_rpm > 0.0f,
              "地图朝向改变不改变前进和左移的车体正方向");
        output = StationMotion_Update(&motion, &config, motion.target_x_mm, motion.target_y_mm, 80.0f, 40U);
        check(!output.moving, "二维目标恰好到达时结束，不受长度舍入残差影响");
        StationMotion_BeginReturn(&motion, motion.target_x_mm, motion.target_y_mm, 30.0f, 40U);
        output = StationMotion_Update(&motion, &config, targets[i][0], targets[i][1], 80.0f, 60U);
        check(output.moving && output.forward_rpm < 0.0f && output.left_rpm < 0.0f,
              "返回沿相反车体方向运动");
        output = StationMotion_Update(&motion, &config, 100.0f, 200.0f, 80.0f, 80U);
        check(!output.moving, "返回仍以最初锚点为目标");

        /* 在前进10mm、左移7mm处搜索；前后位置不变，左移终点仍相对到站基准20mm。 */
        StationMotion_BeginSearchLeft(&motion, targets[i][0], targets[i][1], 20.0f, 3.0f, 100U);
        {
            float radians = headings[i] * 0.01745329252f;
            float expected_x = targets[i][0] - cosf(radians) * 13.0f;
            float expected_y = targets[i][1] - sinf(radians) * 13.0f;
            check(near(motion.target_x_mm, expected_x) && near(motion.target_y_mm, expected_y),
                  "四种朝向的连续搜索只使用剩余13mm，不再新增20mm");
            output = StationMotion_Update(&motion, &config, targets[i][0], targets[i][1], 80.0f, 120U);
            check(output.moving && near(output.forward_rpm, 0.0f) && near(output.left_rpm, 3.0f),
                  "低速搜索直接给3RPM，不经过梯形规划或混入前后速度");
            StationMotion_BeginSearchLeft(&motion, expected_x - cosf(radians),
                                          expected_y - sinf(radians), 20.0f, 3.0f, 140U);
            output = StationMotion_Update(&motion, &config, expected_x - cosf(radians),
                                           expected_y - sinf(radians), 80.0f, 160U);
            check(!output.moving, "已越过搜索边界时续搜直接完成，不倒退或再向左走");
        }
    }
}

static void enter_station(const char *label)
{
    stop_route();
    set_test_legs(200.0f, 70.0f);
    runmap_route[0].label = label;
    runmap_route[0].turn_deg = 0.0f;
    start_route();
    advance(200.0f);
    tick += 200U;
    update();
    check(status().state == RUNMAP_STATION_WAIT, "原到站停留后进入工位等待");
}

/* 验证真实运动任务中的暂停、续搜、零速失败及KEY2竞争，不仅检查几何公式。 */
static void continuous_search_tests(void)
{
    uint32_t search_ticket, hold_ticket, extra;
    RunmapStatus anchor;
    enter_station("PROC1");
    anchor = status();
    check(Runmap_RequestStationSearch(anchor.run_id, anchor.station, 20.0f, 3.0f,
                                      &search_ticket) == HAL_OK, "连续搜索只提交一次有边界的动作");
    check(Runmap_RequestStationHold(anchor.run_id + 1U, anchor.station, &extra) == HAL_ERROR,
          "错误运行上下文不能暂停当前工位");
    update();
    shift_left(4.0f);
    check(status().state == RUNMAP_STATION_MOVE && !stopped(), "连续搜索期间不按10mm拆成停走小步");
    check(Runmap_RequestStationHold(anchor.run_id, anchor.station, &hold_ticket) == HAL_OK,
          "工位暂停可以打断在途搜索");
    check(Runmap_RequestStationHold(anchor.run_id, anchor.station, &extra) == HAL_BUSY &&
          Runmap_RequestStationSearch(anchor.run_id, anchor.station, 20.0f, 3.0f, &extra) != HAL_OK &&
          Runmap_RequestRelease(anchor.run_id, anchor.station, &extra) != HAL_OK,
          "暂停未完成时不覆盖票据、不叠加搜索或放行");
    fail_zero_addr = 1U;
    update();
    update();
    check(status().station_hold_done_id != hold_ticket && status().state != RUNMAP_STOPPED,
          "零速未提交成功时暂停不回完成，也不把路线改为STOPPED");
    fail_zero_addr = 0U;
    update();
    update();
    check(stopped() && status().station_hold_done_id == hold_ticket &&
          status().station_hold_result == 0U && status().station_done_id == search_ticket &&
          status().station_result == 8U && status().state == RUNMAP_STATION_WAIT,
          "四轮零速后原搜索取消、暂停成功，仍留在工位等待");
    check(status().station == anchor.station && status().step_index == anchor.step_index &&
          near(status().goal_x_mm, anchor.goal_x_mm) && near(status().goal_y_mm, anchor.goal_y_mm),
          "暂停不清除工位、不推进路线、不改变固定目标");

    check(Runmap_RequestStationSearch(anchor.run_id, anchor.station, 20.0f, 3.0f,
                                      &search_ticket) == HAL_OK, "候选失效可以从暂停位置续搜");
    update();
    shift_left(17.0f);
    update();
    check(stopped() && status().station_done_id == search_ticket && status().station_result == 0U,
          "累计越过20mm即停，续搜没有从当前位置再走20mm");
    check(Runmap_RequestStationHold(anchor.run_id, anchor.station, &hold_ticket) == HAL_OK,
          "搜索自然完成与暂停交错时，已停轮的工位也接受暂停");
    update();
    update();
    check(status().station_hold_result == 0U && status().station_result == 0U,
          "迟到暂停不会把已自然完成的搜索改报取消");
    Runmap_RequestStationReturn(anchor.run_id, anchor.station, 30.0f, &extra);
    update();
    /* 模拟反馈略微越过返回目标，避免把编码器量化与浮点恰好抵消当作前提。 */
    shift_left(-21.01f);
    update();
    check(near(status().x_mm, anchor.x_mm) && near(status().y_mm, anchor.y_mm) && stopped(),
          "搜索和暂停之后返回仍使用最初到站坐标");

    enter_station("BUF1");
    anchor = status();
    Runmap_RequestStationSearch(anchor.run_id, anchor.station, 20.0f, 3.0f, &search_ticket);
    Runmap_RequestStationHold(anchor.run_id, anchor.station, &hold_ticket);
    update();
    update();
    check(stopped() && status().station_done_id == search_ticket && status().station_result == 8U &&
          status().station_hold_done_id == hold_ticket && status().station_hold_result == 0U,
          "搜索尚未被任务消费时，暂停也能取消排队动作而不先发车");

    enter_station("BUF2");
    anchor = status();
    Runmap_RequestStationSearch(anchor.run_id, anchor.station, 20.0f, 3.0f, &search_ticket);
    Runmap_RequestStationHold(anchor.run_id, anchor.station, &hold_ticket);
    Runmap_RequestStop();
    update();
    update();
    check(stopped() && status().state == RUNMAP_STOPPED && status().station == RUNMAP_STATION_NONE &&
          status().station_result == 8U && status().station_hold_result == 8U &&
          status().station_done_id == search_ticket && status().station_hold_done_id == hold_ticket,
          "KEY2优先取消搜索和工位暂停，不会自动恢复路线");
}

int main(void)
{
    uint32_t ticket, duplicate;
    RunmapStatus anchor;
    PID_Ctrl_Init();
    orientation_tests();
    continuous_search_tests();
    frames = fopen("tests/runmap/oled-frames.txt", "a");
    enter_station("PROC1");
    anchor = status();
    check(Runmap_RequestStationMove(anchor.run_id + 1U, anchor.station,
                                    10.0f, 0.0f, 30.0f, &ticket) == HAL_ERROR,
          "旧运行编号不能控制当前工位");
    check(Runmap_RequestStationMove(anchor.run_id, anchor.station,
                                    10.0f, 0.0f, 30.0f, &ticket) == HAL_OK,
          "工位小步只入队，不在通信上下文发电机指令");
    check(Runmap_RequestStationMove(anchor.run_id, anchor.station,
                                    0.0f, 10.0f, 30.0f, &duplicate) == HAL_BUSY &&
          Runmap_RequestRelease(anchor.run_id, anchor.station, &duplicate) == HAL_BUSY,
          "在途小步与放行互斥");
    update();
    advance(0.0f);
    check(status().state == RUNMAP_STATION_MOVE && !stopped(), "唯一运动任务执行小步");
    screen();
    check(strstr(lines[0], "ADJ") != NULL, "精调状态适合原OLED布局");
    advance(11.0f);
    check(stopped() && status().station_done_id != ticket, "先发零速再发布小步完成");
    update();
    check(status().station_done_id == ticket && status().station_result == 0U &&
          status().state == RUNMAP_STATION_WAIT && status().station == anchor.station,
          "小步完成后仍冻结在原工位");
    check(status().step_index == anchor.step_index &&
          near(status().goal_x_mm, anchor.goal_x_mm) && near(status().goal_y_mm, anchor.goal_y_mm),
          "精调不修改路线目标和下标");

    check(Runmap_RequestStationMove(anchor.run_id, anchor.station,
                                    0.0f, -6.0f, 30.0f, &ticket) == HAL_OK,
          "支持左右小步，右移使用负号");
    update();
    shift_left(-7.0f);
    update();
    check(status().station_done_id == ticket, "横向反馈完成对应小步");

    check(Runmap_RequestStationReturn(anchor.run_id, anchor.station, 30.0f, &ticket) == HAL_OK,
          "返回请求不需要上位机提供地图坐标");
    update();
    screen();
    check(status().state == RUNMAP_STATION_RETURN && strstr(lines[0], "BACK0"),
          "返回状态不等于路线放行");
    advance(-11.0f);
    shift_left(7.0f);
    update();
    check(status().station_done_id == ticket && status().state == RUNMAP_STATION_WAIT &&
          near(status().x_mm, anchor.x_mm) && near(status().y_mm, anchor.y_mm),
          "返回首次到站位置，不把精调位置覆盖成新锚点");
    check(Runmap_RequestRelease(anchor.run_id, anchor.station, &ticket) == HAL_OK,
          "返回后显式放行才允许路线继续");
    update();
    check(status().state != RUNMAP_STATION_WAIT, "原离站动作接续");

    enter_station("BUF1");
    anchor = status();
    Runmap_RequestStationMove(anchor.run_id, anchor.station, 10.0f, 0.0f, 30.0f, &ticket);
    Runmap_RequestStop();
    update();
    check(status().state == RUNMAP_STOPPED && stopped() &&
          status().station_done_id == ticket && status().station_result == 8U,
          "同周期KEY2取消已接受但未执行的小步");

    enter_station("PROC2");
    anchor = status();
    Runmap_RequestStationMove(anchor.run_id, anchor.station, 10.0f, 0.0f, 30.0f, &ticket);
    update();
    fail_zero_addr = 1;
    advance(11.0f);
    update();
    check(status().station_done_id != ticket, "零速提交失败不会提前完成小步");
    fail_zero_addr = 0;
    update();
    update();
    check(status().station_done_id == ticket && stopped(), "零速恢复后才完成对应票据");

    stop_route();
    set_test_legs(200.0f, 70.0f);
    runmap_route[0].label = "RAW1";
    runmap_route[0].turn_deg = 0.0f;
    start_route();
    advance(200.0f);
    tick += 200U;
    update();
    anchor = status();
    check(anchor.state != RUNMAP_STATION_WAIT && anchor.station == RUNMAP_STATION_NONE,
          "原料区沿用动作表停留后自动继续");
    check(Runmap_RequestStationMove(anchor.run_id, anchor.station,
                                    10.0f, 0.0f, 30.0f, &ticket) == HAL_ERROR,
          "本版不接管原料区视觉或移动");
    if (frames)
        fclose(frames);
    printf("%u station motion checks, %u failures; computer-only\n", checks, failures);
    return failures ? 1 : 0;
}
