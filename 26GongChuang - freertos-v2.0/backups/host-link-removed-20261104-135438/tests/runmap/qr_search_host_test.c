/* 电脑扫码联动回归：真实运动/反馈代码，只有CAN与时间是替身；不烧录、不控制实车。 */
#define main original_runmap_main
#include "runmap_host_test.c"
#undef main
#include "qr_search.h"

/* 直接检查越点换向，防止删除阈值后变成必须恰好停在某个二维坐标。 */
static void search_crossing_tests(void)
{
    const float headings[] = {0.0f, 90.0f, 180.0f, -90.0f};
    const QrSearchConfig config = {0U, 50.0f, 35.0f};

    for (unsigned heading_index = 0; heading_index < 4U; heading_index++)
    {
        QrSearch search;
        QrSearchOutput output;
        float radians = headings[heading_index] * 0.01745329252f;
        float forward_x = -sinf(radians);
        float forward_y = cosf(radians);
        float left_x = -cosf(radians);
        float left_y = -sinf(radians);
        float x_mm = 100.0f;
        float y_mm = 200.0f;
        uint32_t now_ms = 0U;

        QrSearch_Begin(&search, x_mm, y_mm, headings[heading_index], now_ms);
        for (unsigned step = 0; step < 4U; step++)
        {
            float direction = 1.0f;
            if (step == 1U || step == 2U)
                direction = -1.0f;

            now_ms += 20U;
            output = QrSearch_Update(&search, &config, x_mm, y_mm, now_ms);
            check(output.began_step && output.moving, "下一搜索小段立即开始");
            check(near(output.forward_rpm, direction * config.max_rpm),
                  "二维码搜索起步直接给设定RPM，不经过梯形加速");

            /* 横向偏离15mm、前后还差1mm时继续走，不再提前按2mm误差范围结束。 */
            x_mm = search.target_x - direction * forward_x + 15.0f * left_x;
            y_mm = search.target_y - direction * forward_y + 15.0f * left_y;
            now_ms += 20U;
            output = QrSearch_Update(&search, &config, x_mm, y_mm, now_ms);
            check(output.moving && output.forward_rpm * direction > 0.0f &&
                  output.left_rpm == 0.0f, "未达到行程时只继续前后搜索");
            check(near(output.forward_rpm, direction * config.max_rpm),
                  "二维码临近搜索端点仍保持设定RPM，不使用梯形减速");

            /* 一次采样从目标前跨到目标后，仍应换向，不因横向偏差继续追点。 */
            x_mm = search.target_x + direction * forward_x + 15.0f * left_x;
            y_mm = search.target_y + direction * forward_y + 15.0f * left_y;
            now_ms += 20U;
            output = QrSearch_Update(&search, &config, x_mm, y_mm, now_ms);
            check(!output.moving && !search.moving && output.forward_rpm == 0.0f &&
                  search.index == (step + 1U) % 4U, "越过目标即结束当前段并保持四段循环顺序");
        }
    }
}

static void enter_qr(void)
{
    stop_route();set_test_legs(200,70);
    runmap_route[0].label="QR";runmap_route[0].hold_ms=0;runmap_route[0].turn_deg=0;
    start_route();advance(200);update();
    check(status().state==RUNMAP_STATION_WAIT&&status().station==RUNMAP_STATION_QR,
          "QR arrival waits immediately and keeps original route progress");
}

static void begin_search(void)
{
    tick+=QR_SCAN_WAIT_MS;poll();update();advance(0);
    check(status().state==RUNMAP_QR_SEARCH&&status().speed_rpm>0,
          "search starts forward after the single initial wait");
}

int main(void)
{
    uint32_t ticket;
    search_crossing_tests();
    PID_Ctrl_Init();
    frames=fopen("tests/runmap/oled-frames.txt","a");
    enter_qr();RunmapStatus anchor=status();uint32_t began=tick;
    tick=began+QR_SCAN_WAIT_MS-200U;poll();update();
    check(status().state==RUNMAP_STATION_WAIT&&stopped(),"首次等待到期前不搜索");
    tick=began+QR_SCAN_WAIT_MS;poll();update();advance(0);screen();
    check(status().state==RUNMAP_QR_SEARCH&&status().speed_rpm>0&&
          status().speed_rpm<=QR_SEARCH_SPEED_RPM,"搜索速度沿用头文件中的当前设定");
    const float distance = QR_SEARCH_STEP_MM;
    const float steps[4] = {distance, -distance, -distance, distance};
    const float offsets[4] = {distance, 0.0f, -distance, 0.0f};
    for(unsigned i=0;i<4;i++) {
        if(i){poll();update();advance(0);}
        check((steps[i]>0)==(status().speed_rpm>0),"search direction matches forward/origin/back/origin");
        advance(steps[i]);
        check(status().state==RUNMAP_STATION_WAIT&&stopped()&&status().step_index==anchor.step_index,
              "each search point stops without advancing the map leg");
        check(fabsf(status().y_mm-anchor.y_mm-offsets[i])<0.1f&&
              fabsf(status().x_mm-anchor.x_mm)<0.1f,"global odometry follows bounded search offsets");
    }
    uint32_t end=tick;poll();update();advance(0);
    check(status().state==RUNMAP_QR_SEARCH&&tick-end<1000U,"following cycle starts immediately, not after another ten seconds");
    advance(23);RunmapStatus found=status();
    check(Runmap_RequestQrRelease(found.run_id,"452+321+156+312",&ticket)==HAL_ERROR,
          "invalid two-batch color set cannot be stored as a real OLED task");
    check(Runmap_RequestQrRelease(found.run_id,"452+321+254+312",&ticket)==HAL_OK,"decoded QR can release while halfway through a search step");
    update();
    check(stopped()&&status().release_done_id!=ticket,"QR release stops motors before reporting DONE");
    screen();
    check(!strcmp(lines[2],"QR:452+321+254+312")&&strlen(lines[2])==18,
          "full task occupies exactly 18 characters on the existing OLED row");
    update();RunmapStatus next=status();
    check(next.release_done_id==ticket&&next.release_result==0&&next.step_index==1,
          "release resumes the next original map leg exactly once");
    check(near(next.x_mm,found.x_mm)&&near(next.y_mm,found.y_mm)&&
          near(next.goal_x_mm,runmap_points[runmap_route[1].point].x_mm)&&
          near(next.goal_y_mm,runmap_points[runmap_route[1].point].y_mm),
          "mid-search release neither zeroes odometry nor shifts the next fixed waypoint");

    enter_qr();begin_search();found=status();fail_zero_addr=1;
    check(status().qr_task[0]=='\0',"new run clears the previous OLED task");
    check(Runmap_RequestRelease(found.run_id,found.station,&ticket)==HAL_OK,"QR release accepted before injected zero-speed CAN failure");
    update();update();
    check(status().release_done_id!=ticket&&status().step_index==0,"failed zero-speed submission cannot complete release");
    Runmap_RequestStop();update();
    check(status().state==RUNMAP_STOPPED&&status().release_done_id==ticket&&status().release_result==8,
          "KEY2/STOP cancels QR release and does not resume the route");
    fail_zero_addr=0;update();
    if(frames)fclose(frames);
    printf("%u QR search checks, %u failures; computer-only\n",checks,failures);
    return failures?1:0;
}
