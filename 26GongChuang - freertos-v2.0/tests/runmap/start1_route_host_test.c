/* 电脑回归，不加入Keil：复用原地图禁入区、车体包络、真实跑图及CAN解析。 */
#define MAP_ROUTE_TEST_MAIN start2_regression_main
#include "map_route_host_test.c"

/* 起点1初始朝下。工位开始停留时，右侧机械臂应已面向工位。 */
static void start1_geometry_tests(void)
{
    const double pi=3.141592653589793;
    const char *station[]={"QR","RAW1","PROC1","BUF1","RAW2","PROC2","BUF2"};
    const double sx[]={2130,1200,1200,400,1200,1200,400};
    const double sy[]={1200,2080,420,1200,2080,420,1200};
    double x=2250,y=2250,h=pi,travel=0,between=0,px=x,py=y,turn=0;
    unsigned docks=0,turns=0,laterals=0,reverses=0,zeros=0,left_turns=0,right_turns=0;
    /* 起点1各段车心终点：即使改成前进，工位和过道坐标也必须逐段保持。 */
    const int point_x[]={2130,2130,2130,1200,1200,1200,1200,400,400,1200,
                         1200,1200,1200,1200,1200,400,400,2130,2130,2250};
    const int point_y[]={2250,1200,2080,2080,420,420,1200,1200,1200,1200,
                         2080,2080,420,420,1200,1200,1200,1200,2250,2250};
    check(footprint(x,y,h),"start1 centered 280mm chassis faces south inside the start zone");
    for(unsigned i=0;i<runmap_route_start1_count;i++)
    {
        RunmapLeg l=runmap_route_start1[i];
        float distance=test_leg_distance(runmap_route_start1,i,RUNMAP_POINT_START1);
        if(distance==0)zeros++;
        double dx=l.axis==RUNMAP_LATERAL?-cos(h):-sin(h);
        double dy=l.axis==RUNMAP_LATERAL?-sin(h):cos(h);
        int ok=1,n=(int)(fabs(distance)/10)+1;
        if(l.axis==RUNMAP_LATERAL){
            laterals++;
            check(i==0||i+1==runmap_route_start1_count,"start1 has no intermediate lateral moves");
        }else if(distance<0)reverses++;
        for(int j=0;j<=n;j++)
            if(!footprint(x+dx*distance*j/n,y+dy*distance*j/n,h))ok=0;
        x+=dx*distance;y+=dy*distance;
        check(fabs(x-point_x[i])<0.01&&fabs(y-point_y[i])<0.01,
              "start1 retains every original map waypoint after turn-direction changes");
        travel+=fabs(distance);between+=fabs(distance);
        if(!ok)geometry_detail(i,l.label,"start1-translation",x,y);
        check(ok,"start1 full translation footprint avoids the unchanged forbidden areas");
        if(l.hold_ms==3000){
            check(docks<7&&!strcmp(l.label,station[docks]),"start1 preserves QR and the two-batch station order");
            if(docks<7)check(fabs(x-sx[docks])<0.01&&fabs(y-sy[docks])<0.01,
                            "start1 reaches the same nominal station coordinates as start2");
            /* h是本行停留时的车头朝向。原料/粗加工/暂存分别朝左/右/下。 */
            if(!strncmp(l.label,"RAW",3))check(sin(h)>0.99,
                "start1 raw dwell has the right arm north");
            if(!strncmp(l.label,"PROC",4))check(sin(h)<-0.99,
                "start1 processing dwell has the right arm south");
            if(!strncmp(l.label,"BUF",3))check(cos(h)<-0.99,
                "start1 buffer dwell has the right arm west");
            check(fabs(between-fabs(x-px)-fabs(y-py))<0.01,
                  "start1 station path attains the fixed-endpoint Manhattan distance lower bound");
            px=x;py=y;between=0;docks++;
        }
        if(l.turn_deg!=0){
            double delta=-l.turn_deg*pi/180;ok=1;
            int padded_ok=1;
            check(fabs(l.turn_deg)==90,"start1 uses only quarter turns to satisfy right-arm docking");
            for(int j=0;j<=90;j++){
                double angle=h+delta*j/90;
                if(!footprint(x,y,angle))ok=0;
                if(!footprint_size(x,y,angle,160))padded_ok=0;
            }
            if(!ok)geometry_detail(i,l.label,"start1-turn",x,y);
            check(ok,"start1 nominal 280mm body can turn within the field");
            if(!padded_ok)geometry_detail(i,l.label,"start1-padded-turn",x,y);
            check(padded_ok,"start1 turns have clearance for the enlarged body");
            h+=delta;turn+=fabs(l.turn_deg);turns++;
            if(l.turn_deg<0)left_turns++;else right_turns++;
        }
    }
    check(docks==7&&laterals==2&&reverses==7&&zeros==5,
          "start1 has seven station visits, two endpoint shifts, seven reverse legs and five stationary station actions");
    check(runmap_route_start1_count==20&&turns==16&&fabs(turn-1440)<0.01,
          "start1 has twenty actions with fifteen translations and sixteen quarter turns");
    check(left_turns==8&&right_turns==8,"start1 has balanced left and right quarter turns");
    check(fabs(x-2250)<0.01&&fabs(y-2250)<0.01&&fabs(cos(h)+1)<0.01,
          "start1 closes at its original center and south-facing orientation");
    check(fabs(between-fabs(x-px)-fabs(y-py))<0.01&&fabs(travel-14040)<0.01,
          "start1 return leg also reaches its axis-distance lower bound, total 14040mm");
    printf("START1 total=%.0fmm turns=%u end=(%.0f,%.0f); nominal geometry only\n",travel,turns,x,y);
}

/* 真实执行状态机：注入完整四轮编码器和IMU，不模拟地面打滑与惯性。 */
static void start1_execution_tests(void)
{
    const uint8_t back_dir[4]={0,0,1,1};
    Xreadangle.Yaw=17;poll();screen();
    Runmap_RequestStartRoute((RunmapRouteId)99);update();
    check(status().state==RUNMAP_READY,"invalid route selection is ignored");
    Runmap_RequestStartRoute(RUNMAP_ROUTE_START1);update();
    check(status().route_id==RUNMAP_ROUTE_START1&&status().route_count==runmap_route_start1_count&&
          status().state==RUNMAP_WAIT&&stopped(),"long start selects start1 and waits for a new encoder origin");
    poll();update();update();
    for(unsigned i=0;i<runmap_route_start1_count;i++)
    {
        RunmapLeg l=runmap_route_start1[i];
        float distance=test_leg_distance(runmap_route_start1,i,RUNMAP_POINT_START1);
        check(status().state==RUNMAP_FORWARD&&status().step_index==i&&status().axis==l.axis&&
              near(status().target_mm,fabsf(distance))&&near(status().distance_mm,0),
              "start1 each signed leg captures a fresh independent origin");
        /* 0距离工位行留到下方推进；真实平移经过一个控制周期才核对轮速与方向。 */
        if(distance!=0){
            tick+=RUNMAP_CONTROL_PERIOD_MS;update();
            check(status().speed_rpm*distance>0,"start1 commanded base speed retains signed distance direction");
        }
        if(l.axis==RUNMAP_LONGITUDINAL&&distance<0)
            for(unsigned m=0;m<4;m++)check(motor_dir[m]==back_dir[m]&&motor_rpm[m]>0,
                                         "reverse leg inverts all four verified forward direction codes");
        if(i==0){
            float yaw=status().target_yaw_deg;
            Runmap_RequestStart();update();
            check(status().route_id==RUNMAP_ROUTE_START1&&status().step_index==0&&
                  near(status().target_yaw_deg,yaw),"short start while running cannot change route or reset the reference");
            runmap_route_start1[0].point=RUNMAP_POINT_START2;runmap_route_start1[0].speed_rpm=1;
            update();
            check(near(status().target_mm,120),"editing a selected table does not overwrite the already latched leg");
            runmap_route_start1[0]=l;
        }
        screen();
        check(!strncmp(lines[0],"1:",2),"OLED explicitly identifies start1 without exceeding 21 columns");
        unsigned moving_before[4];memcpy(moving_before,move_attempts,sizeof(moving_before));
        advance_axis(l.axis,distance);settle_stopped_pose();screen();
        if(distance==0)check(!memcmp(moving_before,move_attempts,sizeof(moving_before))&&stopped(),
            "start1 stationary station action does not send nonzero translation commands");
        check(status().state==RUNMAP_PAUSE&&stopped()&&
              near(status().final_mm,fabsf(distance)),"start1 negative and positive legs both stop at their own estimated distance");
        uint32_t began=tick;
        if(l.hold_ms) {
            tick=began+l.hold_ms-1;update();
            check(status().state==RUNMAP_PAUSE,"start1 honors nonzero per-leg and station dwell durations");
        }
        tick=began+l.hold_ms;update();
        if(l.turn_deg!=0){
            check(status().state==RUNMAP_TURN,"start1 enters its planned fixed-heading turn");
            update();
            Xreadangle.Yaw-=l.turn_deg;
            while(Xreadangle.Yaw>180)Xreadangle.Yaw-=360;
            while(Xreadangle.Yaw< -180)Xreadangle.Yaw+=360;
            update();screen();
            check(status().state==RUNMAP_SETTLE&&stopped(),"start1 stops a turn before verifying its pose");
            settle_stopped_pose();
        }
        if(i+1<runmap_route_start1_count){
            poll();update();
            if(test_leg_distance(runmap_route_start1,i+1,RUNMAP_POINT_START1)!=0)update();
        }
    }
    screen();
    check(status().state==RUNMAP_DONE&&status().completed_legs==20&&status().route_count==20&&stopped(),
          "start1 finishes its own twenty actions, not the original twenty-four rows");
    check(!strncmp(lines[0],"1:20 DONE",9),"OLED completion index is bounded by the selected route count");
    unsigned before=sends;tick+=10000;update();
    check(status().state==RUNMAP_DONE&&sends==before,"start1 DONE never restarts itself");

    /* 原短按接口、长按接口、同周期停止优先级以及停止后重新选择。 */
    Runmap_RequestStart();update();poll();update();tick+=RUNMAP_CONTROL_PERIOD_MS;update();screen();
    check(status().route_id==RUNMAP_ROUTE_START2&&status().route_count==runmap_route_count&&
          !strncmp(lines[0],"2:",2)&&status().speed_rpm<0,"short start after DONE selects the south-facing start2 route");
    Runmap_RequestStartRoute(RUNMAP_ROUTE_START1);Runmap_RequestStop();update();
    check(status().state==RUNMAP_STOPPED&&stopped()&&status().route_id==RUNMAP_ROUTE_START2,
          "stop overrides an already pending new-route request");
    Runmap_RequestStop();Runmap_RequestStartRoute(RUNMAP_ROUTE_START1);update();
    check(status().state==RUNMAP_STOPPED&&status().route_id==RUNMAP_ROUTE_START2,
          "new-route request cannot overwrite a pending stop");
    Runmap_RequestStartRoute(RUNMAP_ROUTE_START1);update();poll();update();update();
    check(status().route_id==RUNMAP_ROUTE_START1&&status().step_index==0&&status().completed_legs==0,
          "long start after STOP restarts start1 from its first leg");
    Runmap_RequestStop();update();tick+=5000;poll();update();screen();
    check(status().state==RUNMAP_STOPPED&&stopped()&&position_commands==0&&spacing_errors==0,
          "KEY2 stop remains effective with no auto-resume or position-mode commands");
}

int main(void)
{
    frames=fopen("tests/runmap/oled-frames.txt","a");
    boundary_regression_tests();start1_geometry_tests();PID_Ctrl_Init();driver_and_collection_tests();
    start1_execution_tests();
    if(frames)fclose(frames);
    printf("%u start1/route-selection checks, %u failures; no hardware exercised\n",checks,failures);
    return failures?1:0;
}
