/* 地图电脑测试，不参与板子运行。复用真实协议、计程和控制器，只替换硬件。 */
#define main legacy_regression_main
#include "runmap_host_test.c"
#undef main

static void advance_axis(RunmapAxis axis, float mm)
{
    const int sign_x[4]={-1,-1,1,1}, sign_y[4]={-1,1,1,-1};
    int32_t count=(int32_t)lroundf(mm*CHASSIS_ENCODER_COUNTS_PER_TURN/
                                 (CHASSIS_WHEEL_DIAMETER_MM*3.1415926536f));
    for(unsigned i=0;i<4;i++)
        encoder[i]=(int32_t)((uint32_t)encoder[i]+(uint32_t)(count*(axis==RUNMAP_LATERAL?sign_y[i]:sign_x[i])));
    poll();update();
}

/* 场地图形检查：两蓝色启停区为规则例外，黄色块及白色物料区不得压入。 */
static int legal_point(double x,double y)
{
    if(x<0||x>2400||y<0||y>2400)return 0;
    if(x<=150&&y>=910&&y<=1490)return 0;
    if(y<=150&&x>=910&&x<=1490)return 0;
    if(((x>=550&&x<=1000)||(x>=1400&&x<=1850))&&
       ((y>=550&&y<=1000)||(y>=1400&&y<=1850)))return 0;
    return 1;
}
static int footprint_size(double x,double y,double h,double half)
{
    double c=cos(h),s=sin(h);
    /* 对车体边界密集采样；half=140为实车，160为原有外扩20mm旋转包络检查。 */
    for(int side=0;side<4;side++)for(int j=0;j<=56;j++)
    {
        double a=-half+j*(2*half/56),b=half;
        if(side==1)b=-half;
        if(side==2){b=a;a=half;}
        if(side==3){b=a;a=-half;}
        if(!legal_point(x+a*c-b*s,y+a*s+b*c))return 0;
    }
    return 1;
}
static int footprint(double x,double y,double h)
{ return footprint_size(x,y,h,140); }

/* 逐段输出失败坐标，后续改距离时可直接知道哪一段压区；仅电脑诊断，不新增板上报警。 */
static void geometry_detail(unsigned index,const char *label,const char *phase,double x,double y)
{
    printf("GEOMETRY row=%02u label=%s phase=%s endpoint=(%.1f,%.1f)\n",
           index+1,label,phase,x,y);
}

/* 独立验证场地图形没有被放宽：旧路线X偏80mm在纵道上确实会压黄色区。 */
static void boundary_regression_tests(void)
{
    check(!footprint(1280,900,0),"80mm corridor offset still fails the unchanged 280mm-body collision check");
    check(footprint(1200,900,0),"centered 280mm chassis fits the nominal 400mm corridor");
    /* 50mm贴边能停车，但原地转过45度时，280mm车体的车角会扫进工位。 */
    check(footprint(1200,340,0)&&!footprint(1200,340,3.141592653589793/4),
          "50mm processing clearance does not leave room to turn in place");
    check(footprint(340,1200,0)&&!footprint(340,1200,3.141592653589793/4),
          "50mm buffer clearance does not leave room to turn in place");
}

static void geometry_tests(void)
{
    double x=2250,y=150,pi=3.141592653589793,h=pi;
    double travel=0, between=0, px=x, py=y, total_turn=0, shortest=0;
    double first_proc_x=0,first_proc_y=0,first_buf_x=0,first_buf_y=0;
    unsigned docks=0, turns=0, dwells=0, middle_legs=0, crossing_turns=0;
    unsigned lateral_legs=0,zero_legs=0,moving_legs=0;
    unsigned left_turns=0,right_turns=0;
    /* 每段车心终点固定；调整转向或前后退时，不能暗中改变地图路径。 */
    const int point_x[]={2130,2130,2130,1200,1200,1200,1200,1200,400,400,400,1200,
                         1200,1200,1200,1200,1200,1200,400,400,400,2130,2130,2250};
    const int point_y[]={150,1200,2080,2080,390,390,390,1200,1200,1200,1200,1200,
                         2080,2080,390,390,390,1200,1200,1200,350,350,150,150};
    check(footprint(x,y,h),"280mm chassis fits centered in start zone 2");
    for(unsigned i=0;i<runmap_route_count;i++)
    {
        RunmapLeg l=runmap_route[i];
        float distance=test_leg_distance(runmap_route,i,RUNMAP_POINT_START2);
        if(l.axis==RUNMAP_LATERAL){
            lateral_legs++;
            check(i==0||i+1==runmap_route_count,"only EXIT and HOME contain lateral motion");
        }
        if(distance==0)zero_legs++;else moving_legs++;
        double dx=l.axis==RUNMAP_LATERAL?-cos(h):-sin(h);
        double dy=l.axis==RUNMAP_LATERAL?-sin(h):cos(h);
        int ok=1,middle=0,n=(int)(fabs(distance)/10)+1;
        for(int j=0;j<=n;j++)
        {
            double sample_x=x+dx*distance*j/n, sample_y=y+dy*distance*j/n;
            if(!footprint(sample_x,sample_y,h))ok=0;
            if ((fabs(sample_x-1200)<200 && sample_y>550 && sample_y<1850) ||
                (fabs(sample_y-1200)<200 && sample_x>550 && sample_x<1850)) middle=1;
        }
        if(middle)
        {
            /* 右侧作业朝向允许纵向倒车，中间过道继续走纵向。 */
            check(l.axis==RUNMAP_LONGITUDINAL && distance!=0,
                  "all middle-corridor travel remains longitudinal, including signed reverse legs");
            middle_legs++;
        }
        x+=dx*distance;y+=dy*distance;
        check(fabs(x-point_x[i])<0.01&&fabs(y-point_y[i])<0.01,
              "start2 retains every original map waypoint after turn-direction changes");
        travel+=fabs(distance);between+=fabs(distance);
        if(!ok)geometry_detail(i,l.label,"translation",x,y);
        check(ok,"entire straight/shift footprint stays off yellow and white work areas");
        if(l.hold_ms==3000)
        {
            dwells++;
            check(fabs(between-fabs(x-px)-fabs(y-py))<0.01,
                  "each station-to-station path reaches its rectilinear distance lower bound");
            shortest+=fabs(x-px)+fabs(y-py);
            between=0;px=x;py=y;
        }
        if(!strncmp(l.label,"RAW",3))
        {check(fabs(x-1200)<0.01&&fabs(y-2080)<0.01&&sin(h)>0.99,"raw dwell has west-facing body and right arm facing north");docks++;}
        if(!strncmp(l.label,"PROC",4))
        {
            /* 近侧边缘Y=150，车宽280mm，车头朝东时右边距为Y-140-150。 */
            check(fabs(x-1200)<0.01&&fabs(y-390)<0.01&&fabs(y-140-150-100)<0.01&&sin(h)<-0.99,
                  "both processing dwells are 100mm from the work-area edge with the arm facing south");
            if(!strcmp(l.label,"PROC1")){first_proc_x=x;first_proc_y=y;}
            else check(fabs(x-first_proc_x)<0.01&&fabs(y-first_proc_y)<0.01,
                       "both batches use the same processing docking point");
            docks++;
        }
        if(!strncmp(l.label,"BUF",3))
        {
            check(fabs(x-400)<0.01&&fabs(y-1200)<0.01&&cos(h)<-0.99,
                  "buffer dwell is (400,1200) with south-facing body and right arm facing west");
            if(!strcmp(l.label,"BUF1")){first_buf_x=x;first_buf_y=y;}
            else check(fabs(x-first_buf_x)<0.01&&fabs(y-first_buf_y)<0.01,
                       "both batches use the same buffer docking point");
            docks++;
        }
        if(l.turn_deg!=0)
        {
            double delta=-l.turn_deg*pi/180;ok=1;
            int samples=(int)fabs(l.turn_deg);
            for(int j=0;j<=samples;j++)if(!footprint(x,y,h+delta*j/samples))ok=0;
            if(!ok)geometry_detail(i,l.label,"turn",x,y);
            check(ok,"280mm chassis turning sweep stays within allowed field regions");
            ok=1;
            for(int j=0;j<=samples;j++)if(!footprint_size(x,y,h+delta*j/samples,160))ok=0;
            if(!ok)geometry_detail(i,l.label,"padded-turn",x,y);
            check(ok,"all planned turns also pass a 20mm enlarged-body geometry check");
            h+=delta;
            /* 十字路口有横纵向开口：用上面的完整车体包络检查，不套单条直通道宽度。 */
            if(fabs(x-1200)<0.01&&fabs(y-1200)<0.01)crossing_turns++;
            turns++;total_turn+=fabs(l.turn_deg);
            if(l.turn_deg<0)left_turns++;else right_turns++;
        }
    }
    check(docks==6,"route visits raw/processing/buffer for two separate batches");
    check(fabs(x-2250)<0.01&&fabs(y-150)<0.01,"nominal route returns to original start-zone center");
    check(fabs(between-fabs(x-px)-fabs(y-py))<0.01,"return-to-start path also reaches its rectilinear distance lower bound");
    shortest+=fabs(x-px)+fabs(y-py);
    /* 不再把旧14400mm当正确答案：各工位坐标已独立校验，再验证整程无额外轴向绕行。 */
    check(fabs(travel-shortest)<0.01&&fabs(travel-14160)<0.01&&runmap_route_count==24,
          "24 map actions equal the station-to-station rectilinear lower bound for the current staging points");
    check(lateral_legs==2&&zero_legs==8&&moving_legs==16,
          "map has two endpoint lateral moves, eight zero-distance actions and sixteen real translations");
    printf("MAP total=%.0fmm shortest-axis=%.0fmm end=(%.0f,%.0f)\n",travel,shortest,x,y);
    check(turns==16&&fabs(total_turn-1440)<0.01,"right-arm station orientation retains sixteen turns totaling 1440 degrees");
    check(left_turns==8&&right_turns==8&&cos(h)<-0.99,"start2 starts and ends south-facing");
    check(test_leg_distance(runmap_route,0,RUNMAP_POINT_START2)<0.0f &&
          test_leg_distance(runmap_route,1,RUNMAP_POINT_START2)<0.0f &&
          test_leg_distance(runmap_route,2,RUNMAP_POINT_START2)<0.0f &&
          runmap_route[2].turn_deg==90.0f,"start2 shifts right, reverses through QR and turns right at NE");
    check(middle_legs==8&&crossing_turns==3,"eight longitudinal middle legs use three geometrically verified crossing turns");
    check(dwells==7,"QR and six work stations each have a three-second dwell");
}

static void planar_tests(void)
{
    const uint8_t left_dir[4]={1,0,0,1},right_dir[4]={0,1,1,0},back_dir[4]={0,0,1,1};
    float wheel[4];
    Xreadangle.Yaw=0;fresh();HeadingHold_StartCurrent();
    HeadingHold_UpdatePlanar(0,30);HeadingHold_GetPlanarWheels(wheel);
    for(unsigned i=0;i<4;i++)check(motor_dir[i]==left_dir[i]&&near(motor_rpm[i],30),"left-shift F1 direction and magnitude match verified X-wheel installation");
    check(near(wheel[0],30)&&near(wheel[1],-30)&&near(wheel[2],30)&&near(wheel[3],-30),"left-shift normalized wheel combination");
    HeadingHold_UpdatePlanar(0,-30);
    for(unsigned i=0;i<4;i++)check(motor_dir[i]==right_dir[i],"right-shift directions are the exact inverse");
    HeadingHold_UpdatePlanar(-30,0);
    for(unsigned i=0;i<4;i++)check(motor_dir[i]==back_dir[i],"reverse travel uses inverted forward directions");
    Xreadangle.Yaw=-2;HeadingHold_UpdatePlanar(0,30);HeadingHold_GetPlanarWheels(wheel);
    float u=HeadingHold_GetCorrection();
    check(near(wheel[0],30-u)&&near(wheel[1],-30-u)&&near(wheel[2],30+u)&&near(wheel[3],-30+u),"heading rotation is added once to all four lateral wheel commands");
    HeadingHold_UpdateForward(0);HeadingHold_GetPlanarWheels(wheel);
    check(stopped()&&near(wheel[0],0)&&near(wheel[1],0),"feedback pause clears lateral OLED commands as well as actual zero targets");
    HeadingHold_Stop();Xreadangle.Yaw=0;
}

static void map_execution_tests(void)
{
    unsigned zero_actions=0;
    Xreadangle.Yaw=0;poll();Runmap_RequestStart();update();
    check(status().state==RUNMAP_WAIT&&stopped(),"map KEY1 waits for a fresh initial encoder round");
    poll();update();update();screen();
    for(unsigned i=0;i<runmap_route_count;i++)
    {
        RunmapLeg l=runmap_route[i];
        float distance=test_leg_distance(runmap_route,i,RUNMAP_POINT_START2);
        check(status().state==RUNMAP_FORWARD&&status().step_index==i&&
              near(status().target_mm,fabsf(distance))&&near(status().distance_mm,0),
              "map segment locks its own distance, axis and new origin");
        if(i==0)
        {
            /* 把外部速度改到明显低于原段，才能区分锁存与未锁存；不是修改板上路线。 */
            runmap_route[0].point=RUNMAP_POINT_START1;runmap_route[0].speed_rpm=1;
            for(unsigned j=0;j<40;j++){poll();update();}
            /* 短段受剩余距离制动上限约束，不一定达到表内最大RPM。 */
            float remaining=fmaxf(fabsf(distance)-RUNMAP_ARRIVAL_MM,0);
            float response=RUNMAP_DECEL_MM_S2*RUNMAP_BRAKE_DELAY_S;
            float brake_rpm=(sqrtf(response*response+2*RUNMAP_DECEL_MM_S2*remaining)-response)*60/
                            (CHASSIS_WHEEL_DIAMETER_MM*3.1415926536f);
            float expected=fminf(l.speed_rpm,fmaxf(RUNMAP_APPROACH_RPM,brake_rpm));
            check(near(status().target_mm,fabsf(distance))&&near(status().speed_rpm,-expected),
                  "editing the external parameter table cannot change the latched distance and speed of the current segment");
            runmap_route[0]=l;
            unsigned before=sends;update();
            check(sends==before+4,"one movement task sends one four-wheel group per control update");
        }
        unsigned moving_before[4];memcpy(moving_before,move_attempts,sizeof(moving_before));
        advance_axis(l.axis,distance);settle_stopped_pose();screen();
        if(distance==0){
            zero_actions++;
            check(!memcmp(moving_before,move_attempts,sizeof(moving_before))&&stopped(),
                  "zero-distance action never sends nonzero wheel commands");
        }
        check(status().state==(l.hold_ms ? RUNMAP_PAUSE : RUNMAP_TURN)&&stopped()&&
              fabsf(status().final_mm-fabsf(distance))<0.03f,"each map leg stops and displays only its own final distance");
        uint32_t pause_start=tick;
        if(l.hold_ms){
            tick=pause_start+l.hold_ms-1;update();
            check(status().state==RUNMAP_PAUSE&&stopped(),"station dwell cannot finish before the configured duration");
            tick=pause_start+l.hold_ms+1;update();
        }
        if(l.turn_deg!=0)
        {
            check(status().state==RUNMAP_TURN,"route invokes the original turn controller only where the table requests it");
            update();Xreadangle.Yaw-=l.turn_deg;
            while(Xreadangle.Yaw>180)Xreadangle.Yaw-=360;
            while(Xreadangle.Yaw<-180)Xreadangle.Yaw+=360;
            update();screen();
            check(status().state==RUNMAP_SETTLE&&stopped(),"turn sends four-wheel zero before rechecking its pose");
            settle_stopped_pose();
            if(l.hold_ms==0U){
                check(status().state==RUNMAP_FORWARD&&near(status().distance_mm,0)&&stopped(),
                      "zero-dwell turn reuses its settled batch before sending any motion");
            }else{
                check(status().state==RUNMAP_WAIT,"verified turn advances to the next distance origin");
            }
        }
        if(i+1<runmap_route_count){
            poll();update(); // 建立下一动作原点，进入FORWARD（包括0距离动作）
            /* 0距离下一周期就会停留/转弯，不能预先多推进一次再假装它仍在FORWARD。 */
            if(test_leg_distance(runmap_route,i+1,RUNMAP_POINT_START2)!=0)update();
        }
    }
    screen();
    check(status().state==RUNMAP_DONE&&status().completed_legs==runmap_route_count&&stopped(),"after two batches map ends in DONE rather than looping forever");
    unsigned before=sends;tick+=10000;update();
    check(status().state==RUNMAP_DONE&&sends==before,"DONE does not automatically restart movement");
    Runmap_RequestStart();update();poll();update();update();
    check(status().step_index==0&&status().completed_legs==0&&status().axis==RUNMAP_LATERAL&&
          near(status().target_mm,fabsf(test_leg_distance(runmap_route,0,RUNMAP_POINT_START2))),
          "KEY1 after DONE restarts at the current first map leg, not a historical 200mm leg");
    Runmap_RequestStop();update();tick+=4000;poll();update();screen();
    check(status().state==RUNMAP_STOPPED&&stopped(),"KEY2 cancels a map segment and cannot resume after its dwell");
    check(position_commands==0&&spacing_errors==0,"map only uses F1 and preserves the shared CAN protocol spacing");
    check(zero_actions==8,"all eight removed lateral actions retain their turn or station handling");
}

/* 理想电机模型：仅验证规划曲线、符号和反馈闭环，不模拟打滑、惯性或驱动器内加速。 */
static void model_integrate(double count[4],uint32_t *previous)
{
    uint32_t elapsed=(uint32_t)(tick-*previous);
    for(unsigned m=0;m<4;m++)
    {
        count[m]+=(motor_dir[m]?-1:1)*motor_rpm[m]*CHASSIS_ENCODER_COUNTS_PER_TURN/60000.0*elapsed;
        encoder[m]=(int32_t)llround(count[m]);
    }
    *previous=tick;
}

static void profile_model_test(RunmapAxis axis,float distance,float maximum)
{
    RunmapLeg saved=runmap_route[0];
    RunmapPoint saved_point=runmap_points[saved.point];
    double count[4];
    float peak=0,prev_speed=0,unit=CHASSIS_WHEEL_DIAMETER_MM*3.1415926536f/60.0f;
    /* 是否能巡航取决于现有加减速度，不能写死旧200mm/s^2时的三角曲线结论。 */
    float cruise_mm_s=maximum*unit;
    float needed=cruise_mm_s*cruise_mm_s/(2*RUNMAP_ACCEL_MM_S2)+
                 cruise_mm_s*cruise_mm_s/(2*RUNMAP_DECEL_MM_S2)+
                 cruise_mm_s*RUNMAP_BRAKE_DELAY_S;
    int expect_cruise=fabsf(distance)-RUNMAP_ARRIVAL_MM>needed;
    unsigned cycles=0, rises=0, falls=0;
    int slopes_ok=1, sign_ok=1;
    stop_route();Xreadangle.Yaw=0;
    set_first_test_leg(axis,distance,maximum,0,200,"MODEL");
    poll();Runmap_RequestStart();update();poll();update();
    uint32_t previous=tick, sample_tick=tick;
    for(unsigned m=0;m<4;m++)count[m]=encoder[m];
    while(status().state==RUNMAP_FORWARD&&cycles++<20000)
    {
        for(unsigned ms=0;ms<RUNMAP_CONTROL_PERIOD_MS;ms++)
        {
            tick++;model_integrate(count,&previous);fresh();
            if(!(tick&1U))Stepcontrol_FeedbackPoll();
            model_integrate(count,&previous);
        }
        uint32_t now=tick;
        float dt=(uint32_t)(now-sample_tick)*0.001f;
        if(dt>0.05f)dt=0.05f;
        update();model_integrate(count,&previous);
        float speed=fabsf(status().speed_rpm);
        if(status().state==RUNMAP_FORWARD)
        {
            float delta=(speed-prev_speed)*unit;
            if(delta>RUNMAP_ACCEL_MM_S2*dt+0.02f||delta < -RUNMAP_DECEL_MM_S2*dt-0.02f)slopes_ok=0;
            if(delta>0.01f)rises++;
            if(delta < -0.01f)falls++;
            if(status().speed_rpm*distance<0)sign_ok=0;
            if(speed>peak)peak=speed;
        }
        prev_speed=speed;sample_tick=now;
    }
    check(status().state==RUNMAP_SETTLE&&stopped(),"ideal feedback model reaches the target and sends four-wheel zero");
    check(rises&&falls&&slopes_ok,"profile acceleration and deceleration obey the configured time slopes");
    check(sign_ok&&peak<=maximum+0.02f,"forward/backward/left/right retain direction and cruise ceiling");
    check(expect_cruise?near(peak,maximum):peak<maximum-0.5f,
          expect_cruise?"long motion contains a cruise plateau":"short motion becomes triangular without reaching cruise");
    check(status().final_mm>=fabsf(distance)-RUNMAP_ARRIVAL_MM-0.1f&&status().final_mm<fabsf(distance)+5,
          "ideal-model final encoder estimate is near the arrival threshold, not a ground-accuracy guarantee");
    stop_route();runmap_route[0]=saved;runmap_points[saved.point]=saved_point;
}

/* 起步等待首批反馈时点停止，零速发送失败须先补发，再确认取消。 */
static void panel_stop_before_first_motion_test(void)
{
    stop_route();
    check(Runmap_RequestArmStart(RUNMAP_ROUTE_START1), "panel arms route 1 before the first feedback");
    update();
    check(status().state == RUNMAP_WAIT && !status().pose_valid && stopped(),
          "route has sent no motion while waiting for the initial pose");
    fail_zero_addr = 1;
    Runmap_RequestStop();
    update();
    check(status().state == RUNMAP_STOPPED && !status().arm_stop_confirmed,
          "early panel stop does not acknowledge a failed zero-speed frame");
    fail_zero_addr = 0;
    update();
    update();
    check(status().arm_stop_confirmed && stopped(),
          "early panel stop confirms after successful zero retry without a missing initial pose");
    Runmap_RequestArmFinish();
    update();
    check(status().state == RUNMAP_DONE && !status().arm_coordinated,
          "an early panel stop can end the cancelled job");
}

/* 用原路线的前两段模拟到达扫码点，并检查扫码和作业工位的放行独立。 */
static void qr_wait_test(RunmapRouteId id, int stop_at_qr)
{
    const RunmapLeg *legs = id == RUNMAP_ROUTE_START1 ? runmap_route_start1 : runmap_route;
    RunmapPointId start = id == RUNMAP_ROUTE_START1 ? RUNMAP_POINT_START1 : RUNMAP_POINT_START2;
    stop_route();
    Xreadangle.Yaw = 0.0f;
    poll();
    check(Runmap_RequestArmStart(id), "arm can start the selected QR route");
    update();
    poll();update();update();
    advance_axis(legs[0].axis, test_leg_distance(legs, 0, start));
    settle_stopped_pose();
    tick += legs[0].hold_ms + 1U;
    update();
    poll();update();update();
    advance_axis(legs[1].axis, test_leg_distance(legs, 1, start));
    settle_stopped_pose();
    check(status().state == RUNMAP_QR_WAIT && status().step_index == 1U &&
          status().arm_station == 1U && stopped(), "QR arrival waits with RAW1 still numbered 1");
    tick += 10000U;
    Runmap_RequestArmFinish();
    update();
    check(status().state == RUNMAP_QR_WAIT && stopped(), "ordinary FINISH and elapsed time cannot skip QR");
    Runmap_RequestQrFinish();
    if (stop_at_qr)
    {
        Runmap_RequestStop();
        Runmap_RequestQrFinish();
        update();
        check(status().state == RUNMAP_STOPPED && stopped(), "STOP takes priority over QR release");
    }
    else
    {
        update();
        Runmap_RequestQrFinish();
        check(status().step_index == 2U && status().arm_station == 1U,
              "QR release advances exactly one leg without changing the job station");
        stop_route();
        for (unsigned i = 0; i < 4U; ++i) { poll();update(); }
    }
    Runmap_RequestArmFinish();
    update();
}

/* 新起点测试复用同一套地图边界及硬件替身，不复制或放宽禁入区。 */
#ifndef MAP_ROUTE_TEST_MAIN
#define MAP_ROUTE_TEST_MAIN main
#endif
int MAP_ROUTE_TEST_MAIN(void)
{
    frames=fopen("tests/runmap/oled-frames.txt","a");
    boundary_regression_tests();geometry_tests();PID_Ctrl_Init();driver_and_collection_tests();planar_tests();
    profile_model_test(RUNMAP_LONGITUDINAL,1200,70);
    profile_model_test(RUNMAP_LONGITUDINAL,-500,70);
    profile_model_test(RUNMAP_LATERAL,50,30);
    profile_model_test(RUNMAP_LATERAL,-50,30);
    map_execution_tests();
    panel_stop_before_first_motion_test();
    qr_wait_test(RUNMAP_ROUTE_START2, 0);
    qr_wait_test(RUNMAP_ROUTE_START1, 1);
    if(frames)fclose(frames);
    printf("%u map checks, %u failures; software geometry only, not ground accuracy\n",checks,failures);
    return failures?1:0;
}
