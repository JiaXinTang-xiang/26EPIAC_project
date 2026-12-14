/* 电脑回归，不加入Keil。复用硬件替身，链接真实跑图/PID/电机协议源码。 */
#define main legacy_regression_main
#include "runmap_host_test.c"
#undef main

/* 清除故障注入，使用临时地图段验证直行/转弯，不启用板子上的第二种路线。 */
static void prepare(float distance)
{
    fail_zero_addr=0; fail_move_addr=0; fail_send=0;
    stop_route();
    Xreadangle.Yaw=0;
    set_test_legs(distance,70);
    start_route();
}

/* 四轮逐个注入零速失败；任务不能把STOPPED误当成零速已送达。 */
static void stop_retry_tests(void)
{
    for(unsigned id=1;id<=4;id++)
    {
        unsigned before[4];
        prepare(500);
        check(!stopped(),"test starts with nonzero motor commands");
        fail_zero_addr=(uint8_t)id;
        memcpy(before,zero_attempts,sizeof(before));
        Runmap_RequestStop(); update();
        int all_tried=1, others_zero=1;
        for(unsigned m=0;m<4;m++)
        {
            if(zero_attempts[m]!=before[m]+1)all_tried=0;
            if(m!=id-1 && !near(motor_rpm[m],0))others_zero=0;
        }
        check(status().state==RUNMAP_STOPPED && all_tried && others_zero && motor_rpm[id-1]>0,
              "failed zero does not prevent trying the other three wheels");
        for(unsigned i=0;i<3;i++) {tick+=500;update();}
        all_tried=1;
        for(unsigned m=0;m<4;m++)if(zero_attempts[m]!=before[m]+4)all_tried=0;
        check(all_tried && status().state==RUNMAP_STOPPED,
              "failed zero is retried on subsequent updates without a total timeout");
        Runmap_RequestStart(); update();
        check(status().state==RUNMAP_STOPPED,"KEY1 cannot start a new leg while zero delivery is pending");
        fail_zero_addr=0; update();
        check(stopped(),"communication recovery delivers zero to the previously missed wheel");
        unsigned sent=sends; tick+=500;update();
        check(status().state==RUNMAP_STOPPED && sends==sent,
              "successful stop ends retries and does not automatically resume motion");
    }
}

/* 到点后的停留必须在零速补发成功后重新计时，避免失败时直接开始转弯。 */
static void pause_retry_tests(void)
{
    /* 临时目标高于当前到位阈值，避免一启动就完成而没有机会注入发送失败。 */
    prepare(RUNMAP_ARRIVAL_MM+12.0f);
    fail_zero_addr=2; advance(16);
    check(status().state==RUNMAP_SETTLE && !stopped(),"arrival can expose a failed zero in SETTLE");
    unsigned before=turn_commands;
    for(unsigned i=0;i<3;i++){tick+=500;update();}
    check(status().state==RUNMAP_SETTLE && turn_commands==before,
          "route cannot advance to turning while any zero send keeps failing");
    fail_zero_addr=0;update();
    check(status().state==RUNMAP_SETTLE && stopped(),"zero retry still requires fresh stopped samples");
    settle_stopped_pose();
    uint32_t recovered=tick;
    tick=recovered+199;update();
    check(status().state==RUNMAP_PAUSE && stopped(),"original pause interval starts after successful zero retry");
    tick=recovered+200;update();
    check(status().state==RUNMAP_TURN,"normal route proceeds after successful retry and its original dwell");
    stop_route();

    RunmapLeg saved=runmap_route[0];
    RunmapPoint saved_point=runmap_points[saved.point];
    set_first_test_leg(RUNMAP_LONGITUDINAL,RUNMAP_ARRIVAL_MM+12.0f,70,0,3000,"DWELL");
    start_route();fail_zero_addr=3;advance(16);
    tick+=3500;update();
    check(status().state==RUNMAP_SETTLE && status().step_index==0,
          "station dwell never advances the map while zero is still pending");
    fail_zero_addr=0;update();settle_stopped_pose();recovered=tick;
    tick=recovered+2999;update();
    check(status().state==RUNMAP_PAUSE && status().step_index==0,
          "station retains its full original three-second dwell after successful retry");
    tick=recovered+3000;update();
    check(status().state==RUNMAP_WAIT && status().step_index==1,
          "station advances normally after its unchanged three-second dwell");
    stop_route();runmap_route[0]=saved;runmap_points[saved.point]=saved_point;
}

/* 进入真实TURN状态并发送一组非零转速，供中途失效测试。 */
static void begin_turn(void)
{
    prepare(RUNMAP_ARRIVAL_MM+12.0f); advance(16); settle_stopped_pose();tick+=201;update(); update();
    check(status().state==RUNMAP_TURN && Run==1 && !stopped(),"turn fault test begins with a running turn");
}

static void turn_fault_tests(void)
{
    for(unsigned stale=0;stale<2;stale++)
    {
        begin_turn();
        unsigned before=turn_commands;
        if(stale)tick+=201;else JY62_AngleValid=0;
        Runmap_Update(); // 不调用update()，避免测试替身把过期角度重新标为有效
        check(status().state==RUNMAP_STOPPED && Run==0 && stopped() && turn_commands==before,
              stale ? "aged IMU aborts turn without sending another turn group" :
                      "invalid IMU aborts turn without treating the failure as arrival");
        update();tick+=500;update();
        check(status().state==RUNMAP_STOPPED && stopped(),"IMU recovery alone cannot resume an aborted route");
    }
    for(unsigned id=1;id<=4;id++)
    {
        unsigned before[4];
        begin_turn();
        memcpy(before,move_attempts,sizeof(before));
        fail_move_addr=(uint8_t)id; update();
        int downstream_unchanged=1;
        for(unsigned m=id;m<4;m++)if(move_attempts[m]!=before[m])downstream_unchanged=0;
        check(status().state==RUNMAP_STOPPED && Run==0 && stopped() && downstream_unchanged,
              "turn CAN failure stops the route and does not send remaining nonzero commands");
        fail_move_addr=0;tick+=500;update();
        check(status().state==RUNMAP_STOPPED,"turn send failure is not interpreted as completed turn");
    }
    begin_turn();
    fail_zero_addr=1;JY62_AngleValid=0;Runmap_Update();
    check(status().state==RUNMAP_STOPPED && motor_rpm[0]>0,"persistent zero failure also propagates from an aborted turn");
    fail_zero_addr=0;update();
    check(stopped() && status().state==RUNMAP_STOPPED,"aborted-turn zero is retried until transport recovers");

    /* 直接调用者也必须区分-1与1，不能再使用if(Motor_Turn(...))。 */
    fresh();Run=0;fail_move_addr=2;
    check(Motor_Turn(-90)==-1 && stopped() && Run==0,"Motor_Turn exposes send failure as minus one");
    fail_move_addr=0;JY62_AngleValid=0;
    check(Motor_Turn(-90)==-1,"Motor_Turn exposes invalid IMU as minus one");
    fresh();
    Run=0;Xreadangle.Yaw=0;
    check(Motor_Turn(-90)==0,"fresh turn returns ongoing before reaching target");
    Xreadangle.Yaw=90;fail_zero_addr=4;fresh();
    check(Motor_Turn(-90)==-1 && Run==0,
          "even at target a failed zero must not be reported as successful completion");
    fail_zero_addr=0;Motor_Stop();
}

int main(void)
{
    PID_Ctrl_Init();
    stop_retry_tests();pause_retry_tests();turn_fault_tests();
    check(spacing_errors==0,"fault and retry paths preserve the original CAN packet spacing");
    printf("%u control-fault checks, %u failures; software fault injection only\n",checks,failures);
    return failures?1:0;
}
