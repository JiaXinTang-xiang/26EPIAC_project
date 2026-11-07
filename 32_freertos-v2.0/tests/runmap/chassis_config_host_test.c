/* 电脑专项：验证集中配置确实接入真实PID、计程与梯形规划；不加入Keil，不控制硬件。 */
#define main base_regression_main
#include "runmap_host_test.c"
#undef main
#include "trapezoid_profile.h"

/* 核对PD增益取自配置，两个控制环的积分固定为0。 */
static void pid_config_tests(void)
{
    PID_Ctrl_Init();
    check(near(imu_pid.Kp,TURN_KP)&&imu_pid.Ki==0.0f&&near(imu_pid.Kd,TURN_KD),
          "turn uses configured P and D with no integral gain");
    check(near(heading_hold_pid.Kp,HEADING_HOLD_KP)&&heading_hold_pid.Ki==0.0f&&
          near(heading_hold_pid.Kd,HEADING_HOLD_KD),"heading uses configured P and D with no integral gain");
    check(near(imu_pid.max_out,TURN_MAX_RPM)&&imu_pid.max_iout==0.0f&&
          heading_hold_pid.max_iout==0.0f,
          "turn keeps its configured output limit and both loops have zero integral output limit");

    Run=0;Xreadangle.Yaw=-2.0f*RUNMAP_SETTLE_YAW_DEG;fresh();
    check(Motor_TurnTo(0)==0,"turn remains active outside the configured arrival band");
    Xreadangle.Yaw=-RUNMAP_SETTLE_YAW_DEG;fresh();
    check(Motor_TurnTo(0)==1&&stopped(),"arrival takes priority over the minimum turn RPM");
    Run=0;

    Xreadangle.Yaw=0;fresh();HeadingHold_Start(0);
    Xreadangle.Yaw=-0.5f*HEADING_HOLD_DEADBAND_DEG;fresh();HeadingHold_UpdateForward(150);
    check(near(HeadingHold_GetCorrection(),0),"heading deadband is read from the shared header");
    Xreadangle.Yaw=-2.0f*HEADING_HOLD_DEADBAND_DEG;fresh();HeadingHold_UpdateForward(150);
    check(fabsf(HeadingHold_GetCorrection())>0.001f,"heading remains active outside its own deadband");
    check(near(heading_hold_pid.max_out,fminf(150*HEADING_HOLD_CORRECTION_RATIO,HEADING_HOLD_MAX_TURN_RPM)),
          "heading correction has one combined limit, independent of route base speed");
    fresh();HeadingHold_UpdateForward(20);
    check(near(heading_hold_pid.max_out,fminf(20*HEADING_HOLD_CORRECTION_RATIO,HEADING_HOLD_MAX_TURN_RPM)),
          "low-speed correction uses the same configured ratio");
    HeadingHold_Stop();
}

/* 用实际任务输出对照独立规划器，确认不只搬了宏，实际调用也接好了。 */
static void distance_config_tests(void)
{
    const TrapezoidProfileConfig config={RUNMAP_ACCEL_MM_S2,RUNMAP_DECEL_MM_S2,
                                       RUNMAP_APPROACH_RPM,RUNMAP_ARRIVAL_MM,RUNMAP_BRAKE_DELAY_S};
    TrapezoidProfile reference;
    set_test_legs(1000,150);Xreadangle.Yaw=0;start_route();
    /* 先对齐一次真实规划时刻；CAN发完四帧后的tick不等于刚才规划时的tick。 */
    poll();
    uint32_t planned_tick=tick;
    update();
    reference.speed_mm_s=status().speed_rpm*(CHASSIS_WHEEL_DIAMETER_MM*3.1415926536f/60.0f);
    reference.last_tick_ms=planned_tick;
    for(unsigned i=0;i<8;i++){
        poll(); // 位置持续更新，避免把数据帧龄测试混进加速度测试
        tick+=RUNMAP_CONTROL_PERIOD_MS;
        float expected=TrapezoidProfile_Update(&reference,&config,1000,150,
                                               CHASSIS_WHEEL_DIAMETER_MM,tick);
        update();
        check(near(status().speed_rpm,expected),"Runmap acceleration follows the configured profile");
    }
    /* 物理轮子前进100mm对应的原始计数，独立送入真实CAN位置解析与批次采集。 */
    int32_t count=(int32_t)lroundf(100*CHASSIS_ENCODER_COUNTS_PER_TURN/
                                 (CHASSIS_WHEEL_DIAMETER_MM*3.1415926536f));
    for(unsigned m=0;m<4;m++)encoder[m]+=m<2?-count:count;
    poll();update();
    check(fabsf(status().distance_mm-100)<0.02f,"configured wheel and encoder conversion is used for distance");
    stop_route();
    set_test_legs(RUNMAP_ARRIVAL_MM+100,70);Xreadangle.Yaw=0;start_route();advance(101);
    check(status().state==RUNMAP_SETTLE&&stopped(),"distance arrival uses the configured threshold");
    settle_stopped_pose();
    tick+=runmap_route[0].hold_ms;update();update();
    check(status().state==RUNMAP_TURN,"route still owns its per-leg turn and dwell settings");
    Xreadangle.Yaw=status().target_yaw_deg;update();
    uint32_t stopped_tick=tick;
    check(status().state==RUNMAP_SETTLE,"turn enters the pose verification phase");
    if(RUNMAP_POST_TURN_PAUSE_MS>0U){
        tick=stopped_tick+RUNMAP_POST_TURN_PAUSE_MS-1;update();
        check(status().state==RUNMAP_SETTLE,"old samples cannot satisfy the minimum stop observation");
    }
    settle_stopped_pose();
    check(status().state==RUNMAP_WAIT,"turn transition ends at its configured boundary, including zero dwell");
    stop_route();
}

int main(void)
{
    pid_config_tests();distance_config_tests();
    check(spacing_errors==0,"parameter extraction preserves motor protocol spacing");
    printf("%u chassis configuration checks, %u failures; computer only\n",checks,failures);
    return failures?1:0;
}
