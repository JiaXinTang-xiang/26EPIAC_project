/* 复用硬件替身、编译实际跑图与PID；无新的板上测试模式。 */
#define main base_regression_main
#include "runmap_host_test.c"
#undef main
static float wrap_yaw(float a)
{ while(a>180)a-=360;while(a< -180)a+=360;return a; }
/* 电脑替身一次注入理想前进+横移；新跑图需要同时消除上一弯留下的X/Y残差。 */
static void advance_planar(float forward_mm,float left_mm)
{
    float scale=CHASSIS_ENCODER_COUNTS_PER_TURN/(CHASSIS_WHEEL_DIAMETER_MM*3.1415926536f);
    int32_t q_plus=(int32_t)lroundf((forward_mm+left_mm)*scale);
    int32_t q_minus=(int32_t)lroundf((forward_mm-left_mm)*scale);
    encoder[0]-=q_plus;encoder[1]-=q_minus;
    encoder[2]+=q_plus;encoder[3]+=q_minus;
    poll();update();
}
/* 核对原PID及最小轮速补偿；边界角走最短路径，到位必须优先发0。 */
static void simple_turn_tests(void)
{
    pid_type_def reference;
    const float yaw[]={0,81,81,90.0f-2.0f*RUNMAP_SETTLE_YAW_DEG,90.0f-0.5f*RUNMAP_SETTLE_YAW_DEG};
    PID_clear(&imu_pid);
    reference=imu_pid;Run=0;host_rate_enabled=0;host_yaw_rate=20;
    reference.error[0]=90.0f; // 新转弯首拍以当前误差初始化D项
    imu_pid.error[0]=-75.0f;   // 故意留下上一弯不同符号的残差
    for(unsigned i=0;i<sizeof(yaw)/sizeof(yaw[0]);i++){
        float error=90-yaw[i];
        float expected=PID_calc(&reference,0,error);
        int expected_done=fabsf(error)<=RUNMAP_SETTLE_YAW_DEG;
        if(expected_done)expected=0;
        else if(fabsf(expected)<TURN_MIN_RPM)expected=error>0?-TURN_MIN_RPM:TURN_MIN_RPM;
        Xreadangle.Yaw=yaw[i];fresh();
        int done=Motor_TurnTo(90);
        check(done==expected_done && near(imu_pid.out,expected),
              "fixed target uses PID with minimum RPM only outside the arrival band");
        if(i==0)check(near(imu_pid.Dout,0.0f),"new turn has no derivative kick from its target or previous turn");
        if(i==2)check(near(imu_pid.out,expected),"near target keeps the configured minimum RPM without a separate eight-RPM cap");
    }
    check(stopped(),"angle arrival sends zero without gyro frames or settle dwell");
    Run=0;Xreadangle.Yaw=179;fresh();
    check(Motor_TurnTo(-179)==0&&near(imu_pid.error[0],2),"absolute target uses shortest error across 180 degrees");
    /* 用目标0避免179附近的浮点相减舍入干扰精确边界测试。 */
    Run=0;Xreadangle.Yaw=-RUNMAP_SETTLE_YAW_DEG;fresh();
    check(Motor_TurnTo(0)==1&&stopped(),"exact configured angle boundary finishes immediately");
    Run=0;Xreadangle.Yaw=0;fresh();Motor_TurnTo(90);fresh();Motor_TurnTo(45);
    check(near(imu_pid.error[0],90),"one turn latches its fixed target until Run is reset");
    Motor_Stop();Run=0;host_rate_enabled=1;host_yaw_rate=0;
}
/* 隔离D项：重放末端固定角差，验证低速补偿的方向、0输出补偿及到位停轮。 */
static void minimum_turn_tests(void)
{
    pid_type_def saved=imu_pid;
    const float gains[]={-0.5f,0.0f,0.0f};
    const float outside=1.25f*RUNMAP_SETTLE_YAW_DEG;
    const float yaws[]={outside,-outside};
    check(TURN_MIN_RPM>=0 && TURN_MIN_RPM<=TURN_MAX_RPM,
          "minimum turn RPM lies inside the single configured maximum");
    PID_init(&imu_pid,PID_POSITION,gains,TURN_MAX_RPM,0);
    for(unsigned i=0;i<2;i++){
        Run=0;Xreadangle.Yaw=yaws[i];fresh();
        check(Motor_TurnTo(0)==0 &&
              near(imu_pid.out,i==0?TURN_MIN_RPM:-TURN_MIN_RPM),
              "frozen near-target yaw commands minimum RPM toward the target in both directions");
        for(unsigned m=0;m<4;m++)
            check(near(motor_rpm[m],TURN_MIN_RPM) && motor_dir[m]==(i==0?0U:1U),
                  "all four wheels receive the minimum turn speed and correct direction");
    }
    imu_pid.Kp=0;PID_clear(&imu_pid);
    Run=0;Xreadangle.Yaw=-outside;fresh();
    check(Motor_TurnTo(0)==0 && near(imu_pid.out,-TURN_MIN_RPM),
          "zero PID output outside arrival band still requests correction toward target");
    Xreadangle.Yaw=-RUNMAP_SETTLE_YAW_DEG;fresh();
    check(Motor_TurnTo(0)==1 && near(imu_pid.out,0) && stopped(),
          "arrival zero is never raised to minimum RPM");
    imu_pid=saved;Run=0;
}
int main(void)
{
    float expected=37;
    PID_Ctrl_Init();simple_turn_tests();minimum_turn_tests();
    /* 用例目标必须大于当前到位阈值，不修改实车已调的RUNMAP_ARRIVAL_MM。 */
    set_test_legs(RUNMAP_ARRIVAL_MM+12.0f,70);Xreadangle.Yaw=expected;start_route();
    check(near(status().target_yaw_deg,37),"capture initial heading only once per KEY1 route");
    for(unsigned leg=0;leg<8;leg++){
        RunmapStatus before=status();
        float h=before.goal_heading_deg*(3.1415926536f/180.0f);
        float dx=before.goal_x_mm-before.x_mm,dy=before.goal_y_mm-before.y_mm;
        float forward=-sinf(h)*dx+cosf(h)*dy;
        float left=-cosf(h)*dx-sinf(h)*dy;
        /* 目标是全局点：测试替身也须给出两轴位移，不能每段固定只走16mm。 */
        advance_planar(forward-4.0f,left);settle_stopped_pose();tick+=201;update();update();
        expected=wrap_yaw(expected+90);
        check(status().state==RUNMAP_TURN && near(status().target_yaw_deg,expected),
              "turn uses planned target, never measured residual from preceding leg");
        Xreadangle.Yaw=wrap_yaw(expected-0.5f*RUNMAP_TURN_FINAL_YAW_DEG);host_yaw_rate=5;host_rate_enabled=0;update();
        check(status().state==RUNMAP_SETTLE&&stopped(),"angle arrival stops and starts feedback verification");
        uint32_t pause_start=tick;
        if(RUNMAP_POST_TURN_PAUSE_MS>0U){
            tick=pause_start+RUNMAP_POST_TURN_PAUSE_MS-1U;update();
            check(status().state==RUNMAP_SETTLE,"elapsed time alone cannot advance after a turn");
        }
        settle_stopped_pose();poll();update();update();
        check(status().state==RUNMAP_FORWARD && near(status().target_yaw_deg,expected),
              "following translation keeps planned target despite a residual within the configured band");
    }
    check(near(expected,37),"eight turns return planned heading to initial reference");
    stop_route();Xreadangle.Yaw=-44;start_route();
    check(near(status().target_yaw_deg,-44),"new KEY1 route captures new initial reference");
    stop_route();fresh();Run=0;
    check(Motor_Turn(INFINITY)<0 && stopped(),"invalid relative target cannot hang angle wrapping");
    printf("%u fixed heading checks, %u failures\n",checks,failures);
    return failures?1:0;
}
