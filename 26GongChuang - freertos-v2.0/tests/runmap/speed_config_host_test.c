/* 电脑专项回归：路线表决定基础速度，PID不再重复限制100RPM；不编进固件。 */
#define main legacy_regression_main
#include "runmap_host_test.c"
#undef main

/* 检查前后/横移完整经过真实PID、F1封包，并只发送一组四轮目标。 */
static void check_planar_speed(float forward,float left)
{
    float expected[4]={forward+left,forward-left,forward+left,forward-left};
    unsigned before=sends;
    Xreadangle.Yaw=0;fresh();HeadingHold_Start(0);
    check(HeadingHold_UpdatePlanar(forward,left)==HAL_OK,
          "finite base speed above 100 RPM is accepted by the heading layer");
    check(sends==before+4,"one planar update still sends exactly four F1 commands");
    for(unsigned m=0;m<4;m++){
        unsigned dir=expected[m]>=0 ? (m<2?1:0) : (m<2?0:1);
        check(near(motor_rpm[m],fabsf(expected[m]))&&motor_dir[m]==dir,
              "wheel speed and direction preserve the requested planar components");
    }
    HeadingHold_Stop();
}

/* 保留原航向修正上限：它不是重复限制基础速度，两者的含义不同。 */
static void correction_tests(void)
{
    float right,left;
    Xreadangle.Yaw=30;fresh();HeadingHold_Start(0);
    HeadingHold_UpdateForward(150);fresh();HeadingHold_UpdateForward(150);
    HeadingHold_GetWheelTargets(&right,&left);
    float correction=HeadingHold_GetCorrection();
    check(fabsf(correction)<=HEADING_HOLD_MAX_TURN_RPM &&
          near(right,150-correction)&&near(left,150+correction),
          "150 RPM base and unchanged heading correction compose without a second base-speed ceiling");
    fresh();HeadingHold_UpdateForward(20);
    check(fabsf(HeadingHold_GetCorrection())<=10.001f,
          "existing half-base-speed correction limit remains unchanged at low speed");
    HeadingHold_Stop();Xreadangle.Yaw=0;
}

/* 直接通过Runmap配置150RPM长段，验证起步、巡航、减速、到点和KEY2。 */
static void route_speed_tests(void)
{
    set_test_legs(5000,150);start_route();
    check(status().state==RUNMAP_FORWARD&&status().speed_rpm<150,
          "route accepts 150 RPM and still starts through the trapezoid ramp");
    for(unsigned i=0;i<100;i++){poll();update();}
    check(status().state==RUNMAP_FORWARD&&near(status().speed_rpm,150),
          "long leg reaches its table-defined 150 RPM instead of stopping at 100");
    /* 用现有减速度构造125RPM制动点，避免调大减速度后500mm仍可150RPM巡航的旧假设。 */
    float unit=CHASSIS_WHEEL_DIAMETER_MM*3.1415926536f/60.0f;
    float remaining=RUNMAP_ARRIVAL_MM+(125*unit)*(125*unit)/(2*RUNMAP_DECEL_MM_S2);
    advance(5000-remaining);
    for(unsigned i=0;i<90;i++){poll();update();}
    check(status().state==RUNMAP_FORWARD&&status().speed_rpm>100&&status().speed_rpm<150,
          "remaining-distance deceleration above 100 RPM is not rejected by a duplicate ceiling");
    advance(remaining-RUNMAP_ARRIVAL_MM+1);
    check(status().state==RUNMAP_SETTLE&&stopped(),"arrival still sends all four wheels zero");
    stop_route();start_route();Runmap_RequestStop();update();
    check(status().state==RUNMAP_STOPPED&&stopped(),"KEY2 still cancels a high-speed configured leg");
    stop_route();
}

/* 删除重复速度上限不意味着接受NaN/无穷大或把非法目标发给驱动器。 */
static void invalid_number_tests(void)
{
    const float invalid[]={0,-1,INFINITY,NAN};
    for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);i++){
        set_test_legs(1000,invalid[i]);Runmap_RequestStart();update();
        check(status().state==RUNMAP_STOPPED&&stopped(),
              "route still rejects nonpositive or nonfinite base speed");
        stop_route();
    }
    Xreadangle.Yaw=0;fresh();HeadingHold_Start(0);
    check(HeadingHold_UpdateForward(INFINITY)!=HAL_OK&&stopped(),
          "heading layer rejects infinity rather than treating FLT_MAX as a tunable speed limit");
    fresh();HeadingHold_Start(0);
    check(HeadingHold_UpdatePlanar(0,NAN)!=HAL_OK&&stopped(),"planar heading rejects NaN");
}

int main(void)
{
    PID_Ctrl_Init();
    check_planar_speed(150,0);check_planar_speed(-150,0);
    check_planar_speed(0,150);check_planar_speed(0,-150);
    correction_tests();route_speed_tests();invalid_number_tests();
    check(position_commands==0&&spacing_errors==0,
          "high-speed acceptance preserves speed mode and protocol packet spacing");
    printf("%u speed configuration checks, %u failures; software only, no physical speed guarantee\n",checks,failures);
    return failures?1:0;
}
