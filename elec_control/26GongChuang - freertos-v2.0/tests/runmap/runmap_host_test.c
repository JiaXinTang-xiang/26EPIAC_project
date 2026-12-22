/* 电脑回归，不加入Keil。模拟CAN接收，但编译真实F1驱动、位置解析、航向/角度环及跑图。 */
#include "Runmap_task.h"
#include "Stepcontrol_task.h"
#include <limits.h>
#include "jy62_feedback.h"

CAN_HandleTypeDef hcan1;
HostAngle Xreadangle;
uint8_t JY62_AngleValid = 1;
uint32_t JY62_LastAngleTick;
static uint32_t tick;
static uint32_t host_imu_sequence;
static float host_yaw_rate;
static uint8_t host_rate_enabled=1; // 电脑注入：角速度无新数据不应阻止简化角度环
static int32_t encoder[4];
static float motor_rpm[4];
static uint8_t motor_dir[4], auto_reply = 1, fail_send;
/* 故障注入仅供电脑回归：指定某轮持续发送失败，验证恢复后的补发。 */
static uint8_t fail_zero_addr, fail_move_addr;
static unsigned zero_attempts[4], move_attempts[4];
static uint8_t stop_on_next_move;
static uint8_t query_during_move;
static uint8_t last_query_addr;
static uint32_t wire_delay_ms, wire_done_tick;
static uint8_t wire_pending, sent_once;
static unsigned spacing_errors;
static HAL_StatusTypeDef nested_query_result;
/* 在运动任务让出CPU时注入一次反馈查询，重现两任务争用发送间隔。 */
static uint8_t feedback_during_post_delay;
static HAL_StatusTypeDef yielded_query_result;
static unsigned checks, failures, sends, queries, position_commands, turn_commands;
static char lines[5][32];
static FILE *frames;

static void check(int ok, const char *name)
{
    checks++; if (!ok) failures++;
    printf("%s %s\n", ok ? "PASS" : "FAIL", name);
}
static int near(float a, float b) { return fabsf(a-b) < 0.04f; }
uint32_t HAL_GetTick(void) { return tick; }
TickType_t xTaskGetTickCount(void) { return tick; }
int xTaskGetSchedulerState(void) { return taskSCHEDULER_RUNNING; }
void vTaskDelay(TickType_t period)
{
    if (feedback_during_post_delay && period == pdMS_TO_TICKS(2U))
    {
        feedback_during_post_delay = 0U;
        yielded_query_result = StepMotor_ReadPosition_Request(2U);
    }
    tick += period;
}
void HAL_Delay(uint32_t ms) { tick += ms; }
void vTaskDelayUntil(TickType_t *last, TickType_t period) { *last += period; tick = *last; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h)
{ (void)h; return wire_pending && (int32_t)(wire_done_tick-tick)>0 ? 0U : 3U; }
HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef *h, uint32_t n) { (void)h;(void)n;return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t n) { (void)h;(void)n;return HAL_OK; }
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h, uint32_t n) { (void)h;(void)n;return 0; }
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t n, CAN_RxHeaderTypeDef *head, uint8_t *d)
{ (void)h;(void)n;(void)head;(void)d;return HAL_ERROR; }

static void reply_position(uint8_t addr, int32_t pos, int interleave_ack)
{
    CAN_Message_t first={0}, tail={0}, ack={0};
    uint32_t bits=(uint32_t)pos;
    first.id=tail.id=0x2100U+addr;
    first.is_extended=tail.is_extended=1;
    first.dlc=8; tail.dlc=2;
    first.data[0]=0xC5; first.data[1]=addr; first.data[2]=0x2A; first.data[3]=1;
    for (unsigned i=0;i<4;i++) first.data[4+i]=(uint8_t)(bits>>(24-8*i));
    for (unsigned i=0;i<8;i++) tail.data[0]+=first.data[i];
    tail.data[1]=0x5C;
    StepMotor_ParseReply(&first);
    if (interleave_ack)
    { ack.dlc=5; ack.data[0]=0xC5; ack.data[2]=0xF1; StepMotor_ParseReply(&ack); }
    StepMotor_ParseReply(&tail);
}

HAL_StatusTypeDef CAN_Driver_SendExtendedData(uint32_t id,const uint8_t *d,uint32_t len,uint32_t timeout)
{
    (void)timeout;
    if (sent_once && (uint32_t)(tick-wire_done_tick)<3U) spacing_errors++;
    sent_once=1; wire_pending=1; wire_done_tick=tick+wire_delay_ms;
    if (len==5 && d[2]==0x2A)
    {
        queries++;
        last_query_addr=d[1];
        if (auto_reply) reply_position(d[1],encoder[d[1]-1],1);
    }
    if (len==13 && d[2]==0xF3) position_commands++;
    if (len==11 && d[2]==0xF1)
    {
        uint32_t bits=((uint32_t)d[5]<<24)|((uint32_t)d[6]<<16)|((uint32_t)d[7]<<8)|d[8];
        float rpm;
        memcpy(&rpm,&bits,sizeof(rpm));
        sends++;
        if (query_during_move)
        {
            query_during_move=0;
            nested_query_result=StepMotor_ReadPosition_Request(4);
        }
        if (d[4]==1) turn_commands++;
        if (rpm==0.0f) zero_attempts[d[1]-1]++;
        else move_attempts[d[1]-1]++;
        if (fail_send) { fail_send=0; return HAL_ERROR; }
        if ((rpm==0.0f && d[1]==fail_zero_addr) ||
            (rpm>0.0f && d[1]==fail_move_addr)) return HAL_ERROR;
        motor_rpm[d[1]-1]=rpm; motor_dir[d[1]-1]=d[3];
        if(rpm>0 && stop_on_next_move) { stop_on_next_move=0; Runmap_RequestStop(); }
        if (id!=0x1001 || d[0]!=0xC5 || d[10]!=0x5C || d[1]<1 || d[1]>4)
            check(0,"speed command framing remains unchanged");
    }
    return HAL_OK;
}
void OLED_show_line(uint8_t row,const char *s)
{
    check(row<5 && strlen(s)<=21,"OLED row fits 21 columns and 5 rows");
    if (row<5) snprintf(lines[row],sizeof(lines[row]),"%s",s);
}
static void screen(void)
{
    Stepcontrol_OLED_Render();
    if(frames) for(unsigned i=0;i<5;i++) fprintf(frames,"%s\n",lines[i]);
}
static RunmapStatus status(void) { RunmapStatus s; Runmap_GetStatus(&s); return s; }
static int stopped(void)
{ return near(motor_rpm[0],0)&&near(motor_rpm[1],0)&&near(motor_rpm[2],0)&&near(motor_rpm[3],0); }
static void fresh(void) { JY62_AngleValid=1; JY62_LastAngleTick=tick;host_imu_sequence++; }
static IMUBootCalState host_boot_cal_state = IMU_BOOT_READY;
IMUBootCalState IMU_GetBootCalState(void) { return host_boot_cal_state; }
void JY62_GetFeedback(JY62Feedback *f)
{
    f->yaw_deg=Xreadangle.Yaw; f->rate_deg_s=host_yaw_rate;
    f->angle_tick_ms=f->rate_tick_ms=JY62_LastAngleTick;
    f->angle_sequence=host_imu_sequence;
    f->rate_sequence=host_rate_enabled ? host_imu_sequence : 0U;
}
static void poll(void)
{ for(unsigned i=0;i<40;i++){tick+=2;fresh();Stepcontrol_FeedbackPoll();} }
static void update(void) { fresh();Runmap_Update(); }
/* 注入实际发布的新轮位置批次和新航向，模拟零速后停止滑行。 */
void settle_stopped_pose(void)
{
    for (unsigned i = 0; i < RUNMAP_SETTLE_SAMPLES + 3U && status().state == RUNMAP_SETTLE; ++i)
    {
        poll();
        update();
    }
}

static void advance(float mm)
{
    int32_t n=(int32_t)lroundf(mm*51200.0f/(80.0f*3.1415926536f));
    for(unsigned i=0;i<4;i++) encoder[i]=(int32_t)((uint32_t)encoder[i]+(uint32_t)(i<2 ? -n:n));
    poll();update();
}
/* 模拟外力让车体相对车头横移，检查地图纠偏在轮速指令上的真实符号。 */
static void shift_left(float mm)
{
    int32_t n=(int32_t)lroundf(mm*CHASSIS_ENCODER_COUNTS_PER_TURN/
                              (CHASSIS_WHEEL_DIAMETER_MM*3.1415926536f));
    encoder[0]-=n;encoder[1]+=n;encoder[2]+=n;encoder[3]-=n;
    poll();update();
}
static void stop_route(void) { Runmap_RequestStop();update();tick+=201;update(); }
static void start_route(void)
{
    poll();Runmap_RequestStart();update();poll();update();tick+=20;update();
    check(status().state==RUNMAP_FORWARD,"KEY1 starts a fresh distance-controlled straight leg");
}

/* 仅电脑用例按固定点表独立计算有符号段长；板子代码不调用这些替身辅助函数。 */
float test_leg_distance(const RunmapLeg *legs,unsigned index,RunmapPointId start_id)
{
    RunmapPoint from=runmap_points[index?legs[index-1].point:start_id];
    RunmapPoint to=runmap_points[legs[index].point];
    double h=180.0; // 两条实车路线的起步航向现在均朝下。
    for(unsigned i=0;i<index;i++)h-=legs[i].turn_deg;
    h*=3.141592653589793/180.0;
    double dx=to.x_mm-from.x_mm,dy=to.y_mm-from.y_mm;
    double axis_x=legs[index].axis==RUNMAP_LONGITUDINAL?-sin(h):-cos(h);
    double axis_y=legs[index].axis==RUNMAP_LONGITUDINAL?cos(h):-sin(h);
    return (float)copysign(hypot(dx,dy),dx*axis_x+dy*axis_y);
}

/* 为单段规划/故障用例配置首个目标；不保留另一套板上距离参数。 */
void set_first_test_leg(RunmapAxis axis,float distance,float rpm,float turn,uint32_t dwell,const char *label)
{
    RunmapPointId id=runmap_route[0].point;
    RunmapPoint start=runmap_points[RUNMAP_POINT_START2];
    runmap_points[id]=(RunmapPoint){start.x_mm+(axis==RUNMAP_LATERAL?distance:0),
                                   start.y_mm-(axis==RUNMAP_LONGITUDINAL?distance:0)};
    runmap_route[0]=(RunmapLeg){axis,id,rpm,turn,dwell,label};
}

/* 仅电脑用例临时填写四个固定角点，重复引用以验证连续转弯；板上没有测试路线。 */
static void set_test_legs(float distance, float rpm)
{
    const RunmapPointId ids[]={RUNMAP_POINT_NE,RUNMAP_POINT_QR,RUNMAP_POINT_SW,RUNMAP_POINT_SE};
    RunmapPoint p=runmap_points[RUNMAP_POINT_START2];
    runmap_points[ids[0]]=(RunmapPoint){p.x_mm,p.y_mm-distance};
    runmap_points[ids[1]]=(RunmapPoint){p.x_mm+distance,p.y_mm-distance};
    runmap_points[ids[2]]=(RunmapPoint){p.x_mm+distance,p.y_mm};
    runmap_points[ids[3]]=p;
    for(unsigned i=0;i<runmap_route_count;i++)
        runmap_route[i]=(RunmapLeg){RUNMAP_LONGITUDINAL,ids[i%4],rpm,-90,200,"CHECK"};
    check(near(test_leg_distance(runmap_route,0,RUNMAP_POINT_START2),distance),
          "computer fixture expresses its original test distance through independent fixed points");
}

static void driver_and_collection_tests(void)
{
    StepMotorPositionSample a,b;
    StepcontrolPositionBatch batch;
    check(StepMotor_GetPositionSample(1,&a)==HAL_BUSY,"no position is not treated as measured zero");
    check(StepMotor_GetPositionSample(0,&a)==HAL_ERROR &&
          StepMotor_GetPositionSample(1,NULL)==HAL_ERROR,"position snapshot validates arguments");
    /* C5+01+2A+01+D4的校验低字节正好为C5，不能误当新帧头。 */
    reply_position(1,212,1);
    check(StepMotor_GetPositionSample(1,&a)==HAL_OK && a.position==212,
          "position tail checksum C5 and interleaved short ACK are accepted");
    reply_position(1,-123456,1);StepMotor_GetPositionSample(1,&b);
    check(b.position==-123456 && b.sequence==a.sequence+1,"complete replies increment the per-wheel sequence");
    unsigned before=sends;
    poll();
    check(Stepcontrol_GetPositionBatch(&batch)==HAL_OK && batch.number>0,
          "collector publishes only a complete four-wheel position batch");
    check(sends==before,"feedback collector does not send motor movement commands");
    auto_reply=0;poll();Stepcontrol_GetPositionBatch(&batch);
    uint32_t number=batch.number;
    tick+=31;Stepcontrol_FeedbackPoll();
    Stepcontrol_GetPositionBatch(&batch);
    check(batch.number==number,"missing position reply cannot publish a mixed old/new batch");
    auto_reply=1;poll();poll();Stepcontrol_GetPositionBatch(&batch);
    check(batch.number>number,"communication retry restores position sampling without a motion timeout");
}

static void heading_regression(void)
{
    pid_type_def reference;
    const float yaw[]={0,-0.05f,-0.11f,-2,-2,2,2,-180,179,-179};
    /* 核对控制器使用配置的P/D和固定为0的I。 */
    check(near(heading_hold_params[0],HEADING_HOLD_KP)&&
          heading_hold_params[1]==0.0f&&near(heading_hold_params[2],HEADING_HOLD_KD)&&
          near(imu_params[0],TURN_KP)&&imu_params[1]==0.0f&&near(imu_params[2],TURN_KD),
          "heading and turn use configured PD gains with no integral gain");
    Xreadangle.Yaw=0;fresh();HeadingHold_Start(0);
    PID_init(&reference,PID_POSITION,heading_hold_params,
             HEADING_HOLD_MAX_TURN_RPM,0.0f);
    for(unsigned i=0;i<sizeof(yaw)/sizeof(yaw[0]);i++)
    {
        float error=-yaw[i];
        Xreadangle.Yaw=yaw[i];fresh();
        /* 固定修正上限调大后，70RPM测试仍受比例上限约束；参考模型使用同一合成限幅。 */
        reference.max_out=fminf(70*HEADING_HOLD_CORRECTION_RATIO,HEADING_HOLD_MAX_TURN_RPM);
        float expected=PID_calc(&reference,0,error);
        if(fabsf(error)<=HEADING_HOLD_DEADBAND_DEG) expected=0;
        HeadingHold_UpdateForward(70);
        check(near(HeadingHold_GetCorrection(),expected)&&near(motor_rpm[0],70-expected)&&
              near(motor_rpm[2],70+expected),"original heading PID and wheel allocation regression");
    }
    HeadingHold_Start(179);Xreadangle.Yaw=-179;HeadingHold_UpdateForward(70);
    check(near(HeadingHold_GetError(),-2),"heading wraps correctly across positive/negative 180 degrees");
    HeadingHold_Stop();Xreadangle.Yaw=0;fresh();
}

static void route_tests(void)
{
    set_test_legs(500,70);
    start_route();screen();
    runmap_points[runmap_route[0].point].y_mm+=200;update();
    check(near(status().target_mm,500),"a running leg keeps its latched distance target");
    runmap_points[runmap_route[0].point].y_mm-=200;
    check(motor_dir[0]==1&&motor_dir[1]==1&&motor_dir[2]==0&&motor_dir[3]==0,
          "forward direction codes remain 1/1/0/0");
    float heading=status().target_yaw_deg;
    Xreadangle.Yaw=heading-2;Runmap_RequestStart();update();update();
    check(near(status().target_yaw_deg,heading)&&near(HeadingHold_GetError(),2),
          "KEY1 while running cannot reset the current leg or heading");
    Xreadangle.Yaw=heading;
    advance(100);screen();
    check(fabsf(status().distance_mm-100)<0.02f && status().speed_rpm>0&&status().speed_rpm<70,
          "normalized four-wheel distance and gradual startup remain independent");
    /* 固定位置输入只用于检查规划器斜率/上限，不代表实车不动还能达到巡航。 */
    for(unsigned i=0;i<40;i++){poll();update();}
    check(near(status().speed_rpm,70),"long-enough acceleration can reach the configured cruise ceiling");
    /* 根据现有减速度选择制动区探针，不把旧200mm/s^2、5mm到点值写死在用例里。 */
    float unit=CHASSIS_WHEEL_DIAMETER_MM*3.1415926536f/60.0f;
    float brake_remaining=RUNMAP_ARRIVAL_MM+(70*unit)*(70*unit)/(8*RUNMAP_DECEL_MM_S2);
    advance(500-brake_remaining-status().distance_mm);screen();
    check(status().speed_rpm>RUNMAP_APPROACH_RPM&&status().speed_rpm<70,
          "remaining-distance brake envelope reduces the commanded speed");
    float creep_remaining=RUNMAP_ARRIVAL_MM+
                          (RUNMAP_APPROACH_RPM*unit)*(RUNMAP_APPROACH_RPM*unit)/(4*RUNMAP_DECEL_MM_S2);
    advance(500-creep_remaining-status().distance_mm);
    for(unsigned i=0;i<40;i++){poll();update();}
    screen();
    /* 到点前沿目标X/Y方向收尾，同时保留原梯形规划的渐进减速。 */
    check(near(status().speed_rpm,RUNMAP_APPROACH_RPM),
          "final XY approach settles gradually to the configured creep RPM");
    uint32_t legs=status().completed_legs;
    advance(creep_remaining-RUNMAP_ARRIVAL_MM+1);screen();
    check(status().state==RUNMAP_SETTLE&&stopped()&&status().completed_legs==legs,
          "distance arrival sends four-wheel zero and waits for new feedback");
    advance(2);settle_stopped_pose();screen();
    check(status().state==RUNMAP_PAUSE&&status().completed_legs==legs+1,
          "settled feedback records a reached waypoint");
    check(fabsf(status().final_mm-(500-RUNMAP_ARRIVAL_MM+3))<0.03f,
          "final estimate includes encoder motion during the short stop pause");
    tick+=201;update();screen();
    check(status().state==RUNMAP_TURN&&Run==0,"pause hands control to the unchanged turn controller");
    unsigned before=turn_commands;
    update();
    screen();
    check(strstr(lines[0]," U:")!=NULL,"OLED shows rotational output while the route is turning");
    check(turn_commands==before+4&&Run==1,"turn calls fixed-target Motor_TurnTo once per cycle");
    Xreadangle.Yaw=heading+90;update();screen();
    check(status().state==RUNMAP_SETTLE&&stopped(),"original -90 turn stops before the next forward leg");
    settle_stopped_pose();poll();update();update();screen();
    check(status().state==RUNMAP_FORWARD&&fabsf(status().distance_mm)<0.01f&&
          near(status().target_yaw_deg,heading+90),"next map leg resets distance and locks the new post-turn heading");
    unsigned one_cycle=sends;update();
    check(sends==one_cycle+4,"a forward control cycle sends exactly one four-wheel group");
    check(position_commands==0,"entire running route uses F1 speed mode, never F3 position mode");
    Runmap_RequestStop();Runmap_RequestStart();update();screen();
    check(status().state==RUNMAP_STOPPED&&stopped(),"KEY2 dominates KEY1 and stops all four wheels");
    tick+=201;update();
    start_route();advance(-20);
    check(status().distance_mm<0&&status().state==RUNMAP_FORWARD,
          "backward encoder movement is not mistaken for forward arrival");
    tick+=60000;update();
    check(status().state==RUNMAP_FORWARD,"no extra distance-independent motion timeout was introduced");
    check(stopped() && near(status().speed_rpm,0),
          "stale feedback pauses with zero speed instead of continuing on an old distance");
    poll();update();
    fail_send=1;update();
    check(status().state==RUNMAP_STOPPED&&stopped(),"existing heading CAN failure stop still works");
    stop_route();
}

static void xy_correction_tests(void)
{
    set_test_legs(500,70);Xreadangle.Yaw=0;fresh();start_route();
    shift_left(-30.0f); // 车头朝下，车身右侧对应地图X减小。
    check(status().x_mm<2221.0f && motor_rpm[0]>motor_rpm[1] &&
          motor_rpm[2]>motor_rpm[3],
          "global XY feedback commands left correction after a rightward offset");
    shift_left(60.0f); // 越过原线到左侧，应反向回线
    check(status().x_mm>2279.0f && motor_rpm[0]<motor_rpm[1] &&
          motor_rpm[2]<motor_rpm[3],
          "global XY feedback reverses correction after a leftward offset");
    stop_route();
}

static void wrap_and_stop_tests(void)
{
    for(unsigned i=0;i<4;i++) encoder[i]=i<2?INT32_MIN+50:INT32_MAX-50;
    poll();start_route();advance(100);
    check(fabsf(status().distance_mm-100)<0.02f,"signed encoder wrap still gives the small correct distance");
    /* 电脑小段目标跟随当前到位阈值，不要求把实车参数回填到旧值。 */
    stop_route();Xreadangle.Yaw=0;set_test_legs(RUNMAP_ARRIVAL_MM+12.0f,70);start_route();advance(16);
    settle_stopped_pose();tick+=201;update();update();
    check(status().state==RUNMAP_TURN,"short test distance still reaches the turn state");
    Runmap_RequestStop();update();unsigned before=turn_commands;tick+=500;update();screen();
    check(status().state==RUNMAP_STOPPED&&turn_commands==before&&stopped(),
          "KEY2 during turning prevents the route from automatically continuing");
    start_route();
    check(near(status().distance_mm,0),"KEY1 after stopping begins a new forward leg, not the interrupted turn");
    stop_on_next_move=1;update();update();
    check(status().state==RUNMAP_STOPPED&&stopped(),"KEY2 received during a CAN send is handled next cycle");
    stop_route();
}

/* 回归旧起点、跨WAIT半批、丢反馈恢复、连续地图段和协议发送间隔。 */
static void origin_and_feedback_tests(void)
{
    StepcontrolPositionBatch before, batch;
    float start_yaw;
    set_test_legs(800,70);
    Xreadangle.Yaw=0;start_route();
    for(unsigned leg=0;leg<8;leg++)
    {
        /* 模拟每段到达固定点，避免把上一段纵向余量带到下一段横向。 */
        advance(800);settle_stopped_pose();
        check(status().state==RUNMAP_PAUSE && fabsf(status().final_mm-800)<0.03f &&
              near(status().final_target_mm,800),"eight successive legs each stop near 800, not 1600/3200");
        tick+=201;update();update();poll();
        Stepcontrol_GetPositionBatch(&before);
        auto_reply=0;
        /* 四轮理想转动的前进平均量为零；下一段不能拿这里的旧批次作为原点。 */
        for(unsigned i=0;i<4;i++) encoder[i]-=50000;
        Xreadangle.Yaw+=90;if(Xreadangle.Yaw>180)Xreadangle.Yaw-=360;
        update();tick+=201;update();update();
        Stepcontrol_GetPositionBatch(&batch);
        check(status().state==RUNMAP_SETTLE && batch.number==before.number && stopped(),
              "after turn no new feedback keeps the vehicle stopped in SETTLE");
        auto_reply=1;settle_stopped_pose();poll();update();update();
        check(status().state==RUNMAP_FORWARD && near(status().distance_mm,0),
              "fresh post-turn four-wheel round establishes a zero new-leg distance");
    }
    stop_route();

    /* 让ID1先在进入WAIT前查询，余下三轮在WAIT后完成；整批仍必须拒绝。 */
    auto_reply=1;
    for(unsigned i=0;i<100;i++)
    {
        tick+=2;fresh();Stepcontrol_FeedbackPoll();
        Stepcontrol_GetPositionBatch(&before);
        if(last_query_addr==1 && (uint32_t)(tick-wire_done_tick)==0U)break;
    }
    tick+=1;Runmap_RequestStart();update();
    for(unsigned i=0;i<100;i++)
    {
        tick+=2;fresh();Stepcontrol_FeedbackPoll();
        Stepcontrol_GetPositionBatch(&batch);
        if(batch.number!=before.number)break;
    }
    update();
    check(status().state==RUNMAP_WAIT,"a round started before WAIT is rejected even when it completes after WAIT");
    poll();update();update();
    check(status().state==RUNMAP_FORWARD,"a wholly post-WAIT round can start the leg");
    stop_route();

    Xreadangle.Yaw=0;start_route();advance(600);start_yaw=status().target_yaw_deg;
    auto_reply=0;
    for(unsigned i=0;i<50;i++)
    {
        float mm=(motor_rpm[0]+motor_rpm[1]+motor_rpm[2]+motor_rpm[3]) *
                 0.25f*(80.0f*3.1415926536f)/60.0f*0.02f;
        int32_t count=(int32_t)lroundf(mm*51200/(80.0f*3.1415926536f));
        for(unsigned m=0;m<4;m++)encoder[m]+=m<2?-count:count;
        tick+=12;fresh();Stepcontrol_FeedbackPoll();update();
    }
    check(status().state==RUNMAP_FORWARD && stopped() && near(status().distance_mm,600),
          "lost feedback pauses this leg, not full-speed travel toward 1600/3200");
    check(status().drive_phase==RUNMAP_DRIVE_FEEDBACK_WAIT && status().feedback_waits==1U,
          "a sustained dropout is recorded as one feedback wait");
    auto_reply=1;poll();update();tick+=RUNMAP_CONTROL_PERIOD_MS;update();
    float resumed=status().distance_mm;
    check(resumed>600 && resumed<800 && status().speed_rpm>0 &&
          near(status().target_yaw_deg,start_yaw),
          "feedback recovery keeps original distance origin and heading, including coasting counts");
    check(status().speed_rpm<=RUNMAP_ACCEL_MM_S2*0.05f/
          (CHASSIS_WHEEL_DIAMETER_MM*3.1415926536f/60.0f)+0.1f,
          "feedback recovery restarts the acceleration ramp rather than restoring the previous high speed");
    advance(796-resumed);
    check(status().state==RUNMAP_SETTLE && fabsf(status().final_mm-796)<0.05f,
          "after a feedback pause total leg distance is still about 800");
    stop_route();start_route();auto_reply=0;tick+=250;update();
    Runmap_RequestStop();update();auto_reply=1;poll();update();
    check(status().state==RUNMAP_STOPPED && stopped(),"KEY2 during feedback pause cannot auto-restart on recovery");

    /* 等实际发送完成后才开始间隔，查询不能插入一条分包运动指令之中。 */
    wire_delay_ms=0;fresh();
    query_during_move=1;
    StepMotor_SpeedMode_Run(1,1,3,0);
    check(nested_query_result==HAL_BUSY,"a query cannot interleave with a complete motor movement packet");
    wire_delay_ms=2;
    StepMotor_SpeedMode_Run(1,1,3,0);
    check(StepMotor_ReadPosition_Request(1)==HAL_OK,"query reserves the free sender and waits for the protocol gap");
    tick+=4;
    check(StepMotor_ReadPosition_Request(1)==HAL_OK,"query retries after protocol gap");
    wire_delay_ms=0;tick+=5;
    feedback_during_post_delay=1U;
    yielded_query_result=HAL_ERROR;
    StepMotor_SpeedMode_Run(1,1,3,20.0f);
    check(feedback_during_post_delay==0U && yielded_query_result==HAL_OK && last_query_addr==2U,
          "feedback can transmit during a movement task's post-send delay");
    feedback_during_post_delay=0U;
    check(spacing_errors==0,"all motion, stop, speed-read and position-read commands respect the same wire gap");

    /* 毫秒计数器跨过UINT32_MAX后仍可以建立新原点。 */
    tick=UINT32_MAX-20U;wire_pending=0;sent_once=0;
    start_route();
    check(status().state==RUNMAP_FORWARD && near(status().distance_mm,0),
          "post-WAIT origin timestamps also work across the millisecond wrap");
    stop_route();
}

static void nudge_tests(void)
{
    uint8_t result;
    Runmap_RequestStop();
    update();
    Runmap_RequestNudge(21, 1, 4);
    update();
    check(!stopped() && Runmap_NudgeStatus(&result) == 21 && result == 0,
          "stationary chassis executes a bounded forward nudge");
    tick += 160; update();
    check(stopped() && Runmap_NudgeStatus(&result) == 21 && result == 0,
          "wheel stop precedes the nudge completion acknowledgement");
    tick += RUNMAP_POST_TURN_PAUSE_MS; update();
    check(Runmap_NudgeStatus(&result) == 21 && result == 1, "settled nudge reports completion");
    Runmap_RequestNudge(21, 2, 4);
    update();
    check(stopped(), "a duplicate nudge does not move the chassis");
    Runmap_RequestNudge(22, 3, 4);
    update();
    Runmap_StopNudge(22);
    update();
    tick += RUNMAP_POST_TURN_PAUSE_MS; update();
    check(stopped() && Runmap_NudgeStatus(&result) == 22 && result == 4, "matching stop cancels a nudge");

    host_boot_cal_state = IMU_BOOT_FAILED;
    JY62_AngleValid = 0U;
    check(Runmap_CanNudge(), "bench nudge is available after IMU calibration failure");
    Runmap_RequestNudge(23, 3, 4);
    Runmap_Update();
    check(!stopped() && Runmap_NudgeStatus(&result) == 23 && result == 0,
          "bench nudge sends wheel speeds without angle feedback");
    tick += 160; Runmap_Update();
    tick += RUNMAP_POST_TURN_PAUSE_MS; Runmap_Update();
    check(stopped() && Runmap_NudgeStatus(&result) == 23 && result == 1,
          "bench nudge stops and acknowledges without angle feedback");
    check(RUNMAP_NUDGE_TRANSLATION_RPM > RUNMAP_APPROACH_RPM &&
          RUNMAP_NUDGE_ROTATION_RPM > RUNMAP_TURN_TRIM_RPM,
          "bench speeds are independent from route finishing speeds");
    Runmap_RequestNudge(24, 1, 4);
    Runmap_Update();
    check(near(motor_rpm[0], RUNMAP_NUDGE_TRANSLATION_RPM), "bench forward uses configured wheel speed");
    tick += 160; Runmap_Update();
    tick += RUNMAP_POST_TURN_PAUSE_MS; Runmap_Update();
    Runmap_RequestNudge(25, 5, 4);
    Runmap_Update();
    check(near(motor_rpm[0], RUNMAP_NUDGE_ROTATION_RPM), "bench rotation uses configured wheel speed");
    Runmap_StopNudge(25);
    Runmap_Update();
    tick += RUNMAP_POST_TURN_PAUSE_MS; Runmap_Update();
    check(stopped() && Runmap_NudgeStatus(&result) == 25 && result == 4,
          "bench rotation can still be stopped at the increased wheel speed");
    Runmap_StartDrive(26, 0);
    Runmap_SetDriveSpeed(26, 50, 0, 0);
    Runmap_Update();
    check(near(motor_rpm[0], RUNMAP_NUDGE_TRANSLATION_RPM / 2) &&
          Runmap_NudgeStatus(&result) == 26 && result == 0, "continuous drive consumes latest speed");
    Runmap_SetDriveSpeed(26, 50, 0, 50);
    Runmap_Update();
    check(near(motor_rpm[0], 11.0f) && near(motor_rpm[2], 1.0f) &&
          motor_dir[0] == 1U && motor_dir[2] == 1U,
          "continuous drive applies forward and counterclockwise motion in one cycle");
    Runmap_SetDriveSpeed(26, 100, 100, 100);
    Runmap_Update();
    check(near(motor_rpm[0], RUNMAP_NUDGE_ROTATION_RPM) &&
          near(motor_rpm[2], 2.0f * RUNMAP_NUDGE_ROTATION_RPM / 22.0f),
          "combined wheel speeds scale proportionally at the debug limit");
    for (unsigned i = 0; i < 6; ++i)
    {
        tick += 70;
        Runmap_SetDriveSpeed(26, 25, 25, 0);
        Runmap_Update();
    }
    check(!stopped() && Runmap_NudgeStatus(&result) == 26 && result == 0,
          "speed refresh continues past the old short step duration");
    Runmap_FinishDrive(26);
    Runmap_SetDriveSpeed(26, 100, 0, 0);
    Runmap_Update();
    tick += RUNMAP_POST_TURN_PAUSE_MS; Runmap_Update();
    check(stopped() && Runmap_NudgeStatus(&result) == 26 && result == 1,
          "finishing drive stops before reporting completion");
    Runmap_StartDrive(27, 0);
    Runmap_SetDriveSpeed(27, 0, 0, 50);
    Runmap_Update();
    check(near(motor_rpm[0], RUNMAP_NUDGE_ROTATION_RPM / 2), "continuous rotation uses signed speed");
    tick += RUNMAP_DRIVE_LEASE_MS; Runmap_Update();
    tick += RUNMAP_POST_TURN_PAUSE_MS; Runmap_Update();
    check(stopped() && Runmap_NudgeStatus(&result) == 27 && result == 4,
          "missing speed frames stops continuous drive");
    host_boot_cal_state = IMU_BOOT_READY;
    fresh();
}

int main(void)
{
    set_test_legs(500,70); // 用地图段验证基础功能；正式19段地图在独立用例验证
    frames=fopen("tests/runmap/oled-frames.txt","w");
    check(frames!=NULL,"open generated OLED test pages");
    PID_Ctrl_Init();screen();
    check(status().state==RUNMAP_READY&&sends==0,"power-on waits for KEY1 without motor commands");
    check(!strcmp(lines[0],"HWT101 NO DATA") && strstr(lines[3],"AGE:----")!=NULL,
          "idle OLED shows absence of IMU data instead of invented pose");
    Xreadangle.Yaw=-180;host_yaw_rate=-2000;host_imu_sequence=UINT32_MAX;
    JY62_LastAngleTick=0;tick=12000;screen();
    check(strstr(lines[1],"-180.00") && strstr(lines[2],"-2000.0") &&
          strstr(lines[3],"9999ms") && strstr(lines[4],"4294967295"),
          "idle IMU page fits extreme signs, stale age, sequence and frequency fields");
    Xreadangle.Yaw=0;host_yaw_rate=0;host_imu_sequence=0;tick=0;fresh();
    host_boot_cal_state=IMU_BOOT_WAIT_ARM;
    Runmap_RequestStart();update();screen();
    check(status().state==RUNMAP_READY && sends==0 && !strcmp(lines[0],"IMU WAIT ARM"),
          "waiting for the arm keeps the chassis idle and shows the wait reason");
    host_boot_cal_state=IMU_BOOT_VERIFY;
    Runmap_RequestStart();update();screen();
    check(status().state==RUNMAP_READY && sends==0 && !strcmp(lines[0],"IMU CHECK"),
          "local start is discarded during boot verification");
    check(!Runmap_RequestArmStart(RUNMAP_ROUTE_START2),"coordinated start is rejected before boot calibration passes");
    host_boot_cal_state=IMU_BOOT_READY;
    update();
    check(status().state==RUNMAP_READY && sends==0,"boot-ready does not replay a previous start request");
    Runmap_RequestStart();update();screen();
    check(status().state==RUNMAP_WAIT&&sends==0,"first distance leg waits for actual encoder origin");
    Runmap_RequestStop();update();tick+=201;update();
    driver_and_collection_tests();heading_regression();route_tests();xy_correction_tests();wrap_and_stop_tests();
    set_test_legs(1000000,70);start_route();advance(1000000);screen();
    check(strstr(lines[1],"---")!=NULL,"map coordinate overflow uses dashes, not clipped digits");
    stop_route();origin_and_feedback_tests();nudge_tests();if(frames)fclose(frames);
    printf("%u checks, %u failures; software only, hardware accuracy not verified\n",checks,failures);
    return failures?1:0;
}
