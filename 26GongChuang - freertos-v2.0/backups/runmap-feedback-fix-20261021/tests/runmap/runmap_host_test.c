/* 电脑回归，不加入Keil。模拟CAN接收，但编译真实F1驱动、位置解析、航向/角度环及跑图。 */
#include "Runmap_task.h"
#include "Stepcontrol_task.h"
#include <limits.h>

CAN_HandleTypeDef hcan1;
HostAngle Xreadangle;
uint8_t JY62_AngleValid = 1;
uint32_t JY62_LastAngleTick;
static uint32_t tick;
static int32_t encoder[4];
static float motor_rpm[4];
static uint8_t motor_dir[4], auto_reply = 1, fail_send;
static uint8_t stop_on_next_move;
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
void HAL_Delay(uint32_t ms) { tick += ms; }
void vTaskDelayUntil(TickType_t *last, TickType_t period) { *last += period; tick = *last; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h) { (void)h; return 3; }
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
    if (len==5 && d[2]==0x2A)
    {
        queries++;
        if (auto_reply) reply_position(d[1],encoder[d[1]-1],1);
    }
    if (len==13 && d[2]==0xF3) position_commands++;
    if (len==11 && d[2]==0xF1)
    {
        uint32_t bits=((uint32_t)d[5]<<24)|((uint32_t)d[6]<<16)|((uint32_t)d[7]<<8)|d[8];
        float rpm;
        memcpy(&rpm,&bits,sizeof(rpm));
        sends++;
        if (d[4]==1) turn_commands++;
        if (fail_send) { fail_send=0; return HAL_ERROR; }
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
static void fresh(void) { JY62_AngleValid=1; JY62_LastAngleTick=tick; }
static void poll(void)
{ for(unsigned i=0;i<12;i++){tick+=2;fresh();Stepcontrol_FeedbackPoll();} }
static void update(void) { fresh();Runmap_Update(); }
static void advance(float mm)
{
    int32_t n=(int32_t)lroundf(mm*51200.0f/(80.0f*3.1415926536f));
    for(unsigned i=0;i<4;i++) encoder[i]=(int32_t)((uint32_t)encoder[i]+(uint32_t)(i<2 ? -n:n));
    poll();update();
}
static void stop_route(void) { Runmap_RequestStop();update();tick+=201;update(); }
static void start_route(void)
{
    poll();Runmap_RequestStart();update();poll();update();update();
    check(status().state==RUNMAP_FORWARD,"KEY1 starts a fresh distance-controlled straight leg");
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
    check(near(heading_hold_params[0],-2)&&near(heading_hold_params[2],10)&&
          near(imu_params[0],-1)&&near(imu_params[2],-10),"user heading and turn parameters are unchanged");
    Xreadangle.Yaw=0;fresh();HeadingHold_Start(0);
    PID_init(&reference,PID_POSITION,heading_hold_params,30,0);
    for(unsigned i=0;i<sizeof(yaw)/sizeof(yaw[0]);i++)
    {
        float error=-yaw[i];
        Xreadangle.Yaw=yaw[i];fresh();
        float expected=PID_calc(&reference,0,error);
        if(fabsf(error)<=0.1f) expected=0;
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
    runmap_distance_mm=500;runmap_speed_rpm=70;
    start_route();screen();
    runmap_distance_mm=700;update();
    check(near(status().target_mm,500),"a running leg keeps its latched distance target");
    runmap_distance_mm=500;
    check(motor_dir[0]==1&&motor_dir[1]==1&&motor_dir[2]==0&&motor_dir[3]==0,
          "forward direction codes remain 1/1/0/0");
    float heading=status().target_yaw_deg;
    Xreadangle.Yaw=heading-2;Runmap_RequestStart();update();update();
    check(near(status().target_yaw_deg,heading)&&near(HeadingHold_GetError(),2),
          "KEY1 while running cannot reset the current leg or heading");
    Xreadangle.Yaw=heading;
    advance(100);screen();
    check(fabsf(status().distance_mm-100)<0.02f && near(status().speed_rpm,70),
          "normalized signed four-wheel distance tracks forward travel at cruise speed");
    advance(300);screen();
    check(status().speed_rpm>10&&status().speed_rpm<70,"last 150mm reduces commanded speed");
    advance(90);screen();
    check(near(status().speed_rpm,10),"final approach has a finite low-speed command");
    uint32_t legs=status().completed_legs;
    advance(6);screen();
    check(status().state==RUNMAP_PAUSE&&stopped()&&status().completed_legs==legs+1,
          "distance arrival sends four-wheel zero and records a reached waypoint");
    advance(2);screen();
    check(status().final_mm>497 && status().final_mm<499,
          "final estimate includes encoder motion during the short stop pause");
    tick+=201;update();screen();
    check(status().state==RUNMAP_TURN&&Run==0,"pause hands control to the unchanged turn controller");
    unsigned before=turn_commands;
    update();
    check(turn_commands==before+4&&Run==1,"turn calls original Motor_Turn once per cycle");
    Xreadangle.Yaw=heading+90;update();screen();
    check(status().state==RUNMAP_PAUSE&&stopped(),"original -90 turn completes before the next forward leg");
    tick+=201;update();poll();update();update();screen();
    check(status().state==RUNMAP_FORWARD&&fabsf(status().distance_mm)<0.01f&&
          near(status().target_yaw_deg,heading+90),"loop restarts distance and locks the new post-turn heading");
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
    fail_send=1;update();
    check(status().state==RUNMAP_STOPPED&&stopped(),"existing heading CAN failure stop still works");
    stop_route();
}

static void wrap_and_stop_tests(void)
{
    for(unsigned i=0;i<4;i++) encoder[i]=i<2?INT32_MIN+50:INT32_MAX-50;
    poll();start_route();advance(100);
    check(fabsf(status().distance_mm-100)<0.02f,"signed encoder wrap still gives the small correct distance");
    stop_route();Xreadangle.Yaw=0;runmap_distance_mm=20;start_route();advance(16);
    tick+=201;update();update();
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

int main(void)
{
    frames=fopen("tests/runmap/oled-frames.txt","w");
    check(frames!=NULL,"open generated OLED test pages");
    PID_Ctrl_Init();screen();
    check(status().state==RUNMAP_READY&&sends==0,"power-on waits for KEY1 without motor commands");
    check(strstr(lines[3],"---")!=NULL,"no completed leg is not displayed as a fake final distance");
    Runmap_RequestStart();update();screen();
    check(status().state==RUNMAP_WAIT&&sends==0,"first distance leg waits for actual encoder origin");
    Runmap_RequestStop();update();tick+=201;update();
    driver_and_collection_tests();heading_regression();route_tests();wrap_and_stop_tests();
    runmap_distance_mm=1000000;runmap_speed_rpm=70;start_route();advance(1000000);screen();
    check(strstr(lines[3],"---")!=NULL,"display overflow uses dashes, not clipping or fake distance");
    stop_route();if(frames)fclose(frames);
    printf("%u checks, %u failures; software only, hardware accuracy not verified\n",checks,failures);
    return failures?1:0;
}
