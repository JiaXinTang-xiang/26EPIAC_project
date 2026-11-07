/* 编译真实IMU_task.c，验证已校验/解码帧与独立时间戳，不编入板上工程。 */
#include "IMU_task.h"
static uint32_t tick;
static unsigned checks,failures;
uint32_t HAL_GetTick(void){return tick;}
TickType_t xTaskGetTickCount(void){return tick;}
void vTaskDelayUntil(TickType_t *last,TickType_t period){*last+=period;tick=*last;}
static void check(int yes,const char *name)
{checks++;if(!yes){failures++;printf("FAIL %s\n",name);}}
/* 生成0x55+类型+8字节数据+校验帧，只设置Z轴。 */
static void send_frame(uint8_t type,int16_t z,int valid)
{
    uint8_t f[11]={0x55,0,0,0,0,0,0,0,0,0,0};
    f[1]=type;f[6]=(uint8_t)z;f[7]=(uint8_t)((uint16_t)z>>8);
    for(unsigned i=0;i<10;i++)f[10]+=f[i];
    if(!valid)f[10]^=1;
    JY62_Callback(f,4);JY62_Callback(f+4,7); // 串口分段仍能组帧
}
int main(void)
{
    JY62Feedback a,b;
    JY62_GetFeedback(&a);
    check(!a.angle_sequence&&!a.rate_sequence,"no initial data is not stationary feedback");
    tick=100;send_frame(0x53,-16384,1);
    JY62_GetFeedback(&a);
    check(!a.angle_sequence,"raw arrival alone is not published as decoded angle");
    JY62_Get_All();JY62_GetFeedback(&a);
    check(a.angle_sequence==1&&fabsf(a.yaw_deg+90)<0.001f&&a.angle_tick_ms==100,
          "valid negative yaw publishes angle and original arrival tick");
    check(!a.rate_sequence,"angle frame cannot pretend gyro has arrived");
    tick=120;send_frame(0x52,-164,1);JY62_Get_All();JY62_GetFeedback(&b);
    check(b.rate_sequence==1&&fabsf(b.rate_deg_s+10.009766f)<0.001f&&b.rate_tick_ms==120,
          "negative angular rate uses signed16 scale and independent arrival time");
    check(b.angle_sequence==a.angle_sequence&&b.angle_tick_ms==100,"rate frame cannot refresh angle timestamp");
    tick=150;JY62_Get_All();JY62_GetFeedback(&a);
    check(a.angle_sequence==b.angle_sequence&&a.rate_sequence==b.rate_sequence,
          "repeated decode cannot fabricate new frame sequences");
    send_frame(0x53,16384,0);JY62_Get_All();JY62_GetFeedback(&b);
    check(b.angle_sequence==a.angle_sequence&&b.angle_tick_ms==100&&b.yaw_deg==a.yaw_deg,
          "bad checksum cannot overwrite decoded feedback or freshness");
    tick=200;send_frame(0x53,16384,1);JY62_Get_All();JY62_GetFeedback(&b);
    check(b.angle_sequence==2&&fabsf(b.yaw_deg-90)<0.001f&&b.angle_tick_ms==200,
          "next complete angle increments sequence");
    check(b.rate_sequence==1&&b.rate_tick_ms==120,"angle-only updates leave old gyro visibly old");
    printf("%u IMU feedback checks, %u failures\n",checks,failures);
    return failures?1:0;
}
