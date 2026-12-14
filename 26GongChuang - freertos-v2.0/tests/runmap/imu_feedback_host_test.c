/* 编译真实IMU_task.c，验证已校验/解码帧与独立时间戳，不编入板上工程。 */
#include "IMU_task.h"
#include "IMU_boot_cal.h"
#include "Arm_link_task.h"
#include "hwt101.h"
#include "chassis_config.h"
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
/* 提供50Hz反馈和HWT101寄存器给真实的上电校准任务。 */
UART_HandleTypeDef huart6;
static uint16_t test_mode, test_auto;
static uint8_t motion_during_cal, drifting, wavering, no_reply, calibrate_mode_word;
static uint32_t entered_ms, exit_ms, save_writes, replies, calibrate_enters;
static uint32_t arm_ready_ms, arm_pause_ms, arm_resume_ms, first_tx_ms;
static uint8_t arm_loses_ready_in_cal;

uint8_t ChassisArmLink_IsArmReady(void)
{
    if (tick < arm_ready_ms || (tick >= arm_pause_ms && tick < arm_resume_ms)) return 0U;
    return !(arm_loses_ready_in_cal && test_mode && tick - entered_ms >= 100U);
}

static void send_register_reply(uint16_t first, uint16_t second)
{
    uint8_t frame[11] = {0x55U,0x5FU,(uint8_t)first,(uint8_t)(first>>8),
                        (uint8_t)second,(uint8_t)(second>>8),0,0,0,0,0};
    for (unsigned i=0;i<10;i++) frame[10]+=frame[i];
    IMU_Callback(frame,sizeof(frame));
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, const uint8_t *data,
                                   uint16_t size, uint32_t timeout)
{
    uint16_t value;
    (void)timeout;
    if (uart != &huart6 || size != 5U || data[0] != 0xFFU || data[1] != 0xAAU) return HAL_ERROR;
    if (!first_tx_ms) first_tx_ms = tick;
    value = data[3] | ((uint16_t)data[4] << 8);
    switch (data[2])
    {
    case 0x00U: save_writes++; break;
    case 0xA7U: test_auto = value; break;
    case 0xA6U:
        if (value == 1U)
        {
            test_mode = calibrate_mode_word;
            entered_ms = tick;
            calibrate_enters++;
        }
        else if (value == 4U)
        {
            test_mode = 0U;
            exit_ms = tick;
        }
        break;
    case 0x27U:
        if (no_reply) break;
        if (value == 0xA6U) send_register_reply(test_mode,test_auto);
        else if (value == 0x4CU) send_register_reply(116U,10U);
        else return HAL_ERROR;
        replies++;
        break;
    case 0x69U: break;
    default: return HAL_ERROR;
    }
    return HAL_OK;
}

void vTaskDelay(TickType_t period)
{
    uint32_t before=tick;
    tick+=period;
    if (before/20U==tick/20U) return;
    /* ±180°边界的一格变化算静止。大漂移按实测约7°/120秒注入。 */
    int16_t yaw = (tick/20U)&1U ? 32767 : -32768;
    if (drifting && exit_ms) yaw=(int16_t)((tick-exit_ms)*0.0106f);
    if (wavering)
    {
        const int16_t readings[] = {-8, 0, 8, 0};
        yaw = readings[(tick/20U) % 4U];
    }
    send_frame(0x53U,yaw,1);
    send_frame(0x52U,motion_during_cal && test_mode ? 33 : 1,1);
}

static void boot_calibration_tests(void)
{
    IMUFeedback before, after;
    uint32_t start;
    IMU_GetFeedback(&before);
    send_register_reply(116U,10U);
    IMU_Get_All(); IMU_GetFeedback(&after);
    check(before.angle_sequence==after.angle_sequence && before.rate_sequence==after.rate_sequence,
          "register readback cannot refresh motion feedback");

    /* 模拟机械臂归位超过底盘静止初查时限，中途短暂就绪后再次运动。 */
    calibrate_mode_word=2U;
    start=tick;
    arm_ready_ms=start+12000U;
    arm_pause_ms=arm_ready_ms+400U;
    arm_resume_ms=arm_pause_ms+500U;
    IMU_BootCalibrate();
    check(first_tx_ms >= arm_resume_ms + 1000U,
          "startup waits through homing and confirms a fresh full second after arm becomes ready again");
    check(IMU_GetBootCalState()==IMU_BOOT_READY && test_auto==1U && test_mode==0U,
          "10213 mode value 2 accepted and exits to normal");
    check(exit_ms-entered_ms>=IMU_BOOT_ACQUIRE_MS && tick-exit_ms>=IMU_BOOT_VERIFY_MS &&
          tick-start>=IMU_BOOT_ACQUIRE_MS+IMU_BOOT_VERIFY_MS,
          "stationary module completes both full intervals");
    check(IMU_GetBootSpanMdeg() == 5U, "crossing -180 to +180 measures about 0.005 degrees");

    calibrate_mode_word=1U;
    wavering=1U;
    IMU_BootCalibrate();
    check(IMU_GetBootCalState() == IMU_BOOT_READY && IMU_GetBootSpanMdeg() == 88U,
          "reported span includes both extremes, including motion that returns to the start angle");
    wavering=0U;
    vTaskDelay(20U);
    check(IMU_GetBootSpanMdeg() == 88U, "later IMU frames do not change the completed boot result");

    drifting=1U;
    exit_ms=0U;
    IMU_BootCalibrate();
    check(IMU_GetBootCalState()==IMU_BOOT_FAILED && test_mode==0U && tick-exit_ms<IMU_BOOT_VERIFY_MS,
          "persistent 0.058 degree/s drift blocks startup after calibration");
    check(IMU_GetBootSpanMdeg() > 200U, "failure retains the reading that exceeded 0.20 degrees");
    drifting=0U;

    motion_during_cal=1U;
    test_auto=0U;
    IMU_BootCalibrate();
    check(IMU_GetBootCalState()==IMU_BOOT_FAILED && test_mode==0U && test_auto==0U,
          "movement during collection exits manual mode and restores the original auto setting");
    check(IMU_GetBootSpanMdeg() == UINT32_MAX, "failure before observation cannot show an earlier result");
    motion_during_cal=0U;

    arm_loses_ready_in_cal=1U;
    IMU_BootCalibrate();
    check(IMU_GetBootCalState() == IMU_BOOT_FAILED && test_mode == 0U,
          "loss of arm readiness during bias sampling aborts and exits acquisition");
    arm_loses_ready_in_cal=0U;

    no_reply=1U;
    unsigned attempts=calibrate_enters;
    IMU_BootCalibrate();
    check(IMU_GetBootCalState()==IMU_BOOT_FAILED && attempts==calibrate_enters,
          "missing register reply cannot enter collection or advertise ready");
    check(replies!=0U && save_writes==0U,"boot calibrator never writes module flash");
}

/* 独立验证丢字节、噪声和载荷帧头，避免只测试理想的整帧。 */
static void parser_recovery_tests(void)
{
    HWT101Parser parser = {0};
    uint8_t frame[11] = {0x55,0x53,0xff,0xff,0xff,0xff,0x55,0x80,0xe6,0x27,0};
    unsigned valid = 0;
    for (unsigned i=0;i<10;i++) frame[10] += frame[i];
    for (unsigned i=0;i<11;i++) valid += HWT101_PushByte(&parser,frame[i]);
    check(valid==1 && HWT101_ReadZ(parser.frame)==(int16_t)0x8055,
          "payload 0x55 is data, signed yaw is decoded, version bytes are not angle");
    check(HWT101_PushByte(NULL,0x55)==0,"null parser is ignored");
    for (unsigned missing=0;missing<11;missing++)
    {
        memset(&parser,0,sizeof(parser));valid=0;
        for (unsigned i=0;i<11;i++) if(i!=missing) valid+=HWT101_PushByte(&parser,frame[i]);
        for (unsigned i=0;i<11;i++) valid+=HWT101_PushByte(&parser,frame[i]);
        for (unsigned i=0;i<11;i++) valid+=HWT101_PushByte(&parser,frame[i]);
        check(valid>=1 && HWT101_ReadZ(parser.frame)==(int16_t)0x8055,
              "parser recovers after a missing byte and following complete frames");
    }
}

int main(void)
{
    JY62Feedback a,b;
    parser_recovery_tests();
    /* 旧解析器会把独立0x53当成帧；新入口必须要求真正的0x55帧头。 */
    uint8_t no_header[10]={0x53,0,0,0,0,0,0x40,0,0,0xe8};
    JY62_Callback(no_header,sizeof(no_header));JY62_Get_All();
    JY62_GetFeedback(&a);
    check(a.angle_sequence==0,"type and valid additive checksum without frame header are rejected");
    JY62_GetFeedback(&a);
    check(!a.angle_sequence&&!a.rate_sequence,"no initial data is not stationary feedback");
    tick=100;send_frame(0x53,-16384,1);
    JY62_GetFeedback(&a);
    check(!a.angle_sequence,"raw arrival alone is not published as decoded angle");
    JY62_Get_All();JY62_GetFeedback(&a);
    check(a.angle_sequence==1&&fabsf(a.yaw_deg+90)<0.001f&&a.angle_tick_ms==100,
          "valid negative yaw publishes angle and original arrival tick");
    check(!a.rate_sequence,"angle frame cannot pretend gyro has arrived");
    check(Xreadangle.Pitch==0 && Xreadangle.Roll==0,
          "HWT101 reserved fields are not published as pitch or roll");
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
    boot_calibration_tests();
    printf("%u IMU feedback and boot calibration checks, %u failures\n",checks,failures);
    return failures?1:0;
}
