#include "IMU_task.h"
#include "IMU_boot_cal.h"
#include "hwt101.h"

/* 只决定任务何时解码新帧，不是模块输出频率，也不改变运动控制周期。 */
#define IMU_TASK_PERIOD_MS 5U

angle Xreadangle;
angacc Xreadangacc;
lineacc Xreadlineacc;
volatile uint8_t IMU_AngleValid;
volatile uint32_t IMU_LastAngleTick;
volatile uint32_t imu_overrun_count;
volatile uint32_t imu_rx_bytes;
HWT101Parser imu_parser;

/* 单一USART6回调写入；任务只复制最新帧，解码过程不占用中断。 */
static uint8_t angle_frame[11], rate_frame[11];
static volatile uint32_t angle_rx_sequence, rate_rx_sequence, rate_rx_tick;
static IMUFeedback motion_feedback;

/* 任务读取同一份已解码数据；仅复制期间保护共享快照。 */
void IMU_GetFeedback(IMUFeedback *feedback)
{
    if (feedback == NULL) return;
    taskENTER_CRITICAL();
    *feedback = motion_feedback;
    taskEXIT_CRITICAL();
}

/* HWT101只使用Z轴航向；前两组载荷不是可靠的横滚/俯仰，不能沿用JY62解释。 */
void IMU_Get_Angle(void)
{
    uint8_t frame[11];
    uint32_t irq, sequence, tick;
    float yaw;

    irq = __get_PRIMASK();
    __disable_irq();
    sequence = angle_rx_sequence;
    tick = IMU_LastAngleTick;
    memcpy(frame, angle_frame, sizeof(frame));
    __set_PRIMASK(irq);
    if (sequence == 0U || sequence == motion_feedback.angle_sequence) return;

    yaw = HWT101_ReadZ(frame) * (180.0f / 32768.0f);
    taskENTER_CRITICAL();
    Xreadangle.Yaw = yaw;
    Xreadangle.Yaw_2 = yaw;
    motion_feedback.yaw_deg = yaw;
    motion_feedback.angle_tick_ms = tick;
    motion_feedback.angle_sequence = sequence;
    taskEXIT_CRITICAL();
}

/* 第6/7字节是实物输出的校准后Wz；前一组原始Z角速度不当作Y轴使用。 */
void IMU_Get_Angacc(void)
{
    uint8_t frame[11];
    uint32_t irq, sequence, tick;
    float rate;

    irq = __get_PRIMASK();
    __disable_irq();
    sequence = rate_rx_sequence;
    tick = rate_rx_tick;
    memcpy(frame, rate_frame, sizeof(frame));
    __set_PRIMASK(irq);
    if (sequence == 0U || sequence == motion_feedback.rate_sequence) return;

    rate = HWT101_ReadZ(frame) * (2000.0f / 32768.0f);
    taskENTER_CRITICAL();
    Xreadangacc.Wz = rate;
    Xreadangacc.Wz_2 = rate;
    motion_feedback.rate_deg_s = rate;
    motion_feedback.rate_tick_ms = tick;
    motion_feedback.rate_sequence = sequence;
    taskEXIT_CRITICAL();
}

/* 两种帧各自判新；一帧到达不能替另一种反馈刷新时间或制造新序号。 */
void IMU_Get_All(void)
{
    IMU_Get_Angle();
    IMU_Get_Angacc();
}

/* 保留旧接口的源码兼容性；HWT101没有线加速度反馈，明确保持为0，不用于计程。 */
void IMU_Get_Lineacc(void)
{
    memset(&Xreadlineacc, 0, sizeof(Xreadlineacc));
}

/* 每5ms处理最新帧。浮点解码及整个任务循环都不再包在长临界区里。 */
void IMU_Read_Task(void *pvParameters)
{
    TickType_t last_wake;
    (void)pvParameters;
    IMU_BootCalibrate();
    last_wake = xTaskGetTickCount();
    for (;;)
    {
        IMU_Get_All();
        if ((xTaskGetTickCount() - last_wake) >= pdMS_TO_TICKS(IMU_TASK_PERIOD_MS))
        {
            imu_overrun_count++;
            last_wake = xTaskGetTickCount();
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_TASK_PERIOD_MS));
    }
}

/* USART6接收入口：完整校验后只复制原始帧和接收时间，不算PID、不写OLED。 */
void IMU_Callback(uint8_t *buffer, uint16_t length)
{
    uint16_t i;
    if (buffer == NULL || length == 0U) return;
    imu_rx_bytes += length;
    for (i = 0U; i < length; i++)
    {
        if (!HWT101_PushByte(&imu_parser, buffer[i])) continue;
        if (imu_parser.frame[1] == 0x53U)
        {
            memcpy(angle_frame, imu_parser.frame, sizeof(angle_frame));
            IMU_LastAngleTick = HAL_GetTick();
            IMU_AngleValid = 1U;
            angle_rx_sequence++;
            if (angle_rx_sequence == 0U) angle_rx_sequence = 1U;
        }
        else if (imu_parser.frame[1] == 0x52U)
        {
            memcpy(rate_frame, imu_parser.frame, sizeof(rate_frame));
            rate_rx_tick = HAL_GetTick();
            rate_rx_sequence++;
            if (rate_rx_sequence == 0U) rate_rx_sequence = 1U;
        }
        else IMU_BootCalAcceptReply(imu_parser.frame);
    }
}
