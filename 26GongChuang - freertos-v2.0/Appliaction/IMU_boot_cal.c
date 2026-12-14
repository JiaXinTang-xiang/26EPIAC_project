#include "IMU_boot_cal.h"
#include "IMU_task.h"
#include "Arm_link_task.h"
#include "chassis_config.h"
#include <math.h>

/* 机械臂就绪后才开始IMU静止检查的计时，避免把机械臂归位时间计入。 */
#define BOOT_WAIT_LIMIT_MS       10000U
#define BOOT_STILL_CONFIRM_MS     1000U
#define BOOT_STILL_RATE_DEG_S        1.0f
#define BOOT_POLL_MS                 5U
#define REGISTER_REPLY_MS          350U

static volatile IMUBootCalState boot_cal_state = IMU_BOOT_WAIT_ARM;
/* 以单个32位值发布给串口任务，避免分别读取最大值和最小值。 */
static volatile uint32_t boot_span_mdeg = UINT32_MAX;
static volatile uint32_t reply_sequence;
static volatile uint16_t reply_values[2];

IMUBootCalState IMU_GetBootCalState(void)
{
    return boot_cal_state;
}

uint32_t IMU_GetBootSpanMdeg(void)
{
    return boot_span_mdeg;
}

/* USART6中断入口，寄存器回包与航向和角速度帧各用独立的存储。 */
void IMU_BootCalAcceptReply(const uint8_t frame[11])
{
    reply_values[0] = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8);
    reply_values[1] = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8);
    reply_sequence++;
}

/* 发送窗口只占用IMU任务，等待应答和采集时让出CPU。 */
static uint8_t SendRegister(uint8_t address, uint16_t value)
{
    const uint8_t unlock[] = {0xFFU, 0xAAU, 0x69U, 0x88U, 0xB5U};
    const uint8_t command[] = {0xFFU, 0xAAU, address, (uint8_t)value, (uint8_t)(value >> 8)};
    if (HAL_UART_Transmit(&huart6, unlock, sizeof(unlock), 10U) != HAL_OK) return 0U;
    vTaskDelay(pdMS_TO_TICKS(20U));
    return HAL_UART_Transmit(&huart6, command, sizeof(command), 10U) == HAL_OK;
}

/* 0x5F应答不带地址。一次只查询一个寄存器，并只取本次发送后的新应答。 */
static uint8_t ReadRegister(uint8_t address, uint16_t values[2])
{
    uint32_t previous = reply_sequence;
    uint32_t start;
    if (!SendRegister(0x27U, address)) return 0U;
    start = HAL_GetTick();
    do
    {
        uint32_t irq = __get_PRIMASK();
        uint8_t received;
        __disable_irq();
        received = reply_sequence != previous;
        if (received)
        {
            values[0] = reply_values[0];
            values[1] = reply_values[1];
        }
        __set_PRIMASK(irq);
        if (received) return 1U;
        vTaskDelay(pdMS_TO_TICKS(BOOT_POLL_MS));
    } while (HAL_GetTick() - start < REGISTER_REPLY_MS);
    return 0U;
}

/* 沿用跑图的IMU帧龄，连续监视角度和角速度，忽略断线留下的旧帧。 */
static uint8_t ReadStillFeedback(IMUFeedback *feedback)
{
    uint32_t now;
    IMU_Get_All();
    IMU_GetFeedback(feedback);
    now = HAL_GetTick();
    return feedback->angle_sequence && feedback->rate_sequence &&
           now - feedback->angle_tick_ms <= HEADING_HOLD_IMU_TIMEOUT_MS &&
           now - feedback->rate_tick_ms <= HEADING_HOLD_IMU_TIMEOUT_MS &&
           fabsf(feedback->rate_deg_s) <= BOOT_STILL_RATE_DEG_S;
}

/* 机械臂完成归位后才累计车体静止时长。等待期间继续解码角度，方便观察。 */
static uint8_t WaitForStillness(void)
{
    IMUFeedback feedback;
    uint32_t start = HAL_GetTick();
    uint32_t last_moving = start;
    for (;;)
    {
        uint32_t now = HAL_GetTick();
        if (!ChassisArmLink_IsArmReady())
        {
            boot_cal_state = IMU_BOOT_WAIT_ARM;
            IMU_Get_All();
        }
        else
        {
            if (boot_cal_state == IMU_BOOT_WAIT_ARM)
            {
                boot_cal_state = IMU_BOOT_WAIT;
                start = now;
                last_moving = now;
            }
            if (!ReadStillFeedback(&feedback)) last_moving = now;
            else if (now - last_moving >= BOOT_STILL_CONFIRM_MS) return 1U;
            if (now - start >= BOOT_WAIT_LIMIT_MS) return 0U;
        }
        vTaskDelay(pdMS_TO_TICKS(BOOT_POLL_MS));
    }
}

/* 采集期间检查是否转动。复核期间另外检查航向的峰峰值，识别持续的小漂移。 */
static uint8_t WatchStillness(uint32_t duration_ms, uint8_t verify_angle)
{
    IMUFeedback feedback;
    float baseline, minimum = 0.0f, maximum = 0.0f;
    uint32_t start = HAL_GetTick();
    if (!ChassisArmLink_IsArmReady() || !ReadStillFeedback(&feedback)) return 0U;
    baseline = feedback.yaw_deg;
    if (verify_angle) boot_span_mdeg = 0U;
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(BOOT_POLL_MS));
        if (!ChassisArmLink_IsArmReady() || !ReadStillFeedback(&feedback)) return 0U;
        if (verify_angle)
        {
            float span_deg;
            float delta = feedback.yaw_deg - baseline;
            if (delta > 180.0f) delta -= 360.0f;
            if (delta < -180.0f) delta += 360.0f;
            if (delta < minimum) minimum = delta;
            if (delta > maximum) maximum = delta;
            span_deg = maximum - minimum;
            /* 记录触发失败的这次读数。放行仍按原始角度比较，显示才取整。 */
            boot_span_mdeg = (uint32_t)(span_deg * 1000.0f + 0.5f);
            if (span_deg > IMU_BOOT_MAX_SPAN_DEG) return 0U;
        }
        if (HAL_GetTick() - start >= duration_ms) return 1U;
    }
}

/* A6写4退出，读回0才认为恢复了正常测量。 */
static uint8_t EndAcquisition(void)
{
    uint16_t mode[2];
    if (!SendRegister(0xA6U, 4U)) return 0U;
    vTaskDelay(pdMS_TO_TICKS(80U));
    return ReadRegister(0xA6U, mode) && mode[0] == 0U;
}

void IMU_BootCalibrate(void)
{
    uint16_t mode[2], bias[2];
    uint8_t auto_changed = 0U;
    uint8_t manual_started = 0U;
    boot_span_mdeg = UINT32_MAX;
    boot_cal_state = IMU_BOOT_WAIT_ARM;
    if (!WaitForStillness() || !ReadRegister(0xA6U, mode) || mode[1] > 1U) goto failed;
    /* STM32若在上次采集时复位，先退出模块中残留的采集状态。 */
    if (mode[0] != 0U && !EndAcquisition()) goto failed;
    if (mode[1] == 0U)
    {
        auto_changed = 1U;
        if (!SendRegister(0xA7U, 1U) || !ReadRegister(0xA6U, mode) || mode[1] != 1U) goto failed;
    }

    /* 寄存器读写期间机械臂可能重启，发送采集命令前再确认一次。 */
    if (!ChassisArmLink_IsArmReady()) goto failed;
    boot_cal_state = IMU_BOOT_COLLECT;
    manual_started = 1U;
    /* 同款实测有两种状态值。启动命令相同，读回1或2均表示已开始。 */
    if (!SendRegister(0xA6U, 1U) || !ReadRegister(0xA6U, mode) ||
        (mode[0] != 1U && mode[0] != 2U) ||
        !WatchStillness(IMU_BOOT_ACQUIRE_MS, 0U) || !EndAcquisition()) goto failed;
    manual_started = 0U;
    if (!ReadRegister(0x4CU, bias)) goto failed;

    boot_cal_state = IMU_BOOT_VERIFY;
    /* 使用退出后重新收到的角度做基线，避开切换模式时的旧数据。 */
    vTaskDelay(pdMS_TO_TICKS(HEADING_HOLD_IMU_TIMEOUT_MS));
    if (!WatchStillness(IMU_BOOT_VERIFY_MS, 1U)) goto failed;
    boot_cal_state = IMU_BOOT_READY;
    return;

failed:
    if (manual_started) manual_started = !EndAcquisition();
    if (auto_changed && !manual_started) (void)SendRegister(0xA7U, 0U);
    boot_cal_state = IMU_BOOT_FAILED;
}
