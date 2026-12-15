#include "stepper_feedback_task.h"
#include "arm_motion.h"
#include "arm_bench.h"
#include "gimbal_control.h"

#define STEPCTRL_TASK_PERIOD 20U

uint32_t id;
uint8_t rx_data[8];
uint8_t rx_len;
int16_t speed_rpm[STEP_MOTOR_COUNT] = {0};
int32_t position[STEP_MOTOR_COUNT] = {0};

/* 每20ms至多发送一条查询：1号速度、2号速度、1号位置、2号位置。
 * 两轴速度和位置的完整轮询周期为80ms，不读取回零配置或诊断数据。 */
void StepperFeedback_Task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint8_t phase = 0;
    (void)pvParameters;

    for (;;)
    {
        /* 回零活动、尚未完成或失败时，禁止后台查询插入回零流程。
         * Arm优先级高于本任务，由其统一管理回零与毫米运动。 */
        if (!Arm_HomingIsActive() && Arm_GetHomeStatus() == ARM_HOME_DONE)
        {
            uint8_t addr = (uint8_t)(phase % STEP_MOTOR_COUNT + 1U);
            if (phase < STEP_MOTOR_COUNT)
                StepMotor_ReadSpeed_Request(addr);
            else
                StepMotor_ReadPosition_Request(addr);

            phase = (uint8_t)((phase + 1U) % (2U * STEP_MOTOR_COUNT));
        }
        else
        {
            phase = 0;
        }

        /* 仅读取本地缓存，不发送CAN请求；未收到新反馈时保留原值。 */
        for (uint8_t i = 0; i < STEP_MOTOR_COUNT; i++)
        {
            StepMotor_GetSpeed((u8)(i + 1U), &speed_rpm[i]);
            StepMotor_GetPosition((u8)(i + 1U), &position[i]);
        }

        uint32_t period = STEPCTRL_TASK_PERIOD;
        if (ArmBench_Tracking()) period = ARM_BENCH_FEEDBACK_SLOT_MS;
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(period));
    }
}


/**
 * @brief  CAN 接收回调分发的扩展帧入口
 * @param  msg 一条完整的扩展帧 CAN 消息（由本文件的 StepMotor_Callback 打包传入）
 * @note   目前扩展帧里只有步进电机的应答帧，直接交给驱动解析；
 *         以后若还有别的扩展帧（如其它电调、传感器），在这里按 CAN ID / cmd 分派
 */
void StepperFeedback_Receive(const CAN_Message_t *msg)
{
    /* 电机应答帧的解析、校验、缓存全部在驱动内部完成（见 stepmotor.c） */
    StepMotor_ParseReply(msg);
}

// CAN 接收回调（在 main.c 里注册：CAN_Init(&hcan1, StepMotor_Callback)）
// 每收到一帧 CAN 消息都会在中断里被调用一次：
// 先把原始帧拷到全局缓存 id/rx_data/rx_len，再按帧类型分派
void StepMotor_Callback(Struct_CAN_Rx_Buffer *rx_buf)
{
    uint8_t i;

    if (rx_buf->Header.IDE == CAN_ID_EXT)
    {
        id = rx_buf->Header.ExtId;   // 扩展帧：29位标识符
    }
    else
    {
        id = rx_buf->Header.StdId;   // 标准帧：11位标识符
    }
    rx_len = (rx_buf->Header.DLC > 8) ? 8 : rx_buf->Header.DLC;
    for (i = 0; i < rx_len; i++)
    {
        rx_data[i] = rx_buf->Data[i];
    }

    if (rx_buf->Header.IDE == CAN_ID_EXT)
    {
        // 扩展帧统一打包后交给 Stepcontrol 模块处理
        // （目前扩展帧只有步进电机的应答帧，帧格式见 stepmotor.h 顶部说明）
        CAN_Message_t msg;
        msg.id          = id;
        msg.is_extended = 1;
        msg.is_remote   = (rx_buf->Header.RTR == CAN_RTR_REMOTE) ? 1 : 0;
        msg.dlc         = rx_buf->Header.DLC;
        for (i = 0; i < 8; i++)
        {
            msg.data[i] = rx_buf->Data[i];
        }

        StepperFeedback_Receive(&msg);
    }
    else
    {
#if GIMBAL_CONTROL_ENABLE
        /* 达妙协议使用标准帧，不能交给正点原子的扩展帧解析器。 */
        CAN_Message_t msg = {0};
        msg.id = rx_buf->Header.StdId;
        msg.is_remote = rx_buf->Header.RTR == CAN_RTR_REMOTE;
        msg.dlc = rx_buf->Header.DLC;
        for (i = 0; i < 8; i++) msg.data[i] = rx_buf->Data[i];
        Gimbal_CanReceive(&msg);
#endif
    }
}
