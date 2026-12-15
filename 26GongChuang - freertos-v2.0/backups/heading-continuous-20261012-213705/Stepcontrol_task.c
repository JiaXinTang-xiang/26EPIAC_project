#include "Stepcontrol_task.h"
#include "HeadingTest_task.h"


/*其实这个也可以不用管不用看，一个读取电机转速和位置的任务而已*/


/* 步进电机数量：地址 0x01 ~ 0x04（地址范围定义见 stepmotor.h 的 STEP_MOTOR_MAX_ADDR） */
#define STEPCTRL_TASK_PERIOD 20	// 20ms（50Hz）

uint32_t id;          
uint8_t  rx_data[8];  
uint8_t  rx_len;  
int16_t speed_rpm[STEP_MOTOR_COUNT] = {0};
int32_t position[STEP_MOTOR_COUNT] = {0}; 
volatile uint32_t stepctrl_overrun_count = 0U;

/**
 * @brief  步进电机任务：常规模式轮询速度/位置，直行测试只轮询位置
 * @param  pvParameters 任务参数（未使用）
 * @note   反馈周期20ms；显示格式化和I2C刷新全部留给低优先级OLED任务
 */
void Stepcontrol_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    (void)pvParameters;

    uint8_t phase = 0;


    for (;;)
    {
        /* ---- 第 1 步：轮询发送读取请求（非阻塞） ---- */
        uint8_t m = phase & 3;   // 本周期轮到哪台电机（0~3 对应地址 1~4）
        /* 独立直行测试只需要位置反馈：四轮约80ms全部轮询一遍。 */
#if HEADING_TEST_ENABLE
        StepMotor_ReadPosition_Request((u8)(m + 1));
        phase = (phase + 1) & 3;
#else
        if (phase < 4)
            StepMotor_ReadSpeed_Request((u8)(m + 1));
        else
            StepMotor_ReadPosition_Request((u8)(m + 1));
        phase = (phase + 1) & 7;   // 0→1→…→7→0 循环
#endif

        /* ---- 第 2 步：读驱动缓存里的最新值 ----
         * 注意：Get 返回 HAL_BUSY（还没收到过应答）时不会改写输出，
         * 数组里保持上一次的值（初始为 0）。 */
        for (uint8_t i = 0; i < STEP_MOTOR_COUNT; i++)
        {
            StepMotor_GetSpeed((u8)(i + 1), &speed_rpm[i]);
            StepMotor_GetPosition((u8)(i + 1), &position[i]);
        }

        /* OLED只读取上述反馈快照，不在20ms轮询任务里做字符串格式化。 */
        if ((xTaskGetTickCount() - xLastWakeTime) >= pdMS_TO_TICKS(STEPCTRL_TASK_PERIOD))
        {
            /* CAN查询超期时不连续补查询，给IMU和OLED留运行机会。 */
            stepctrl_overrun_count++;
            xLastWakeTime = xTaskGetTickCount();
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(STEPCTRL_TASK_PERIOD));
    }
}

#if ROSE_DEBUG_OLED
/**
 * @brief  在OLED任务上下文中绘制电机与航向信息，不与I2C刷新并发写GRAM。
 * @note   共享的32位数值按快照读取；显示容许一帧内有少量时间差，控制逻辑不依赖显示值。
 */
void Stepcontrol_OLED_Render(void)
{
    char buf[32];
    /* 测试模式仅显示当前功能需要的数据；每行不超过21列。 */
#if HEADING_TEST_ENABLE
        float actual_yaw = Xreadangle.Yaw;
        uint8_t state = heading_test_state;
        /* 待机时尚未锁定目标：让T跟随A，避免把上电0度误当目标。 */
        float target_yaw = (state == HEADING_TEST_READY) ? actual_yaw : heading_test_target_yaw;
        float yaw_error = target_yaw - actual_yaw;
        const char *state_text = "STOP";
        if (state == HEADING_TEST_READY) state_text = "READY";
        else if (state == HEADING_TEST_RUNNING) state_text = "RUN";
        else if (state == HEADING_TEST_DONE) state_text = "DONE";
        snprintf(buf, sizeof(buf), "%s V:%.0f", state_text, HEADING_TEST_SPEED_RPM);
        OLED_show_line(0, buf); // V是设定基础转速，不是电机实测转速
        if (yaw_error > 180.0f) yaw_error -= 360.0f;
        else if (yaw_error < -180.0f) yaw_error += 360.0f;
        snprintf(buf, sizeof(buf), "T:%+6.1f A:%+6.1f",
                 target_yaw, actual_yaw);
        OLED_show_line(1, buf);
        snprintf(buf, sizeof(buf), "E:%+6.1f U:%+5.1f",
                 yaw_error, HeadingHold_GetCorrection());
        OLED_show_line(2, buf);
        snprintf(buf, sizeof(buf), "Kp:%.2f L:%lu", heading_hold_params[0],
                 (unsigned long)HEADING_TEST_DISTANCE_MM);
        OLED_show_line(3, buf); // L是目标估算位移，单位mm
        /* D~明确表示编码器估算位移；只显示停车后锁存的结果。 */
        if (heading_test_distance_status == HEADING_TEST_DISTANCE_READY)
            snprintf(buf, sizeof(buf), "D~:%lumm",
                     (unsigned long)heading_test_distance_mm);
        else
            buf[0] = '\0';
        OLED_show_line(4, buf);
#else
        for (uint8_t i = 0; i < STEP_MOTOR_COUNT; i++)
        {
            /* 通常显示更短；最坏情况M4:-32768/-2147483648仍恰好21列。 */
            snprintf(buf, sizeof(buf), "M%u:%d/%ld",
                     (unsigned int)(i + 1U), (int)speed_rpm[i], (long)position[i]);
            OLED_show_line((uint8_t)i + 1U, buf);
        }
#endif
}
#endif


/**
 * @brief  CAN 接收回调分发的扩展帧入口
 * @param  msg 一条完整的扩展帧 CAN 消息（由 Communication_task.c 的 StepMotor_Callback 打包传入）
 * @note   目前扩展帧里只有步进电机的应答帧，直接交给驱动解析；
 *         以后若还有别的扩展帧（如其它电调、传感器），在这里按 CAN ID / cmd 分派
 */
void Stepcontrol_RxHandle(const CAN_Message_t *msg)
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
        id = rx_buf->Header.ExtId;   // extended frame: 29bit ID
    }
    else
    {
        id = rx_buf->Header.StdId;   // standard frame: 11bit ID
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

        Stepcontrol_RxHandle(&msg);
    }
    else if ((id >= 0x201) && (id <= 0x20B))
    {
        
    }
    else
    {
      
    }
}
