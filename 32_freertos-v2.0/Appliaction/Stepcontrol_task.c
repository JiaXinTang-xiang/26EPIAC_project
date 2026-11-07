/**
 * @file Stepcontrol_task.c
 * @brief 电机反馈采集：一次查询一台，完整应答后推进，收齐四轮新位置才发布。
 */
#include "Stepcontrol_task.h"
#include "Runmap_task.h"

uint32_t id;
uint8_t rx_data[8], rx_len;
int16_t speed_rpm[STEP_MOTOR_COUNT] = {0};
int32_t position[STEP_MOTOR_COUNT] = {0};
volatile uint32_t stepctrl_overrun_count = 0U;
static StepcontrolPositionBatch published;

/* 完整批次快照：不会把某轮刚更新、其它轮仍旧的缓存直接交给跑图任务计程。 */
HAL_StatusTypeDef Stepcontrol_GetPositionBatch(StepcontrolPositionBatch *batch)
{
    if (batch == NULL) return HAL_ERROR;
    taskENTER_CRITICAL();
    *batch = published;
    taskEXIT_CRITICAL();
    return batch->number ? HAL_OK : HAL_BUSY;
}

/* 30ms只用于丢应答后重新查询，不是运动超时，不在这里自动停轮或控制电机。 */
void Stepcontrol_FeedbackPoll(void)
{
    static int32_t collecting[STEP_MOTOR_COUNT];
    static uint8_t motor, waiting, speed_due, speed_motor = 1U;
    static uint32_t baseline, request_tick, round_tick;
    StepMotorPositionSample sample;
    uint8_t i;
    if (waiting)
    {
        if (StepMotor_GetPositionSample((u8)(motor + 1U), &sample) == HAL_OK &&
            sample.sequence != baseline)
        {
            collecting[motor] = sample.position;
            waiting = 0U;
            motor++;
            if (motor == STEP_MOTOR_COUNT)
            {
                taskENTER_CRITICAL();
                memcpy(published.position, collecting, sizeof(collecting));
                memcpy(position, collecting, sizeof(collecting));
                published.started_tick = round_tick;
                published.completed_tick = HAL_GetTick();
                published.number++;
                if (published.number == 0U) published.number = 1U;
                taskEXIT_CRITICAL();
                motor = 0U;
                /* 下次轮询再读速度，禁止在本次紧接着发速度和位置两条请求。 */
                speed_due = 1U;
                return;
            }
        }
        else if ((uint32_t)(HAL_GetTick() - request_tick) >= 30U)
        {
            waiting = 0U;
            motor = 0U; // 丢弃没收齐的整批，不拿旧数据补齐
            return;
        }
        else return;
    }
    /* 速度仅作调试缓存；电机驱动统一保证它与运动/位置请求的发送间隔。 */
    if (speed_due)
    {
        if (StepMotor_ReadSpeed_Request(speed_motor) == HAL_OK)
        {
            speed_due = 0U;
            speed_motor = speed_motor == STEP_MOTOR_COUNT ? 1U : (uint8_t)(speed_motor + 1U);
        }
        return;
    }
    baseline = 0U;
    if (StepMotor_GetPositionSample((u8)(motor + 1U), &sample) == HAL_OK)
        baseline = sample.sequence;
    request_tick = HAL_GetTick();
    if (StepMotor_ReadPosition_Request((u8)(motor + 1U)) == HAL_OK)
    {
        if (motor == 0U) round_tick = request_tick;
        waiting = 1U;
    }
    for (i = 0U; i < STEP_MOTOR_COUNT; i++)
        StepMotor_GetSpeed((u8)(i + 1U), &speed_rpm[i]);
}

/* 反馈任务只采集；每2ms看一次应答，不原地等CAN，给控制和OLED留调度机会。 */
void Stepcontrol_task(void *pvParameters)
{
    TickType_t last = xTaskGetTickCount();
    (void)pvParameters;
    for (;;)
    {
        Stepcontrol_FeedbackPoll();
        if ((xTaskGetTickCount() - last) >= pdMS_TO_TICKS(2U))
        {
            stepctrl_overrun_count++;
            last = xTaskGetTickCount();
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(2U));
    }
}

#if ROSE_DEBUG_OLED
/* 保留原显示入口，但页面放到Runmap，只有OLED任务调用它，不在反馈/中断里刷新。 */
void Stepcontrol_OLED_Render(void)
{
    Runmap_OLED_Render();
}
#endif

/**
 * @brief  CAN 接收回调分发的扩展帧入口
 * @param  msg 一条完整的扩展帧 CAN 消息（由 Stepcontrol_task.c 的 StepMotor_Callback 打包传入）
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
