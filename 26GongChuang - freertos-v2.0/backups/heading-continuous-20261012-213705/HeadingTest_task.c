/**
 * @file    HeadingTest_task.c
 * @brief   简单直行航向测试：锁定起步朝向，走指定估算距离后停车。
 */
#include "HeadingTest_task.h"

volatile uint8_t heading_test_command = 0U;
volatile uint8_t heading_test_state = HEADING_TEST_READY;
volatile uint8_t heading_test_fault = HEADING_TEST_FAULT_NONE;
volatile uint8_t heading_test_error_id = 0U;
volatile uint32_t heading_test_distance_mm = 0U;
volatile uint8_t heading_test_distance_status = HEADING_TEST_DISTANCE_WAIT;
volatile float heading_test_target_yaw = 0.0f;

/* 按轮径和每圈计数换算目标；不是地面实测距离。 */
static uint32_t HeadingTest_TargetCounts(void)
{
    const uint64_t denominator = (uint64_t)HEADING_TEST_WHEEL_DIAMETER_MM * 314159U;
    return (uint32_t)(((uint64_t)HEADING_TEST_DISTANCE_MM *
                       HEADING_TEST_COUNTS_PER_REV * 100000U + denominator / 2U) / denominator);
}

/* 四轮平均绝对转动计数换算为估算位移mm，仅停车后用于显示。 */
static uint32_t HeadingTest_CountsToMm(uint32_t counts)
{
    return (uint32_t)(((uint64_t)counts * HEADING_TEST_WHEEL_DIAMETER_MM * 314159U +
                       (uint64_t)HEADING_TEST_COUNTS_PER_REV * 50000U) /
                      ((uint64_t)HEADING_TEST_COUNTS_PER_REV * 100000U));
}

/* 读取相对起点的平均计数；缺少反馈时返回失败，不伪造位移。 */
static HAL_StatusTypeDef HeadingTest_ReadTravel(const int32_t start[4], uint32_t *counts)
{
    uint64_t sum = 0U;
    uint8_t i;
    for (i = 0U; i < 4U; i++)
    {
        int32_t position_now;
        int64_t delta;
        if (StepMotor_GetPosition((u8)(i + 1U), &position_now) != HAL_OK)
        {
            heading_test_error_id = (uint8_t)(i + 1U);
            return HAL_ERROR;
        }
        delta = (int64_t)position_now - start[i];
        sum += (uint64_t)(delta < 0 ? -delta : delta);
    }
    *counts = (uint32_t)(sum / 4U);
    return HAL_OK;
}

/* 统一停轮并切换状态，正常完成和KEY2均走此入口。 */
static void HeadingTest_Stop(uint8_t state)
{
    HeadingHold_Stop();
    heading_test_state = state;
}

/**
 * @brief KEY1开始、KEY2停止；每20ms控制，结束后可再次KEY1。
 * @note  不创建原跑图任务；没有运动超时和偏航角度退出条件。
 */
void HeadingTest_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t stop_tick = 0U;
    int32_t start_position[4] = {0};
    uint8_t started = 0U;
    const uint32_t target_counts = HeadingTest_TargetCounts();
    (void)pvParameters;

    for (;;)
    {
        uint8_t command;
        uint32_t counts = 0U;

        /* 取出并清空按键命令，按一次只执行一次。 */
        taskENTER_CRITICAL();
        command = heading_test_command;
        heading_test_command = 0U;
        taskEXIT_CRITICAL();

        if (command == HEADING_TEST_CMD_STOP)
        {
            HeadingTest_Stop(HEADING_TEST_STOPPED);
        }
        else if (command == HEADING_TEST_CMD_START &&
                 heading_test_state != HEADING_TEST_RUNNING &&
                 heading_test_distance_status != HEADING_TEST_DISTANCE_SETTLING)
        {
            uint8_t i;
            /* 每次重新记录起点和目标朝向；不继承上次测试误差。 */
            heading_test_fault = HEADING_TEST_FAULT_NONE;
            heading_test_error_id = 0U;
            heading_test_distance_mm = 0U;
            heading_test_distance_status = HEADING_TEST_DISTANCE_WAIT;
            heading_test_target_yaw = Xreadangle.Yaw;
            for (i = 0U; i < 4U; i++)
            {
                if (StepMotor_GetPosition((u8)(i + 1U), &start_position[i]) != HAL_OK)
                {
                    heading_test_fault = HEADING_TEST_FAULT_POS;
                    heading_test_error_id = (uint8_t)(i + 1U);
                    break;
                }
            }
            if (heading_test_fault == HEADING_TEST_FAULT_NONE &&
                HeadingHold_Start(heading_test_target_yaw) != HAL_OK)
                heading_test_fault = HEADING_TEST_FAULT_IMU;

            if (heading_test_fault == HEADING_TEST_FAULT_NONE)
            {
                started = 1U;
                heading_test_state = HEADING_TEST_RUNNING;
            }
            else
                HeadingTest_Stop(HEADING_TEST_STOPPED);
        }

        if (heading_test_state == HEADING_TEST_RUNNING)
        {
            if (HeadingTest_ReadTravel(start_position, &counts) != HAL_OK)
            {
                heading_test_fault = HEADING_TEST_FAULT_POS;
                HeadingTest_Stop(HEADING_TEST_STOPPED);
            }
            else if (counts >= target_counts)
                HeadingTest_Stop(HEADING_TEST_DONE);
            else if (HeadingHold_UpdateForward(HEADING_TEST_SPEED_RPM) != HAL_OK)
            {
                /* 控制器内部已尝试停轮；只记原因，不增加复杂报警页面。 */
                heading_test_fault = HEADING_TEST_FAULT_CTRL;
                heading_test_state = HEADING_TEST_STOPPED;
            }
        }

        if (started != 0U && heading_test_state != HEADING_TEST_RUNNING)
        {
            /* 等400ms再读一次位置，仅为停车结果采集，不是运动超时。 */
            started = 0U;
            stop_tick = xTaskGetTickCount();
            heading_test_distance_status = HEADING_TEST_DISTANCE_SETTLING;
        }

        if (heading_test_distance_status == HEADING_TEST_DISTANCE_SETTLING &&
            (xTaskGetTickCount() - stop_tick) >= pdMS_TO_TICKS(HEADING_TEST_FINAL_SETTLE_MS))
        {
            if (HeadingTest_ReadTravel(start_position, &counts) == HAL_OK)
            {
                heading_test_distance_mm = HeadingTest_CountsToMm(counts);
                heading_test_distance_status = HEADING_TEST_DISTANCE_READY;
            }
            else
                heading_test_distance_status = HEADING_TEST_DISTANCE_UNAVAILABLE;
        }

        /* 本周期处理过久时跳过补跑，保证OLED和反馈任务仍有运行机会。 */
        if ((xTaskGetTickCount() - last_wake) >= pdMS_TO_TICKS(HEADING_TEST_PERIOD_MS))
            last_wake = xTaskGetTickCount();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(HEADING_TEST_PERIOD_MS));
    }
}
